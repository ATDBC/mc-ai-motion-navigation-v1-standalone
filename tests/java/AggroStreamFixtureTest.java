import com.google.gson.JsonObject;
import com.mc2p.aggro.AggroProtocol;
import com.mc2p.fixture.client.AggroStreamGate;
import com.mc2p.observation.ClientServerAggroCache;
import com.mc2p.observation.ClientServerAggroJson;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

/** Synthetic packets, the actual production cache/projection, and a late Python poll. */
public final class AggroStreamFixtureTest {
    static final String SESSION = "8cfe55d5-a7bc-4c35-8df4-4c5381d55f01";
    static final String OBSERVER = "830b0a00-e003-4d80-89aa-c14106b58670";

    static AggroProtocol.Snapshot packet(ClientServerAggroCache cache, long sequence, long tick) {
        var zombie = new AggroProtocol.EntitySample("dbd8cc69-c02e-4ee6-a7eb-9b661304bd49", 67,
            "minecraft:zombie", new AggroProtocol.Vec3(8.5, 100, .5), new AggroProtocol.Vec3(0, 0, 0),
            new AggroProtocol.Box(8.2, 100, .2, 8.8, 101.95, .8));
        return new AggroProtocol.Snapshot(1, SESSION, cache.subscriptionId(), OBSERVER, "minecraft:overworld",
            tick, sequence, 0, AggroProtocol.SCOPE, "available", "complete", null, 1, List.of(zombie));
    }

    static byte[] payload(ClientServerAggroCache cache, long now) {
        var root = new JsonObject();
        root.add("server_aggro", ClientServerAggroJson.group(cache.view(now), (id, uuid) -> null));
        return root.toString().getBytes(StandardCharsets.UTF_8);
    }

    static void control(Path path, String token, String state, long tick) throws Exception {
        var value = new JsonObject();
        value.addProperty("token", token); value.addProperty("state", state);
        value.addProperty("server_session_id", SESSION); value.addProperty("min_server_tick", tick);
        Files.writeString(path, value.toString() + "\n", StandardCharsets.UTF_8);
    }

    static void require(boolean condition, String reason) {
        if (!condition) throw new AssertionError(reason);
    }

    public static void main(String[] args) throws Exception {
        Path control = Path.of(args[0]).resolve("stream-control-test.json");
        var cache = new ClientServerAggroCache();
        cache.begin(OBSERVER, "minecraft:overworld", "jvm-test"); cache.componentAvailable(true);
        cache.nextProbe(0);
        cache.receive(packet(cache, 12, 50), 10);
        byte[] initial = payload(cache, 20);
        // Without the gate, a packet arriving after collection changes the stale head to 13.
        cache.receive(packet(cache, 13, 51), 30);
        require(cache.view(600_000_000).snapshot().sequence() == 13, "tail race did not reproduce");

        // Replay from before the racy packet, retaining this cache's exact subscription.
        var retained = new ClientServerAggroCache();
        retained.begin(OBSERVER, "minecraft:overworld", "jvm-test"); retained.componentAvailable(true);
        retained.nextProbe(0); retained.receive(packet(retained, 12, 50), 10);
        byte[] retainedInitial = payload(retained, 20);
        var gate = new AggroStreamGate();
        control(control, "trial-one", "arm", 49);
        require(!gate.holdIncoming(control), "gate blocked packets before any valid observation");
        var captured = gate.collected(retainedInitial, control);
        require(captured != null && captured.get("sequence").getAsLong() == 12,
            "gate did not latch the actually returned valid observation");
        require(captured.get("subscription_id").getAsString().equals(retained.subscriptionId())
            && captured.get("observer_uuid").getAsString().equals(OBSERVER), "latch omitted exact identity");

        // Withhold every later packet until release, including during a slow Python poll.
        for (int index = 0; index < 20; index++) {
            if (!gate.holdIncoming(control)) retained.receive(packet(retained, 13 + index, 51 + index), 30 + index);
        }
        var stale = retained.view(600_000_000);
        require(stale.status().equals("stale") && stale.snapshot().sequence() == 12
            && stale.receivedAt() == 10 && stale.probeSentAt() == 0, "gate refreshed original packet/probe times");
        Files.write(Path.of(args[0]).resolve("stream-valid.json"), retainedInitial);
        Files.write(Path.of(args[0]).resolve("stream-stale.json"), payload(retained, 600_000_000));
        require(gate.collected(payload(retained, 600_000_000), control) == null,
            "stale observation created another latch");
        control(control, "trial-one", "release", 49);
        require(!gate.holdIncoming(control), "release did not resume incoming packets");
        require(retained.receive(packet(retained, 40, 80), 600_000_001), "new snapshot was rejected after release");

        // A new control token cannot reuse a latch from the previous scenario.
        control(control, "trial-two", "arm", 100);
        require(!gate.holdIncoming(control), "new token retained the old latch");
        require(gate.collected(initial, control) == null, "pre-scenario snapshot incorrectly latched");
        control(control, "trial-three", "arm", 49);
        require(gate.collected(payload(retained, 600_000_002), control) == null, "stale snapshot incorrectly latched");
        Files.delete(control);
        require(!gate.holdIncoming(control), "missing control did not release the test gate");
        System.out.println("AGGRO_STREAM_GATE_OK");
    }
}
