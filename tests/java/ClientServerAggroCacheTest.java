import com.mc2p.aggro.AggroProtocol;
import com.mc2p.observation.ClientServerAggroCache;
import com.mc2p.observation.ClientServerAggroJson;
import java.util.List;

public final class ClientServerAggroCacheTest {
    static final String OBSERVER = "830b0a00-e003-4d80-89aa-c14106b58670";
    static final String SESSION = "8cfe55d5-a7bc-4c35-8df4-4c5381d55f01";
    static final String ENTITY = "dbd8cc69-c02e-4ee6-a7eb-9b661304bd49";
    static ClientServerAggroCache cache() {
        var c = new ClientServerAggroCache();
        c.begin(OBSERVER, "minecraft:overworld", "jvm-test"); c.componentAvailable(true); return c;
    }
    static AggroProtocol.EntitySample entity() {
        return new AggroProtocol.EntitySample(ENTITY, 67, "minecraft:zombie",
                new AggroProtocol.Vec3(10.5, 64, 20.5), new AggroProtocol.Vec3(0, 0, -.1),
                new AggroProtocol.Box(10.2, 64, 20.2, 10.8, 65.95, 20.8));
    }
    static AggroProtocol.Snapshot packet(ClientServerAggroCache c, long seq, long tick, long probe,
                                         String availability, String completeness, String reason,
                                         List<AggroProtocol.EntitySample> entities) {
        return new AggroProtocol.Snapshot(1, SESSION, c.subscriptionId(), OBSERVER, "minecraft:overworld",
                tick, seq, probe, AggroProtocol.SCOPE, availability, completeness, reason,
                "complete".equals(completeness) ? Integer.valueOf(entities.size())
                    : "truncated".equals(completeness) ? Integer.valueOf(257) : null,
                entities);
    }
    static AggroProtocol.Snapshot packet(ClientServerAggroCache c, long seq, long tick, long probe) {
        return packet(c, seq, tick, probe, "available", "complete", null, List.of(entity()));
    }
    static void expect(ClientServerAggroCache c, long now, String status, String reason) {
        var v = c.view(now);
        require(status.equals(v.status()) && java.util.Objects.equals(reason, v.reasonCode()), v.toString());
    }
    static void require(boolean ok, String reason) { if (!ok) throw new AssertionError(reason); }

    public static void main(String[] args) {
        var c = cache(); expect(c, 0, "missing", "not_received");
        var probe = c.nextProbe(0);
        require(probe.probeSequence() == 0 && c.nextProbe(1) == null, "probe cadence");
        var p = packet(c, 1, 10, 0); require(c.receive(p, 10), "initial receive");
        expect(c, 20, "valid", null);
        require(!c.receive(p, 400_000_000), "duplicate must be ignored");
        require(!c.receive(packet(c, 0, 9, 0), 400_000_000), "old sequence ignored");
        require(c.view(20).receivedAt() == 10, "duplicate refreshed receive timestamp");
        expect(c, 500_000_000, "valid", null);
        expect(c, 500_000_001, "stale", "server_aggro_stale");
        require(c.receive(packet(c, 4, 13, 0), 30), "complete snapshot permits a sequence gap");
        require(!c.receive(packet(c, 5, 12, 0), 40), "tick regression rejected");
        expect(c, 40, "invalid", "protocol_error");
        require(c.receive(packet(c, 6, 14, 0), 50), "fresh complete recovers invalid state");
        expect(c, 50, "valid", null);

        for (int i = 1; i <= 17; i++) c.nextProbe(i * 100_000_000L);
        require(c.view(1_700_000_001L).probeSentAt() == 0, "probe eviction changed cached original time");
        require(c.receive(packet(c, 7, 15, 0), 1_800_000_000L), "delayed current-sub packet retained");
        expect(c, 1_800_000_000L, "missing", "sample_age_unbounded");
        var freshProbe = c.nextProbe(1_900_000_000L);
        c.receive(packet(c, 8, 16, freshProbe.probeSequence()), 1_900_000_010L);
        expect(c, 1_900_000_020L, "valid", null);

        var current = packet(c, 9, 17, freshProbe.probeSequence());
        var replacementSession = new AggroProtocol.Snapshot(1,
                "00000000-0000-0000-0000-000000000001", c.subscriptionId(), OBSERVER,
                "minecraft:overworld", 0, 0, freshProbe.probeSequence(), AggroProtocol.SCOPE,
                "available", "complete", null, 1, List.of(entity()));
        require(c.receive(replacementSession, 1_900_000_030L), "current subscription new session not accepted");
        require(!c.receive(current, 1_900_000_040L), "retired session restored previous facts");

        var old = packet(c, 9, 17, freshProbe.probeSequence());
        String oldSubscription = c.subscriptionId();
        c.clear(); require(!c.receive(old, 2_000_000_000L), "disconnect accepted packet");
        c.begin(OBSERVER, "minecraft:the_nether", "jvm-test");
        c.begin(OBSERVER, "minecraft:overworld", "jvm-test");
        require(!oldSubscription.equals(c.subscriptionId()), "A-B-A reused subscription");
        require(!c.receive(old, 2_000_000_001L), "old world packet restored state");
        c.nextProbe(2_000_000_000L);
        expect(c, 2_500_000_001L, "missing", "stream_timeout");

        c = cache(); c.nextProbe(0); c.receive(packet(c, 1, 1, 0), 10);
        var original = c.view(20);
        var loaded = ClientServerAggroJson.group(original,
                (id, uuid) -> new ClientServerAggroJson.LocalIdentity(ENTITY, false, "entity-seen"));
        require(loaded.getAsJsonObject("value").getAsJsonArray("entities").get(0)
                .getAsJsonObject().get("visual_track_id").getAsString().equals("entity-seen"), "known UUID link");
        var conflict = ClientServerAggroJson.group(original,
                (id, uuid) -> new ClientServerAggroJson.LocalIdentity(OBSERVER, false, "wrong-entity"));
        var entry = conflict.getAsJsonObject("value").getAsJsonArray("entities").get(0).getAsJsonObject();
        require(entry.get("visual_track_id").isJsonNull() && entry.get("client_presence").getAsString()
                .equals("identity_conflict"), "network ID reused by different UUID linked");
        var unloaded = ClientServerAggroJson.group(original, (id, uuid) -> null);
        entry = unloaded.getAsJsonObject("value").getAsJsonArray("entities").get(0).getAsJsonObject();
        require(entry.get("visual_track_id").isJsonNull() && entry.get("client_presence").getAsString()
                .equals("not_loaded"), "unloaded entity retained old visual association");
        var removed = ClientServerAggroJson.group(original,
                (id, uuid) -> new ClientServerAggroJson.LocalIdentity(ENTITY, true, "old-track"));
        require(removed.getAsJsonObject("value").getAsJsonArray("entities").get(0)
                .getAsJsonObject().get("visual_track_id").isJsonNull(), "removed retained visual pointer");
        var reloaded = ClientServerAggroJson.group(original,
                (id, uuid) -> new ClientServerAggroJson.LocalIdentity(ENTITY, false, "entity-new"));
        require(reloaded.getAsJsonObject("value").getAsJsonArray("entities").get(0).getAsJsonObject()
                .get("visual_track_id").getAsString().equals("entity-new"), "reload failed to read fresh association");
        System.out.println("CLIENT_SERVER_AGGRO_CACHE_OK");
    }
}
