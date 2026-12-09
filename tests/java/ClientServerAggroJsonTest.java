import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.mc2p.aggro.AggroProtocol;
import com.mc2p.deployment.DeploymentSampleEncoder;
import com.mc2p.observation.ClientObservationJson;
import com.mc2p.observation.ClientServerAggroCache;
import com.mc2p.observation.ClientServerAggroJson;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.UUID;

public final class ClientServerAggroJsonTest {
    private static JsonObject base;
    private static Path output;
    static void emit(String name, ClientServerAggroCache cache, long completed) throws Exception {
        var root = base.deepCopy();
        var timing = root.getAsJsonObject("client_sample");
        timing.addProperty("clock_id", "jvm-test");
        timing.addProperty("started_at_monotonic_ns", completed - 1);
        timing.addProperty("completed_at_monotonic_ns", completed);
        ClientServerAggroJson.append(root, cache, (id, uuid) -> null);
        Files.writeString(output.resolve(name + ".json"), new String(ClientObservationJson.encode(root),
                StandardCharsets.UTF_8) + "\n", StandardCharsets.UTF_8);
    }
    public static void main(String[] args) throws Exception {
        base = JsonParser.parseString(Files.readString(Path.of(args[0]), StandardCharsets.UTF_8)).getAsJsonObject();
        output = Path.of(args[1]); Files.createDirectories(output);
        var c = ClientServerAggroCacheTest.cache(); c.nextProbe(0);
        c.receive(ClientServerAggroCacheTest.packet(c, 1, 320, 0), 10); emit("valid", c, 20);
        c.receive(ClientServerAggroCacheTest.packet(c, 2, 321, 0, "available", "complete", null, List.of()), 11);
        emit("valid-empty", c, 20);
        emit("stale", c, 500_000_001L);
        c.receive(ClientServerAggroCacheTest.packet(c, 3, 322, 999), 12); emit("age-unbounded", c, 20);
        c.receive(ClientServerAggroCacheTest.packet(c, 4, 323, 0, "available", "truncated", "snapshot_truncated", List.of()), 13);
        emit("truncated", c, 20);
        long seq = 5;
        for (String reason : List.of("server_sample_unavailable", "server_population_changed", "observer_not_authorized", "protocol_unsupported")) {
            c.receive(ClientServerAggroCacheTest.packet(c, seq, 330 + seq, 0, "unavailable", "unknown", reason, List.of()), 14 + seq++);
            emit(reason, c, 30);
        }
        c.receive(ClientServerAggroCacheTest.packet(c, seq + 1, 1, 0), 30); emit("invalid", c, 31);
        c = ClientServerAggroCacheTest.cache(); emit("not-received", c, 20);
        c.nextProbe(0); emit("stream-timeout", c, 500_000_001L);
        c.componentAvailable(false); emit("component-absent", c, 20);

        c = ClientServerAggroCacheTest.cache(); c.nextProbe(0);
        var entities = new ArrayList<AggroProtocol.EntitySample>();
        for (int i = 0; i < 256; i++) {
            var e = ClientServerAggroCacheTest.entity();
            entities.add(new AggroProtocol.EntitySample(new UUID(0, i).toString(), i, e.entityType(),
                    e.position(), e.velocityBlocksPerTick(), e.boundingBox()));
        }
        c.receive(ClientServerAggroCacheTest.packet(c, 1, 320, 0, "available", "complete", null, entities), 10);
        emit("valid-maximum", c, 20);
        var root = new JsonObject();
        var timing = new JsonObject(); timing.addProperty("completed_at_monotonic_ns", 20);
        root.add("client_sample", timing); root.addProperty("visual_evidence", "x".repeat(1_040_000));
        ClientServerAggroJson.append(root, c, (id, uuid) -> null);
        var observationEncoded = JsonParser.parseString(new String(ClientObservationJson.encode(root.deepCopy()),
                StandardCharsets.UTF_8)).getAsJsonObject();
        ClientServerAggroCacheTest.require(observationEncoded.get("visual_evidence").getAsString().length() == 1_040_000,
                "collector budget lost visual data");
        ClientServerAggroCacheTest.require(observationEncoded.getAsJsonObject("server_aggro")
                .get("reason_code").getAsString().equals("snapshot_truncated"), "collector JSON budget did not truncate aggro");
        var envelope = DeploymentSampleEncoder.encode("test", root.toString().getBytes(StandardCharsets.UTF_8), new JsonObject(), new JsonObject());
        var decoded = JsonParser.parseString(new String(envelope, StandardCharsets.UTF_8)).getAsJsonObject().getAsJsonObject("observation");
        ClientServerAggroCacheTest.require(decoded.get("visual_evidence").getAsString().length() == 1_040_000, "visual data was deleted");
        ClientServerAggroCacheTest.require(decoded.getAsJsonObject("server_aggro").get("reason_code").getAsString().equals("snapshot_truncated"), "oversize group not marked truncated");
        ClientServerAggroCacheTest.require(envelope.length <= DeploymentSampleEncoder.MAX_ENVELOPE_BYTES, "envelope byte budget");
        System.out.println("CLIENT_SERVER_AGGRO_JSON_OK envelope_truncated_bytes=" + envelope.length);
    }
}
