import com.mc2p.aggro.AggroProtocol;
import com.mc2p.serverobservation.ServerAggroScan;
import com.mc2p.serverobservation.ServerObservationRecipients;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.UUID;

public final class ServerAggroProtocolTest {
    private static final String SESSION = "8cfe55d5-a7bc-4c35-8df4-4c5381d55f01";
    private static final String SUBSCRIPTION = "d1a64657-8b41-4595-a245-71bfc59ec061";
    private static final String OBSERVER = "830b0a00-e003-4d80-89aa-c14106b58670";
    private static final UUID TARGET = UUID.fromString(OBSERVER);
    static AggroProtocol.EntitySample entity(int index) {
        return entity(index, "minecraft:zombie");
    }
    static AggroProtocol.EntitySample entity(int index, String entityType) {
        return new AggroProtocol.EntitySample(new UUID(0, index + 1).toString(), index, entityType,
            new AggroProtocol.Vec3(index + .5, 64, 20.5), new AggroProtocol.Vec3(0, 0, -.1),
            new AggroProtocol.Box(index + .2, 64, 20.2, index + .8, 65.95, 20.8));
    }
    static AggroProtocol.Snapshot snapshot(List<AggroProtocol.EntitySample> entities) {
        return new AggroProtocol.Snapshot(1, SESSION, SUBSCRIPTION, OBSERVER, "minecraft:overworld",
            320, 291, 16, AggroProtocol.SCOPE, "available", "complete", null, entities.size(), entities);
    }
    static void check(boolean condition, String text) { if (!condition) throw new AssertionError(text); }
    static void rejects(Runnable action) {
        try { action.run(); } catch (IllegalArgumentException | UnsupportedOperationException expected) { return; }
        throw new AssertionError("invalid payload accepted");
    }
    public static void main(String[] args) {
        var probe = new AggroProtocol.Probe(1, SUBSCRIPTION, 5);
        check(AggroProtocol.decodeProbe(AggroProtocol.encodeProbe(probe)).equals(probe), "probe roundtrip");
        var mixed = snapshot(List.of(entity(0), entity(1, "minecraft:creeper"), entity(2, "minecraft:skeleton")));
        check(AggroProtocol.decodeSnapshot(AggroProtocol.encodeSnapshot(mixed)).equals(mixed), "mixed species roundtrip");
        rejects(() -> entity(0, "minecraft:stray"));
        rejects(() -> entity(0, "minecraft:wither_skeleton"));
        for (int count : new int[] {0, 1, 3, 256}) {
            var entries = new ArrayList<AggroProtocol.EntitySample>();
            for (int i = 0; i < count; i++) entries.add(entity(i));
            var source = snapshot(entries);
            byte[] bytes = AggroProtocol.encodeSnapshot(source);
            check(AggroProtocol.decodeSnapshot(bytes).equals(source), "snapshot roundtrip");
            check(AggroProtocol.framedBytes(bytes.length) <= AggroProtocol.MAX_BYTES, "wire budget");
            check(AggroProtocol.fitBudget(source).equals(source), "valid payload preserved");
            byte[] extra = Arrays.copyOf(bytes, bytes.length + 1);
            rejects(() -> AggroProtocol.decodeSnapshot(extra));
            rejects(() -> AggroProtocol.decodeSnapshot(Arrays.copyOf(bytes, bytes.length - 1)));
            System.out.println("WIRE_BYTES entities=" + count + " binary=" + bytes.length
                + " framed=" + AggroProtocol.framedBytes(bytes.length));
        }
        rejects(() -> new AggroProtocol.Probe(2, SUBSCRIPTION, 0));
        rejects(() -> new AggroProtocol.Probe(1, SUBSCRIPTION.toUpperCase(), 0));
        rejects(() -> new AggroProtocol.Probe(1, SUBSCRIPTION, -1));
        rejects(() -> AggroProtocol.decodeProbe(new byte[65]));
        rejects(() -> AggroProtocol.decodeSnapshot(new byte[65536]));
        rejects(() -> snapshot(List.of(entity(0), entity(0))));
        rejects(() -> snapshot(List.of(entity(1), entity(0))));
        var reusedId = new AggroProtocol.EntitySample(entity(1).entityUuid(), entity(0).networkEntityId(),
            "minecraft:zombie", entity(1).position(), entity(1).velocityBlocksPerTick(), entity(1).boundingBox());
        rejects(() -> snapshot(List.of(entity(0), reusedId)));
        rejects(() -> new AggroProtocol.Snapshot(1, SESSION, SUBSCRIPTION, OBSERVER, "minecraft:overworld",
            0, 0, 0, AggroProtocol.SCOPE, "unavailable", "unknown", null, null, List.of()));
        rejects(() -> new AggroProtocol.Snapshot(1, SESSION, SUBSCRIPTION, OBSERVER, "minecraft:overworld",
            0, 0, 0, AggroProtocol.SCOPE, "available", "complete", null, 1, List.of()));
        var oversizedSet = new ArrayList<AggroProtocol.EntitySample>();
        for (int i = 0; i < 257; i++) oversizedSet.add(entity(i));
        rejects(() -> snapshot(oversizedSet));
        byte[] wrongRevision = AggroProtocol.encodeSnapshot(snapshot(List.of()));
        wrongRevision[3] = 2;
        rejects(() -> AggroProtocol.decodeSnapshot(wrongRevision));
        rejects(() -> new AggroProtocol.Vec3(Double.NaN, 0, 0));
        rejects(() -> new AggroProtocol.Box(0, 0, 0, 0, 1, 1));
        rejects(() -> new AggroProtocol.EntitySample(entity(0).entityUuid(), 0, "minecraft:husk",
            entity(0).position(), entity(0).velocityBlocksPerTick(), entity(0).boundingBox()));
        var mutable = new ArrayList<>(List.of(entity(0)));
        var immutable = snapshot(mutable); mutable.clear();
        check(immutable.entities().size() == 1, "immutable list");
        rejects(() -> immutable.entities().clear());
        var unavailable = new AggroProtocol.Snapshot(1, SESSION, SUBSCRIPTION, OBSERVER, "minecraft:overworld",
            0, 0, 0, AggroProtocol.SCOPE, "unavailable", "unknown", "server_population_changed", null, List.of());
        check(AggroProtocol.decodeSnapshot(AggroProtocol.encodeSnapshot(unavailable)).equals(unavailable), "unavailable roundtrip");
        scanChecks(); subscriptionChecks();
        System.out.println("SERVER_AGGRO_PROTOCOL_OK");
        benchmark();
    }
    private record Fake(String type, boolean baby, boolean alive, boolean removed,
                        UUID target, AggroProtocol.EntitySample sample) {
        Fake(UUID target, AggroProtocol.EntitySample sample) { this("minecraft:zombie", false, true, false, target, sample); }
    }
    private static final ServerAggroScan.Reader<Fake> READER = new ServerAggroScan.Reader<>() {
        public UUID target(Fake entity) {
            return !entity.type().equals("minecraft:zombie") || entity.baby() || !entity.alive() || entity.removed()
                ? null : entity.target();
        }
        public AggroProtocol.EntitySample sample(Fake entity) {
            var source = entity.sample(); var pos = source.position();
            var vel = source.velocityBlocksPerTick(); var box = source.boundingBox();
            return new AggroProtocol.EntitySample(source.entityUuid(), source.networkEntityId(), source.entityType(),
                new AggroProtocol.Vec3(pos.x(), pos.y(), pos.z()), new AggroProtocol.Vec3(vel.x(), vel.y(), vel.z()),
                new AggroProtocol.Box(box.minX(), box.minY(), box.minZ(), box.maxX(), box.maxY(), box.maxZ()));
        }
    };
    private static void scanChecks() {
        var objects = new ArrayList<Fake>();
        var other = UUID.randomUUID();
        objects.add(new Fake(other, entity(300)));
        objects.add(new Fake(null, entity(301)));
        objects.add(new Fake(TARGET, entity(0)));
        objects.add(new Fake(TARGET, entity(1)));
        objects.add(new Fake("minecraft:zombie", true, true, false, TARGET, entity(2)));
        objects.add(new Fake("minecraft:husk", false, true, false, TARGET, entity(3)));
        objects.add(new Fake("minecraft:zombie", false, false, false, TARGET, entity(4)));
        objects.add(new Fake("minecraft:zombie", false, true, true, TARGET, entity(5)));
        int[] visits = {0};
        Iterable<Fake> singleTraversal = () -> {
            check(visits[0]++ == 0, "dimension scanned more than once"); return objects.iterator();
        };
        var groups = ServerAggroScan.scan(singleTraversal, Set.of(TARGET, other), READER);
        check(groups.get(TARGET).totalMatchingCount() == 2 && groups.get(other).totalMatchingCount() == 1,
            "one pass divides by target UUID");
        check(ServerAggroScan.scan(List.<Fake>of(), Set.of(TARGET), READER).get(TARGET).entities().isEmpty(), "empty complete group");
        objects.clear();
        for (int i = 0; i < 257; i++) objects.add(new Fake(TARGET, entity(i)));
        var tooMany = ServerAggroScan.scan(objects, Set.of(TARGET), READER).get(TARGET);
        check(tooMany.truncated() && tooMany.totalMatchingCount() == 257 && tooMany.entities().isEmpty(),
            "overflow must not authorize a prefix");
        var truncated = new AggroProtocol.Snapshot(1, SESSION, SUBSCRIPTION, OBSERVER, "minecraft:overworld",
            0, 0, 0, AggroProtocol.SCOPE, "available", "truncated", "snapshot_truncated", 257, List.of());
        check(AggroProtocol.decodeSnapshot(AggroProtocol.encodeSnapshot(truncated)).equals(truncated), "truncated roundtrip");
        var expanded = new AggroProtocol.EntitySample(entity(0).entityUuid(), 0, "minecraft:zombie",
            entity(0).position(), entity(0).velocityBlocksPerTick(), new AggroProtocol.Box(0, 64, 20, 2, 69, 22));
        check(!snapshot(List.of(entity(0))).equals(snapshot(List.of(expanded))), "same identity bbox update preserved");
    }
    private static void subscriptionChecks() {
        var recipients = new ServerObservationRecipients(ServerObservationRecipients.parseAuthorized(OBSERVER));
        var state = recipients.probe(TARGET, "minecraft:overworld", new AggroProtocol.Probe(1, SUBSCRIPTION, 9));
        check(recipients.authorized(TARGET), "admin configured observer");
        check(!recipients.authorized(UUID.randomUUID()), "no implied authorization");
        recipients.probe(TARGET, "minecraft:overworld", new AggroProtocol.Probe(1, SUBSCRIPTION, 8));
        check(state.probeSequence() == 9, "old probe does not roll back");
        state.sent(snapshot(List.of()));
        check(recipients.lastSnapshot(TARGET) != null, "published evidence available");
        recipients.populationChanged(TARGET, "minecraft:the_nether");
        check(!state.consumePopulationChanged(), "unrelated dimension unload");
        recipients.populationChanged(TARGET, "minecraft:overworld");
        check(state.consumePopulationChanged() && !state.consumePopulationChanged(), "single uncertain snapshot");
        long sequence = state.nextSequence();
        recipients.probe(TARGET, "minecraft:the_nether", new AggroProtocol.Probe(1, UUID.randomUUID().toString(), 0));
        check(recipients.lastSnapshot(TARGET) == null && state.probeSequence() == 0 && state.nextSequence() > sequence,
            "new lifecycle clears sample without connection sequence rollback");
        recipients.disconnect(TARGET);
        check(recipients.connections().isEmpty() && recipients.lastSnapshot(TARGET) == null, "disconnect cleanup");
        rejects(() -> ServerObservationRecipients.parseAuthorized("PlayerName"));
    }
    private static void benchmark() {
        for (int population : new int[] {0, 100, 1000, 5000}) {
            for (int matching : new int[] {0, 3, 256}) {
                if (matching > population) continue;
                var objects = new ArrayList<Fake>();
                for (int i = 0; i < population; i++) objects.add(new Fake(i < matching ? TARGET : null, entity(i)));
                for (int i = 0; i < 200; i++) ServerAggroScan.scan(objects, Set.of(TARGET), READER);
                int repetitions = 500;
                long start = System.nanoTime();
                ServerAggroScan.Group last = null;
                for (int i = 0; i < repetitions; i++) last = ServerAggroScan.scan(objects, Set.of(TARGET), READER).get(TARGET);
                long scan = (System.nanoTime() - start) / repetitions;
                var source = snapshot(last.entities());
                byte[] bytes = AggroProtocol.encodeSnapshot(source);
                for (int i = 0; i < 100; i++) AggroProtocol.decodeSnapshot(bytes);
                start = System.nanoTime();
                for (int i = 0; i < repetitions; i++) AggroProtocol.encodeSnapshot(source);
                long encode = (System.nanoTime() - start) / repetitions;
                start = System.nanoTime();
                for (int i = 0; i < repetitions; i++) AggroProtocol.decodeSnapshot(bytes);
                long decode = (System.nanoTime() - start) / repetitions;
                System.out.println("BENCH population=" + population + " matching=" + matching
                    + " scan_ns=" + scan + " encode_ns=" + encode + " decode_ns=" + decode
                    + " binary_bytes=" + bytes.length + " framed_bytes=" + AggroProtocol.framedBytes(bytes.length));
            }
        }
    }
}
