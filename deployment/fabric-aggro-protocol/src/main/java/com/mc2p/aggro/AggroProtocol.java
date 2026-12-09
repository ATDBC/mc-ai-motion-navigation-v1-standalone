package com.mc2p.aggro;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.UUID;

/** Closed, bounded wire grammar. No Minecraft dependency, shared by both endpoints. */
public final class AggroProtocol {
    public static final int REVISION = 1;
    public static final int MAX_BYTES = 64 * 1024;
    public static final int MAX_ENTITIES = 256;
    public static final int MAX_PROBE_BYTES = 64;
    // Stable wire ID for current-dimension target lookup, including older zombie-only senders.
    public static final String SCOPE = "adult_zombie_current_dimension_server_lookup_v1";
    private static final Set<String> FAILURE_REASONS = Set.of(
        "observer_not_authorized", "protocol_unsupported", "server_sample_unavailable",
        "server_population_changed");

    private AggroProtocol() {}

    public record Probe(int protocolRevision, String subscriptionId, long probeSequence) {
        public Probe { revision(protocolRevision); uuid(subscriptionId); nonnegative(probeSequence); }
    }
    public record Vec3(double x, double y, double z) {
        public Vec3 { finite(x); finite(y); finite(z); }
    }
    public record Box(double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
        public Box {
            finite(minX); finite(minY); finite(minZ); finite(maxX); finite(maxY); finite(maxZ);
            require(minX < maxX && minY < maxY && minZ < maxZ, "nonpositive bounding box");
        }
    }
    public record EntitySample(String entityUuid, int networkEntityId, String entityType,
                               Vec3 position, Vec3 velocityBlocksPerTick, Box boundingBox) {
        public EntitySample {
            uuid(entityUuid);
            require("minecraft:zombie".equals(entityType) || "minecraft:creeper".equals(entityType)
                    || "minecraft:skeleton".equals(entityType), "entity type");
            require(position != null && velocityBlocksPerTick != null && boundingBox != null, "geometry");
        }
    }
    public record Snapshot(int protocolRevision, String serverSessionId, String subscriptionId,
                           String observerUuid, String dimension, long serverTick, long sequence,
                           long probeSequence, String scopeId, String availability, String completeness,
                           String reasonCode, Integer totalMatchingCount, List<EntitySample> entities) {
        public Snapshot {
            revision(protocolRevision); uuid(serverSessionId); uuid(subscriptionId); uuid(observerUuid);
            require(dimension != null && dimension.length() <= 256
                && dimension.matches("[a-z0-9_.-]+:[a-z0-9/._-]+"), "dimension");
            nonnegative(serverTick); nonnegative(sequence); nonnegative(probeSequence);
            require(SCOPE.equals(scopeId), "scope");
            require(entities != null && entities.size() <= MAX_ENTITIES, "entity budget");
            entities = List.copyOf(entities);
            require(totalMatchingCount == null || totalMatchingCount >= 0, "matching count");
            if ("available".equals(availability) && "complete".equals(completeness)) {
                require(reasonCode == null && totalMatchingCount != null
                    && totalMatchingCount == entities.size(), "complete snapshot");
            } else if ("available".equals(availability) && "truncated".equals(completeness)) {
                require("snapshot_truncated".equals(reasonCode) && totalMatchingCount != null
                    && entities.isEmpty(), "truncated snapshot");
            } else {
                require("unavailable".equals(availability) && "unknown".equals(completeness)
                    && reasonCode != null && FAILURE_REASONS.contains(reasonCode) && entities.isEmpty(), "unavailable snapshot");
            }
            var uuids = new HashSet<String>();
            var ids = new HashSet<Integer>();
            String previous = null;
            for (var entity : entities) {
                require(uuids.add(entity.entityUuid()) && ids.add(entity.networkEntityId()), "duplicate identity");
                require(previous == null || previous.compareTo(entity.entityUuid()) < 0, "UUID order");
                previous = entity.entityUuid();
            }
        }
    }

    public static Snapshot truncated(Snapshot source) {
        return new Snapshot(REVISION, source.serverSessionId(), source.subscriptionId(), source.observerUuid(),
            source.dimension(), source.serverTick(), source.sequence(), source.probeSequence(), SCOPE,
            "available", "truncated", "snapshot_truncated", source.totalMatchingCount(), List.of());
    }

    /** Includes the typed payload's varint byte-array length prefix in the budget. */
    public static Snapshot fitBudget(Snapshot source) {
        byte[] bytes = encodeSnapshotUnchecked(source);
        return framedBytes(bytes.length) <= MAX_BYTES ? source : truncated(source);
    }

    public static int framedBytes(int length) {
        int prefix = 1;
        for (int value = length; (value >>>= 7) != 0;) prefix++;
        return length + prefix;
    }

    public static byte[] encodeSnapshot(Snapshot source) {
        byte[] result = encodeSnapshotUnchecked(source);
        require(framedBytes(result.length) <= MAX_BYTES, "byte budget");
        return result;
    }

    private static byte[] encodeSnapshotUnchecked(Snapshot source) {
        return encode(out -> {
            out.writeInt(source.protocolRevision());
            writeUuid(out, source.serverSessionId()); writeUuid(out, source.subscriptionId());
            writeUuid(out, source.observerUuid()); out.writeUTF(source.dimension());
            out.writeLong(source.serverTick()); out.writeLong(source.sequence()); out.writeLong(source.probeSequence());
            out.writeUTF(source.scopeId()); out.writeUTF(source.availability()); out.writeUTF(source.completeness());
            out.writeBoolean(source.reasonCode() != null);
            if (source.reasonCode() != null) out.writeUTF(source.reasonCode());
            out.writeInt(source.totalMatchingCount() == null ? -1 : source.totalMatchingCount());
            out.writeInt(source.entities().size());
            for (var entity : source.entities()) {
                writeUuid(out, entity.entityUuid()); out.writeInt(entity.networkEntityId()); out.writeUTF(entity.entityType());
                writeVec(out, entity.position()); writeVec(out, entity.velocityBlocksPerTick());
                var box = entity.boundingBox();
                out.writeDouble(box.minX()); out.writeDouble(box.minY()); out.writeDouble(box.minZ());
                out.writeDouble(box.maxX()); out.writeDouble(box.maxY()); out.writeDouble(box.maxZ());
            }
        });
    }

    public static Snapshot decodeSnapshot(byte[] bytes) {
        require(bytes != null && framedBytes(bytes.length) <= MAX_BYTES, "byte budget");
        return decode(bytes, in -> {
            int version = in.readInt();
            String session = readUuid(in), subscription = readUuid(in), observer = readUuid(in);
            String dimension = readText(in, 256);
            long tick = in.readLong(), sequence = in.readLong(), probe = in.readLong();
            String scope = readText(in, 64), availability = readText(in, 16), completeness = readText(in, 16);
            String reason = in.readBoolean() ? readText(in, 64) : null;
            int count = in.readInt(), size = in.readInt();
            require(count >= -1, "matching count");
            require(size >= 0 && size <= MAX_ENTITIES, "entity budget");
            var entities = new java.util.ArrayList<EntitySample>(size);
            for (int i = 0; i < size; i++) {
                entities.add(new EntitySample(readUuid(in), in.readInt(), readText(in, 64), readVec(in), readVec(in),
                    new Box(in.readDouble(), in.readDouble(), in.readDouble(),
                            in.readDouble(), in.readDouble(), in.readDouble())));
            }
            return new Snapshot(version, session, subscription, observer, dimension, tick, sequence, probe,
                scope, availability, completeness, reason, count == -1 ? null : count, entities);
        });
    }

    public static byte[] encodeProbe(Probe probe) {
        return encode(out -> {
            out.writeInt(probe.protocolRevision()); writeUuid(out, probe.subscriptionId()); out.writeLong(probe.probeSequence());
        });
    }
    public static Probe decodeProbe(byte[] bytes) {
        require(bytes != null && bytes.length <= MAX_PROBE_BYTES, "probe byte budget");
        return decode(bytes, in -> new Probe(in.readInt(), readUuid(in), in.readLong()));
    }

    public static void uuid(String value) {
        require(value != null && value.matches("[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}"), "UUID");
    }
    private static void revision(int value) { require(value == REVISION, "protocol revision"); }
    private static void nonnegative(long value) { require(value >= 0, "negative sequence/tick"); }
    private static void finite(double value) { require(Double.isFinite(value), "nonfinite coordinate"); }
    private static void require(boolean condition, String message) {
        if (!condition) throw new IllegalArgumentException(message);
    }
    private static void writeUuid(DataOutputStream out, String value) throws IOException {
        UUID uuid = UUID.fromString(value);
        out.writeLong(uuid.getMostSignificantBits()); out.writeLong(uuid.getLeastSignificantBits());
    }
    private static String readUuid(DataInputStream in) throws IOException {
        return new UUID(in.readLong(), in.readLong()).toString();
    }
    private static String readText(DataInputStream in, int limit) throws IOException {
        String value = in.readUTF(); require(value.length() <= limit, "text budget"); return value;
    }
    private static void writeVec(DataOutputStream out, Vec3 value) throws IOException {
        out.writeDouble(value.x()); out.writeDouble(value.y()); out.writeDouble(value.z());
    }
    private static Vec3 readVec(DataInputStream in) throws IOException {
        return new Vec3(in.readDouble(), in.readDouble(), in.readDouble());
    }
    private interface Writer { void write(DataOutputStream out) throws IOException; }
    private interface Reader<T> { T read(DataInputStream in) throws IOException; }
    private static byte[] encode(Writer writer) {
        try {
            var bytes = new ByteArrayOutputStream();
            try (var out = new DataOutputStream(bytes)) { writer.write(out); }
            return bytes.toByteArray();
        } catch (IOException error) { throw new IllegalArgumentException("encoding", error); }
    }
    private static <T> T decode(byte[] bytes, Reader<T> reader) {
        try (var in = new DataInputStream(new ByteArrayInputStream(bytes))) {
            T result = reader.read(in);
            require(in.available() == 0, "trailing bytes");
            return result;
        } catch (IOException error) { throw new IllegalArgumentException("malformed payload", error); }
    }
}
