package com.mc2p.fixture;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import net.minecraft.entity.Entity;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.server.MinecraftServer;
import net.minecraft.util.math.Box;
import net.minecraft.util.math.Vec3d;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Test evidence only. Never read by the formal actor or observation component. */
public final class AggroFixtureEvidence {
    public static final Gson JSON = new GsonBuilder().serializeNulls().create();
    private AggroFixtureEvidence() {}

    public static Map<String, Object> map(Object... entries) {
        Map<String, Object> result = new LinkedHashMap<>();
        for (int i = 0; i < entries.length; i += 2) result.put((String) entries[i], entries[i + 1]);
        return result;
    }

    public static Object read(Object record, String method) {
        try { return record.getClass().getMethod(method).invoke(record); }
        catch (ReflectiveOperationException e) { throw new IllegalStateException("aggro fixture API mismatch: " + method, e); }
    }

    public static List<Double> vector(Vec3d v) { return List.of(v.x, v.y, v.z); }
    public static List<Double> box(Box b) { return List.of(b.minX, b.minY, b.minZ, b.maxX, b.maxY, b.maxZ); }

    public static Map<String, Object> entity(ZombieEntity zombie) {
        Entity target = zombie.getTarget();
        return map("entity_uuid", zombie.getUuidAsString(), "network_entity_id", zombie.getId(),
            "entity_type", "minecraft:zombie", "position", vector(zombie.getPos()),
            "velocity_blocks_per_tick", vector(zombie.getVelocity()), "bounding_box", box(zombie.getBoundingBox()),
            "current_target_uuid", target == null ? null : target.getUuidAsString(),
            "is_baby", zombie.isBaby(), "alive", zombie.isAlive(), "removed", zombie.isRemoved());
    }

    public static Map<String, Object> snapshot(Object snapshot) {
        Map<String, Object> result = map();
        String[][] names = {{"protocolRevision", "protocol_revision"}, {"serverSessionId", "server_session_id"},
            {"subscriptionId", "subscription_id"}, {"observerUuid", "observer_uuid"}, {"dimension", "dimension"},
            {"serverTick", "server_tick"}, {"sequence", "sequence"}, {"probeSequence", "probe_sequence"},
            {"scopeId", "scope_id"}, {"availability", "availability"}, {"completeness", "completeness"},
            {"reasonCode", "reason_code"}, {"totalMatchingCount", "total_matching_count"}};
        for (String[] name : names) result.put(name[1], read(snapshot, name[0]));
        List<Object> entities = new ArrayList<>();
        for (Object e : (List<?>) read(snapshot, "entities")) {
            Object p = read(e, "position"), v = read(e, "velocityBlocksPerTick"), b = read(e, "boundingBox");
            entities.add(map("entity_uuid", read(e, "entityUuid"), "network_entity_id", read(e, "networkEntityId"),
                "entity_type", read(e, "entityType"),
                "position", List.of(read(p, "x"), read(p, "y"), read(p, "z")),
                "velocity_blocks_per_tick", List.of(read(v, "x"), read(v, "y"), read(v, "z")),
                "bounding_box", List.of(read(b, "minX"), read(b, "minY"), read(b, "minZ"),
                    read(b, "maxX"), read(b, "maxY"), read(b, "maxZ"))));
        }
        result.put("entities", entities);
        return result;
    }

    public static int encodedBytes(Object snapshot) {
        try {
            Class<?> protocol = Class.forName("com.mc2p.aggro.AggroProtocol");
            byte[] bytes = (byte[]) protocol.getMethod("encodeSnapshot", snapshot.getClass()).invoke(null, snapshot);
            return (int) protocol.getMethod("framedBytes", int.class).invoke(null, bytes.length);
        } catch (ReflectiveOperationException e) { throw new IllegalStateException("aggro fixture codec API mismatch", e); }
    }

    public static void append(MinecraftServer server, Map<String, Object> event) {
        append(server.getRunDirectory().resolve("server-aggro-fixture-events.jsonl"), event);
    }

    public static synchronized void append(Path path, Map<String, Object> event) {
        try {
            Files.writeString(path, JSON.toJson(event) + "\n", StandardCharsets.UTF_8,
                StandardOpenOption.CREATE, StandardOpenOption.APPEND);
        } catch (IOException e) { throw new IllegalStateException("aggro fixture evidence write failed", e); }
    }
}
