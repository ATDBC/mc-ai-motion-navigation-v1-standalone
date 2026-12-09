package com.mc2p.observation;

import com.google.gson.JsonArray;
import com.google.gson.JsonNull;
import com.google.gson.JsonObject;
import com.mc2p.aggro.AggroProtocol;

/** The collector's revision-1 projection, independent of the Minecraft object reader. */
public final class ClientServerAggroJson {
    private ClientServerAggroJson() {}
    public record LocalIdentity(String entityUuid, boolean removed, String visualTrackId) {}
    @FunctionalInterface public interface Lookup { LocalIdentity byNetworkId(int networkId, String expectedUuid); }

    public static void append(JsonObject root, ClientServerAggroCache cache, Lookup lookup) {
        long completed = root.getAsJsonObject("client_sample")
                .get("completed_at_monotonic_ns").getAsLong();
        var view = cache.view(completed);
        root.addProperty("observation_revision", 1);
        root.add("server_aggro", group(view, lookup));
    }

    public static JsonObject group(ClientServerAggroCache.View view, Lookup lookup) {
        var group = new JsonObject();
        group.addProperty("status", view.status());
        group.addProperty("source_kind", "server_attack_target");
        nullable(group, "reason_code", view.reasonCode());
        group.add("metadata", JsonNull.INSTANCE); group.add("value", JsonNull.INSTANCE);
        var packet = view.snapshot();
        if (packet == null) return group;
        var meta = new JsonObject();
        meta.addProperty("protocol_revision", packet.protocolRevision());
        meta.addProperty("server_session_id", packet.serverSessionId());
        meta.addProperty("subscription_id", packet.subscriptionId());
        meta.addProperty("observer_uuid", packet.observerUuid());
        meta.addProperty("dimension", packet.dimension());
        meta.addProperty("server_tick", packet.serverTick()); meta.addProperty("sequence", packet.sequence());
        meta.addProperty("scope_id", packet.scopeId());
        meta.addProperty("availability", packet.availability());
        meta.addProperty("completeness", packet.completeness());
        meta.addProperty("total_matching_count", packet.totalMatchingCount());
        meta.addProperty("client_clock_id", view.clockId());
        meta.addProperty("received_at_client_monotonic_ns", view.receivedAt());
        meta.addProperty("echoed_probe_sequence", packet.probeSequence());
        meta.addProperty("probe_sent_at_client_monotonic_ns", view.probeSentAt());
        group.add("metadata", meta);
        if (!"valid".equals(view.status())) return group;
        var value = new JsonObject();
        value.addProperty("observer_uuid", packet.observerUuid()); value.addProperty("scope_id", packet.scopeId());
        value.addProperty("server_tick", packet.serverTick()); value.addProperty("sequence", packet.sequence());
        var entities = new JsonArray();
        for (var entity : packet.entities()) {
            var item = new JsonObject();
            item.addProperty("entity_uuid", entity.entityUuid());
            item.addProperty("network_entity_id", entity.networkEntityId()); item.addProperty("entity_type", entity.entityType());
            item.add("position", vector(entity.position())); item.add("velocity_blocks_per_tick", vector(entity.velocityBlocksPerTick()));
            var b = entity.boundingBox();
            item.add("bounding_box", numbers(b.minX(), b.minY(), b.minZ(), b.maxX(), b.maxY(), b.maxZ()));
            LocalIdentity local = lookup.byNetworkId(entity.networkEntityId(), entity.entityUuid());
            String presence = local == null || local.removed() ? "not_loaded"
                    : entity.entityUuid().equals(local.entityUuid()) ? "loaded" : "identity_conflict";
            item.addProperty("client_presence", presence);
            nullable(item, "visual_track_id", "loaded".equals(presence) ? local.visualTrackId() : null);
            entities.add(item);
        }
        value.add("entities", entities); group.add("value", value);
        return group;
    }

    private static JsonArray vector(AggroProtocol.Vec3 v) { return numbers(v.x(), v.y(), v.z()); }
    private static JsonArray numbers(double... values) {
        var result = new JsonArray(); for (double v : values) result.add(v); return result;
    }
    private static void nullable(JsonObject target, String field, String value) {
        if (value == null) target.add(field, JsonNull.INSTANCE); else target.addProperty(field, value);
    }
}
