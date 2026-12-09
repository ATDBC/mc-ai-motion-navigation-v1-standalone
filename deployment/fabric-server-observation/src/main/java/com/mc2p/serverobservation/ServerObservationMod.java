package com.mc2p.serverobservation;

import com.mc2p.aggro.AggroPayloads;
import com.mc2p.aggro.AggroProbePayload;
import com.mc2p.aggro.AggroProtocol;
import com.mc2p.aggro.ServerAggroPayload;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.UUID;
import net.fabricmc.api.ModInitializer;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerEntityEvents;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerLifecycleEvents;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerTickEvents;
import net.fabricmc.fabric.api.networking.v1.ServerPlayConnectionEvents;
import net.fabricmc.fabric.api.networking.v1.ServerPlayNetworking;
import net.minecraft.server.MinecraftServer;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;

/** Passive production observation. No fixture commands, scene tags, or testing switches. */
public final class ServerObservationMod implements ModInitializer {
    private static String sessionId = UUID.randomUUID().toString();
    private static long tick;
    private static ServerObservationRecipients recipients;

    public static String currentSessionId() { return sessionId; }
    public static long currentTick() { return tick; }
    public static AggroProtocol.Snapshot lastSnapshot(UUID observer) {
        return recipients == null ? null : recipients.lastSnapshot(observer);
    }
    @Override public void onInitialize() {
        AggroPayloads.register();
        recipients = new ServerObservationRecipients(ServerObservationRecipients.parseAuthorized(
            System.getProperty("mc2p.serverObservation.observers", "")));
        ServerLifecycleEvents.SERVER_STARTING.register(server -> {
            sessionId = UUID.randomUUID().toString(); tick = 0; recipients.clear();
        });
        ServerLifecycleEvents.SERVER_STOPPED.register(server -> recipients.clear());
        ServerPlayNetworking.registerGlobalReceiver(AggroProbePayload.ID, (payload, context) -> {
            var player = context.player();
            recipients.probe(player.getUuid(), dimension(player.getServerWorld()), payload.probe());
        });
        ServerPlayConnectionEvents.DISCONNECT.register((handler, server) -> recipients.disconnect(handler.player.getUuid()));
        ServerEntityEvents.ENTITY_UNLOAD.register((entity, world) -> {
            UUID target = ServerAggroSampler.recipientTargetAtUnload(entity, world);
            if (target != null) recipients.populationChanged(target, dimension(world));
        });
        ServerTickEvents.END_SERVER_TICK.register(ServerObservationMod::sampleAndSend);
    }
    private static String dimension(ServerWorld world) { return world.getRegistryKey().getValue().toString(); }
    private static void sampleAndSend(MinecraftServer server) {
        tick++;
        var active = recipients.connections();
        var dimensions = new HashMap<ServerWorld, HashSet<UUID>>();
        for (var entry : active.entrySet()) {
            var player = server.getPlayerManager().getPlayer(entry.getKey());
            if (player == null || !player.isAlive() || player.isRemoved()
                    || !ServerPlayNetworking.canSend(player, ServerAggroPayload.ID)
                    || !dimension(player.getServerWorld()).equals(entry.getValue().dimension())) continue;
            if (!recipients.authorized(entry.getKey())) {
                send(player, entry.getValue(), null, "observer_not_authorized");
                continue;
            }
            dimensions.computeIfAbsent(player.getServerWorld(), ignored -> new HashSet<>()).add(player.getUuid());
        }
        for (var dimensionEntry : dimensions.entrySet()) {
            Map<UUID, ServerAggroScan.Group> groups;
            try { groups = ServerAggroSampler.sample(dimensionEntry.getKey(), dimensionEntry.getValue()); }
            catch (RuntimeException failure) {
                for (UUID uuid : dimensionEntry.getValue())
                    send(server.getPlayerManager().getPlayer(uuid), active.get(uuid), null, "server_sample_unavailable");
                continue;
            }
            for (UUID uuid : dimensionEntry.getValue()) {
                var state = active.get(uuid);
                send(server.getPlayerManager().getPlayer(uuid), state, groups.get(uuid),
                    state.consumePopulationChanged() ? "server_population_changed" : null);
            }
        }
    }
    private static void send(ServerPlayerEntity player, ServerObservationRecipients.Subscription state,
                             ServerAggroScan.Group group, String failure) {
        boolean truncated = failure == null && group.truncated();
        var snapshot = new AggroProtocol.Snapshot(AggroProtocol.REVISION, sessionId, state.subscriptionId(),
            player.getUuidAsString(), state.dimension(), tick, state.nextSequence(), state.probeSequence(),
            AggroProtocol.SCOPE, failure == null ? "available" : "unavailable",
            failure == null ? (truncated ? "truncated" : "complete") : "unknown",
            failure != null ? failure : (truncated ? "snapshot_truncated" : null),
            failure == null ? group.totalMatchingCount() : null,
            failure == null && !truncated ? group.entities() : List.of());
        snapshot = AggroProtocol.fitBudget(snapshot);
        ServerPlayNetworking.send(player, new ServerAggroPayload(snapshot));
        state.sent(snapshot);
    }
}
