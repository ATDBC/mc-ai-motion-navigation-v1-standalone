package com.mc2p.deployment;

import com.mc2p.aggro.AggroPayloads;
import com.mc2p.aggro.AggroProbePayload;
import com.mc2p.aggro.ServerAggroPayload;
import com.mc2p.observation.ClientObservationCollector;
import com.mc2p.observation.ClientServerAggroNetworking;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayConnectionEvents;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;

/** Fabric typed callbacks already run on the client thread; no additional executor. */
final class ServerAggroClientBridge {
    private ServerAggroClientBridge() {}
    static void install() {
        AggroPayloads.register();
        ClientPlayConnectionEvents.JOIN.register((handler, sender, client) -> ClientServerAggroNetworking.reset());
        ClientPlayConnectionEvents.DISCONNECT.register((handler, client) -> ClientServerAggroNetworking.reset());
        ClientPlayNetworking.registerGlobalReceiver(ServerAggroPayload.ID, (payload, context) -> {
            ClientServerAggroNetworking.synchronizeLifecycle(context.client());
            var time = ClientObservationCollector.diagnosticSampleClock();
            ClientServerAggroNetworking.receiveSnapshot(payload.snapshot(), time.sampledAtMonotonicNs());
        });
        ClientTickEvents.START_CLIENT_TICK.register(client -> {
            ClientServerAggroNetworking.synchronizeLifecycle(client);
            if (client.world == null || client.player == null || client.getNetworkHandler() == null) return;
            // PLAY channel registration is complete here; absent means unsupported.
            boolean available = ClientPlayNetworking.canSend(AggroProbePayload.ID);
            var cache = ClientServerAggroNetworking.cache();
            cache.componentAvailable(available);
            var time = ClientObservationCollector.diagnosticSampleClock();
            var probe = cache.nextProbe(time.sampledAtMonotonicNs());
            if (probe != null) ClientPlayNetworking.send(new AggroProbePayload(probe));
        });
    }
}
