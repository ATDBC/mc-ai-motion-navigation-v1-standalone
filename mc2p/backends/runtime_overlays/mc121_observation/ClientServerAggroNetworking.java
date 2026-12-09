package com.mc2p.observation;

import com.mc2p.aggro.AggroProtocol;
import net.minecraft.client.MinecraftClient;

/** Main-thread lifecycle bridge; Fabric registration is in the deployment adapter. */
public final class ClientServerAggroNetworking {
    private static final ClientServerAggroCache CACHE = new ClientServerAggroCache();
    private static Object world, player, connection;
    private ClientServerAggroNetworking() {}

    public static ClientServerAggroCache cache() { return CACHE; }

    public static void reset() {
        CACHE.clear(); world = player = connection = null;
    }

    public static void synchronizeLifecycle(MinecraftClient client) {
        if (client.world == null || client.player == null || client.getNetworkHandler() == null) {
            reset(); return;
        }
        if (world != client.world || player != client.player || connection != client.getNetworkHandler()) {
            reset();
            world = client.world; player = client.player; connection = client.getNetworkHandler();
            CACHE.begin(client.player.getUuidAsString(), client.world.getRegistryKey().getValue().toString(),
                    ClientObservationCollector.diagnosticSampleClock().clockId());
        }
    }

    public static void receiveSnapshot(AggroProtocol.Snapshot snapshot, long nowNs) {
        CACHE.receive(snapshot, nowNs);
    }
}
