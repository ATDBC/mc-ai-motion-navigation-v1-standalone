package com.mc2p.aggro;

import net.fabricmc.fabric.api.networking.v1.PayloadTypeRegistry;

public final class AggroPayloads {
    private static boolean registered;
    private AggroPayloads() {}
    public static synchronized void register() {
        if (registered) return;
        PayloadTypeRegistry.playC2S().register(AggroProbePayload.ID, AggroProbePayload.CODEC);
        PayloadTypeRegistry.playS2C().register(ServerAggroPayload.ID, ServerAggroPayload.CODEC);
        registered = true;
    }
}
