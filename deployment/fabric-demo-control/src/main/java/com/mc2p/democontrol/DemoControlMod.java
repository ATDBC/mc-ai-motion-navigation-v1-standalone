package com.mc2p.democontrol;

import net.fabricmc.api.ClientModInitializer;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandRegistrationCallback;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientLifecycleEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.minecraft.text.Text;

/** Human client only: ordinary rendering/input are untouched. No actor observations. */
public final class DemoControlMod implements ClientModInitializer {
    private DemoControlConnection connection;
    private boolean failureReported;
    @Override public void onInitializeClient() {
        connection = DemoControlConnection.fromEnvironment(System.getenv());
        ClientCommandRegistrationCallback.EVENT.register((dispatcher, registry) ->
            DemoCommands.register(dispatcher, command -> {
                if (!connection.submit(command)) {
                    var client = net.minecraft.client.MinecraftClient.getInstance();
                    client.inGameHud.getChatHud().addMessage(Text.literal("[MC2P] command not accepted: control unavailable"));
                }
            }));
        ClientTickEvents.END_CLIENT_TICK.register(client -> {
            // Drain a bounded number on the actual client thread; no queued client.execute backlog.
            for (int i=0; i<8; i++) {
                String message = connection.pollFeedback();
                if (message == null) break;
                client.inGameHud.getChatHud().addMessage(Text.literal("[MC2P] "+message));
            }
            if (!failureReported && connection.failure() != null) {
                failureReported = true;
                client.inGameHud.getChatHud().addMessage(Text.literal("[MC2P] control closed: "+connection.failure()));
            }
        });
        ClientLifecycleEvents.CLIENT_STOPPING.register(client -> connection.close());
        connection.start();
    }
}
