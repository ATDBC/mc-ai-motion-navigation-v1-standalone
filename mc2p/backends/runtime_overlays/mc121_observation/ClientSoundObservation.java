package com.mc2p.observation;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.mc2p.actions.ClientBehaviorInput;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.util.math.Vec3d;

/** Fabric playback facts at the formal V3 observation boundary. */
public final class ClientSoundObservation {
    private static final ClientHeardSoundBuffer HEARD_SOUNDS = new ClientHeardSoundBuffer();

    private ClientSoundObservation() {}

    public static void record(
            ClientPlayerEntity player, String subtitleKey, double x, double y, double z,
            float volume, int attenuation, boolean noFalloff) {
        Vec3d eye = player.getEyePos();
        float yaw = player.getYaw();
        var bands = HeardSoundQuantization.classify(
                x - eye.x, y - eye.y, z - eye.z, yaw, volume, attenuation, noFalloff);
        if (bands != null) {
            long tick = player.input instanceof ClientBehaviorInput input ? input.sampleCount() : 0L;
            HEARD_SOUNDS.record(player.getWorld(), player, subtitleKey, bands, tick, yaw);
        }
    }

    public static void append(JsonObject root, MinecraftClient client, long generation) {
        JsonArray sounds = ClientObservationJson.array();
        int dropped = 0;
        if (client.world == null || client.player == null) {
            HEARD_SOUNDS.clear();
        } else {
            var heard = HEARD_SOUNDS.snapshot(client.world, client.player, generation);
            dropped = heard.droppedCount();
            for (var event : heard.events()) {
                JsonObject value = ClientObservationJson.object();
                value.addProperty("subtitle_key", event.key().subtitleKey());
                value.addProperty("direction", event.key().direction());
                value.addProperty("loudness", event.key().loudness());
                value.addProperty("heard_movement_tick", event.heardMovementTick());
                value.addProperty("listener_yaw", event.listenerYaw());
                value.addProperty("count", event.count());
                sounds.add(value);
            }
        }
        root.add("heard_sounds", sounds);
        root.addProperty("heard_sounds_dropped", dropped);
    }
}
