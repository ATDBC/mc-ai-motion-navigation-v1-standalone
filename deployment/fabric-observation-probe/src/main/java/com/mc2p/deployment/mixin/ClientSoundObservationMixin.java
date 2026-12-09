package com.mc2p.deployment.mixin;

import com.google.gson.JsonObject;
import com.mc2p.observation.ClientObservationCollector;
import com.mc2p.observation.ClientObservationRequestV3;
import com.mc2p.observation.ClientSoundObservation;
import net.minecraft.client.MinecraftClient;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

@Mixin(value = ClientObservationCollector.class, remap = false)
public abstract class ClientSoundObservationMixin {
    @Inject(method = "collectState", at = @At("RETURN"))
    private static void mc2p$appendSounds(
            MinecraftClient client, long generation, ClientObservationRequestV3 request,
            CallbackInfoReturnable<JsonObject> callback) {
        ClientSoundObservation.append(callback.getReturnValue(), client, generation);
    }
}
