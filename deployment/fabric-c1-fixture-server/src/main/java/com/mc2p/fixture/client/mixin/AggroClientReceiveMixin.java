package com.mc2p.fixture.client.mixin;

import com.mc2p.fixture.client.AggroClientFixture;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Pseudo;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Coerce;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

@Pseudo
@Mixin(targets = "com.mc2p.observation.ClientServerAggroNetworking", remap = false)
public abstract class AggroClientReceiveMixin {
    @Inject(method = "receiveSnapshot", at = @At("HEAD"), cancellable = true, remap = false)
    private static void mc2p$holdUnobservedTail(@Coerce Object snapshot, long nowNs, CallbackInfo ci) {
        if (AggroClientFixture.beforeReceive(snapshot, nowNs)) ci.cancel();
    }

    @Inject(method = "receiveSnapshot", at = @At("RETURN"), remap = false)
    private static void mc2p$recordAggro(@Coerce Object snapshot, long nowNs, CallbackInfo ci) {
        AggroClientFixture.received(snapshot, nowNs);
    }
}
