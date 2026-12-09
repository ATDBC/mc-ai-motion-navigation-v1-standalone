package com.mc2p.fixture.client.mixin;

import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Pseudo;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/** A real second client with no competing Python IPC transport. */
@Pseudo
@Mixin(targets = "com.mc2p.deployment.DeploymentObservationProbe", remap = false)
public abstract class AggroHelperProbeMixin {
    @Inject(method = "onInitializeClient", at = @At("HEAD"), cancellable = true, remap = false)
    private void mc2p$helperProbe(CallbackInfo ci) {
        if (Boolean.getBoolean("mc2p.aggroFixture.helper")) ci.cancel();
    }
}
