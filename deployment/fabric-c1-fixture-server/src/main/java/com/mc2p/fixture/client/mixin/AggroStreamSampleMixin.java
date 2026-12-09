package com.mc2p.fixture.client.mixin;

import com.mc2p.fixture.client.AggroClientFixture;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Pseudo;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

@Pseudo
@Mixin(targets = "com.mc2p.observation.ClientObservationCollector", remap = false)
public abstract class AggroStreamSampleMixin {
    @Inject(method = "collectV3Diagnostic", at = @At("RETURN"), remap = false)
    private static void mc2p$latchObservedAggro(CallbackInfoReturnable<Object> result) {
        AggroClientFixture.collected(result.getReturnValue());
    }
}
