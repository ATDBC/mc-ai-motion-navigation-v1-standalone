package com.mc2p.fixture.mixin;

import com.mc2p.fixture.ServerAggroFixture;
import java.util.Map;
import java.util.Set;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Pseudo;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Coerce;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

/** Measures actual scan start; no clocks or fixture hooks are added to production code. */
@Pseudo
@Mixin(targets = "com.mc2p.serverobservation.ServerAggroSampler", remap = false)
public abstract class AggroSamplerMixin {
    @Inject(method = "sample", at = @At("HEAD"), remap = false)
    private static void mc2p$sampleStarted(@Coerce Object world, Set<?> recipients,
                                         CallbackInfoReturnable<Map<?, ?>> ci) {
        ServerAggroFixture.sampleStarted(world, recipients);
    }

    @Inject(method = "sample", at = @At("RETURN"), remap = false)
    private static void mc2p$sampleCompleted(@Coerce Object world, Set<?> recipients,
                                           CallbackInfoReturnable<Map<?, ?>> ci) {
        ServerAggroFixture.sampleCompleted(world, recipients);
    }
}
