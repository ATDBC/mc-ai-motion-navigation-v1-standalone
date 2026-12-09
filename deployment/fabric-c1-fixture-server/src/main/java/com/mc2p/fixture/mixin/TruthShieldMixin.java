package com.mc2p.fixture.mixin;

import com.mc2p.fixture.EntityTruthFixture;
import net.minecraft.entity.LivingEntity;
import net.minecraft.entity.damage.DamageSource;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

@Mixin(LivingEntity.class)
public abstract class TruthShieldMixin {
    // This branch runs only after blockedByShield succeeded, including hits that return false.
    @Inject(method = "damage", at = @At(value = "INVOKE",
        target = "Lnet/minecraft/entity/LivingEntity;damageShield(F)V"))
    private void mc2p$recordBlock(DamageSource source, float amount, CallbackInfoReturnable<Boolean> ci) {
        EntityTruthFixture.recordDamage((LivingEntity) (Object) this, source, 0, amount);
    }
}
