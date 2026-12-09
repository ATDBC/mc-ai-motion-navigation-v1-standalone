package com.mc2p.fixture.mixin;

import com.llamalad7.mixinextras.injector.wrapoperation.Operation;
import com.llamalad7.mixinextras.injector.wrapoperation.WrapOperation;
import com.mc2p.fixture.EntityTruthFixture;
import net.minecraft.entity.damage.DamageSource;
import net.minecraft.entity.player.PlayerEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;

@Mixin(PlayerEntity.class)
public abstract class TruthPlayerDamageMixin {
    @WrapOperation(method = "applyDamage", at = @At(value = "INVOKE",
        target = "Lnet/minecraft/entity/player/PlayerEntity;modifyAppliedDamage(Lnet/minecraft/entity/damage/DamageSource;F)F"))
    private float mc2p$recordDamage(PlayerEntity player, DamageSource source, float amount, Operation<Float> original) {
        float applied = original.call(player, source, amount);
        if (amount > 0) {
            // Armor was applied before this call. Zero input on the shield path was already logged.
            EntityTruthFixture.recordDamage(player, source, applied, 0);
        }
        return applied;
    }
}
