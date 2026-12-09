package com.mc2p.fixture.mixin;

import com.llamalad7.mixinextras.injector.wrapoperation.Operation;
import com.llamalad7.mixinextras.injector.wrapoperation.WrapOperation;
import com.mc2p.fixture.EntityTruthFixture;
import net.minecraft.entity.Entity;
import net.minecraft.entity.damage.DamageSource;
import net.minecraft.entity.projectile.PersistentProjectileEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;

@Mixin(PersistentProjectileEntity.class)
public abstract class TruthArrowImpactMixin {
    @WrapOperation(method = "onEntityHit", at = @At(value = "INVOKE",
        target = "Lnet/minecraft/entity/Entity;damage(Lnet/minecraft/entity/damage/DamageSource;F)Z"))
    private boolean mc2p$recordArrowImpact(Entity target, DamageSource source, float amount,
                                           Operation<Boolean> original) {
        // The arrow can reach the robot even if vanilla rejects its damage.
        EntityTruthFixture.recordArrowHit(target, source);
        return original.call(target, source, amount);
    }
}
