package com.mc2p.fixture.mixin;

import com.mc2p.fixture.ServerAggroFixture;
import net.minecraft.entity.LivingEntity;
import net.minecraft.entity.damage.DamageSource;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

@Mixin(LivingEntity.class)
public abstract class AggroDamageMixin {
    @Unique private float mc2p$aggroHealthBefore;
    @Inject(method = "damage", at = @At("HEAD"))
    private void mc2p$aggroBeforeDamage(DamageSource source, float amount, CallbackInfoReturnable<Boolean> ci) {
        mc2p$aggroHealthBefore = ((LivingEntity) (Object) this).getHealth();
    }
    @Inject(method = "damage", at = @At("RETURN"))
    private void mc2p$aggroAfterDamage(DamageSource source, float amount, CallbackInfoReturnable<Boolean> ci) {
        LivingEntity entity = (LivingEntity) (Object) this;
        ServerAggroFixture.damage(entity, source.getAttacker(), amount, ci.getReturnValue(),
            mc2p$aggroHealthBefore, entity.getHealth());
    }
}
