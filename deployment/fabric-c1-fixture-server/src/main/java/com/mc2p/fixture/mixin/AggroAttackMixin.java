package com.mc2p.fixture.mixin;

import com.mc2p.fixture.ServerAggroFixture;
import net.minecraft.entity.Entity;
import net.minecraft.entity.mob.MobEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

@Mixin(MobEntity.class)
public abstract class AggroAttackMixin {
    @Inject(method = "tryAttack", at = @At("RETURN"))
    private void mc2p$aggroAttack(Entity target, CallbackInfoReturnable<Boolean> ci) {
        ServerAggroFixture.attack((MobEntity) (Object) this, target, ci.getReturnValue());
    }
}
