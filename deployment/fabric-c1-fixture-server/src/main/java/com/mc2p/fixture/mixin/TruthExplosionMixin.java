package com.mc2p.fixture.mixin;

import com.mc2p.fixture.EntityTruthFixture;
import net.minecraft.entity.Entity;
import net.minecraft.entity.damage.DamageSource;
import net.minecraft.particle.ParticleEffect;
import net.minecraft.registry.entry.RegistryEntry;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.sound.SoundEvent;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.World;
import net.minecraft.world.explosion.Explosion;
import net.minecraft.world.explosion.ExplosionBehavior;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

@Mixin(ServerWorld.class)
public abstract class TruthExplosionMixin {
    @Inject(method = "createExplosion", at = @At("RETURN"))
    private void mc2p$recordExplosion(
            Entity source, DamageSource damage, ExplosionBehavior behavior,
            double x, double y, double z, float power, boolean createFire, World.ExplosionSourceType sourceType,
            ParticleEffect smallParticle, ParticleEffect largeParticle, RegistryEntry<SoundEvent> sound,
            CallbackInfoReturnable<Explosion> ci) {
        EntityTruthFixture.recordExplosion((ServerWorld) (Object) this, source,
            new Vec3d(x, y, z), ci.getReturnValue());
    }
}
