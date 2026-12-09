package com.mc2p.fixture.mixin;

import net.minecraft.entity.mob.CreeperEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.gen.Accessor;

@Mixin(CreeperEntity.class)
public interface CreeperFuseAccessor {
    @Accessor("currentFuseTime")
    int mc2p$getCurrentFuseTime();

    @Accessor("lastFuseTime")
    int mc2p$getLastFuseTime();
}
