package com.mc2p.deployment.mixin;

import java.util.List;
import net.minecraft.client.sound.Sound;
import net.minecraft.client.sound.SoundContainer;
import net.minecraft.client.sound.WeightedSoundSet;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.gen.Accessor;

@Mixin(WeightedSoundSet.class)
public interface WeightedSoundSetAccessor {
    @Accessor("sounds")
    List<SoundContainer<Sound>> mc2p$getSamples();
}
