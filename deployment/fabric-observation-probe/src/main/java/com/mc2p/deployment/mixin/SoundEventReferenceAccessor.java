package com.mc2p.deployment.mixin;

import net.minecraft.util.Identifier;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.gen.Accessor;

// SoundManager represents a sounds.json entry of type "event" with this container.
@Mixin(targets = "net.minecraft.client.sound.SoundManager$SoundList$1")
public interface SoundEventReferenceAccessor {
    @Accessor("field_5596")
    Identifier mc2p$getReferencedEvent();
}
