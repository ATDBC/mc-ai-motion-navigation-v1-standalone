package com.mc2p.deployment.mixin;

import com.mc2p.observation.ClientSoundObservation;
import java.util.HashSet;
import java.util.Set;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.sound.Sound;
import net.minecraft.client.sound.SoundInstance;
import net.minecraft.client.sound.SoundManager;
import net.minecraft.client.sound.SoundSystem;
import net.minecraft.client.sound.WeightedSoundSet;
import net.minecraft.entity.Entity;
import net.minecraft.text.TranslatableTextContent;
import net.minecraft.util.Identifier;
import org.spongepowered.asm.mixin.Final;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

@Mixin(SoundSystem.class)
public abstract class WorldSoundPlaybackMixin {
    @Shadow @Final private SoundManager loader;

    @Inject(method = "play(Lnet/minecraft/client/sound/SoundInstance;)V", at = @At("HEAD"))
    private void mc2p$captureWorldSound(SoundInstance instance, CallbackInfo ci) {
        if (instance.isRelative() || !instance.canPlay()
                || !(instance instanceof AbstractSoundInstanceAccessor sound)) return;
        MinecraftClient client = MinecraftClient.getInstance();
        ClientPlayerEntity player = client.player;
        if (player == null || client.world == null || player.getWorld() != client.world) return;

        WeightedSoundSet set = loader.get(instance.getId());
        if (set == null || set.getSubtitle() == null
                || !(set.getSubtitle().getContent() instanceof TranslatableTextContent subtitle)) return;
        String key = subtitle.getKey();
        if (key.startsWith("subtitles.")) key = key.substring("subtitles.".length());
        if (key.isBlank()) return;

        // AbstractSoundInstance.getVolume reads the chosen sample and may draw a
        // random multiplier. Read the instance volume before vanilla selects it.
        float volume = sound.mc2p$getInstanceVolume();
        if (!(volume > 0.0f)) return;
        int radius = mc2p$largestRadius(set, new HashSet<>());
        if (radius < 0) return;

        Entity entity = instance instanceof EntityTrackingSoundInstanceAccessor tracking
                ? tracking.mc2p$getSoundEntity() : null;
        ClientSoundObservation.record(player, key,
                entity == null ? instance.getX() : entity.getX(),
                entity == null ? instance.getY() : entity.getY(),
                entity == null ? instance.getZ() : entity.getZ(),
                volume, radius, instance.getAttenuationType() == SoundInstance.AttenuationType.NONE);
    }

    @Unique
    private int mc2p$largestRadius(WeightedSoundSet set, Set<WeightedSoundSet> parents) {
        if (set == null || !parents.add(set)) return -1;
        int largest = -1;
        for (var sample : ((WeightedSoundSetAccessor) set).mc2p$getSamples()) {
            if (sample instanceof Sound sound && sound.getWeight() > 0) {
                largest = Math.max(largest, sound.getAttenuation());
            } else if (sample instanceof SoundEventReferenceAccessor reference) {
                Identifier event = reference.mc2p$getReferencedEvent();
                largest = Math.max(largest, mc2p$largestRadius(loader.get(event), parents));
            }
        }
        parents.remove(set);
        return largest;
    }
}
