package com.mc2p.fixture.mixin;

import com.mc2p.fixture.EntityTruthFixture;
import net.minecraft.network.packet.c2s.play.HandSwingC2SPacket;
import net.minecraft.server.network.ServerPlayNetworkHandler;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

@Mixin(ServerPlayNetworkHandler.class)
abstract class TruthSwingMixin {
    @Inject(method = "onHandSwing", at = @At("TAIL"))
    private void mc2p$recordSwing(HandSwingC2SPacket packet, CallbackInfo ci) {
        EntityTruthFixture.recordSwing(((ServerPlayNetworkHandler) (Object) this).player, packet.getHand());
    }
}
