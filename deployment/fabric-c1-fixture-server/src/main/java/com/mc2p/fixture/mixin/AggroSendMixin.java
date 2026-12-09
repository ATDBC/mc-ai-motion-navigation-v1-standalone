package com.mc2p.fixture.mixin;

import com.mc2p.fixture.ServerAggroFixture;
import net.minecraft.network.packet.Packet;
import net.minecraft.network.packet.s2c.common.CustomPayloadS2CPacket;
import net.minecraft.server.network.ServerCommonNetworkHandler;
import net.minecraft.server.network.ServerPlayNetworkHandler;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/** Test-only channel blocker. The formal server still samples and encodes every tick. */
@Mixin(ServerCommonNetworkHandler.class)
public abstract class AggroSendMixin {
    @Inject(method = "sendPacket", at = @At("HEAD"), cancellable = true)
    private void mc2p$aggroFixtureSend(Packet<?> packet, CallbackInfo ci) {
        if ((Object) this instanceof ServerPlayNetworkHandler handler
                && packet instanceof CustomPayloadS2CPacket custom
                && ServerAggroFixture.beforeSend(handler.player.getUuid(), custom.payload())) ci.cancel();
    }
}
