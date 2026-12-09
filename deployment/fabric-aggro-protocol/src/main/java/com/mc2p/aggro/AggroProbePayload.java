package com.mc2p.aggro;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

public record AggroProbePayload(AggroProtocol.Probe probe) implements CustomPayload {
    public static final Id<AggroProbePayload> ID = new Id<>(Identifier.of("mc2p", "aggro_probe_v1"));
    public static final PacketCodec<RegistryByteBuf, AggroProbePayload> CODEC = new PacketCodec<>() {
        @Override public AggroProbePayload decode(RegistryByteBuf buffer) {
            var value = AggroProtocol.decodeProbe(buffer.readByteArray(AggroProtocol.MAX_PROBE_BYTES));
            if (buffer.isReadable()) throw new IllegalArgumentException("trailing payload bytes");
            return new AggroProbePayload(value);
        }
        @Override public void encode(RegistryByteBuf buffer, AggroProbePayload value) {
            buffer.writeByteArray(AggroProtocol.encodeProbe(value.probe()));
        }
    };
    @Override public Id<? extends CustomPayload> getId() { return ID; }
}
