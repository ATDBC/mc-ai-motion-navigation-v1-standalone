package com.mc2p.aggro;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

public record ServerAggroPayload(AggroProtocol.Snapshot snapshot) implements CustomPayload {
    public static final Id<ServerAggroPayload> ID = new Id<>(Identifier.of("mc2p", "server_aggro_v1"));
    public static final PacketCodec<RegistryByteBuf, ServerAggroPayload> CODEC = new PacketCodec<>() {
        @Override public ServerAggroPayload decode(RegistryByteBuf buffer) {
            var value = AggroProtocol.decodeSnapshot(buffer.readByteArray(AggroProtocol.MAX_BYTES - 3));
            if (buffer.isReadable()) throw new IllegalArgumentException("trailing payload bytes");
            return new ServerAggroPayload(value);
        }
        @Override public void encode(RegistryByteBuf buffer, ServerAggroPayload value) {
            buffer.writeByteArray(AggroProtocol.encodeSnapshot(value.snapshot()));
        }
    };
    @Override public Id<? extends CustomPayload> getId() { return ID; }
}
