package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/** Server -> client handshake announcing that the server relays Tawami client-authoritative vehicle state. */
public record ServerHelloPayload(int protocolVersion) implements CustomPayload {
    public static final int PROTOCOL_VERSION = 2;
    public static final CustomPayload.Id<ServerHelloPayload> ID =
            new CustomPayload.Id<>(Identifier.of("tawami", "server_hello"));
    public static final PacketCodec<RegistryByteBuf, ServerHelloPayload> CODEC = PacketCodec.tuple(
            PacketCodecs.INTEGER, ServerHelloPayload::protocolVersion,
            PacketCodecs.BOOL, payload -> Boolean.FALSE,
            (version, ignored) -> new ServerHelloPayload(version)
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }
}
