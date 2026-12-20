package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/**
 * Low-frequency soft-body node sync (both directions).
 * nodeData is little-endian int16 triplets (x, y, z) quantized with scale 1/256 block, relative to the entity origin.
 */
public record VehicleNodePayload(int entityId, byte[] nodeData) implements CustomPayload {
    public static final float QUANT_SCALE = 256.0f;
    public static final CustomPayload.Id<VehicleNodePayload> ID =
            new CustomPayload.Id<>(Identifier.of("tawami", "vehicle_nodes"));
    public static final PacketCodec<RegistryByteBuf, VehicleNodePayload> CODEC = PacketCodec.tuple(
            PacketCodecs.INTEGER, VehicleNodePayload::entityId,
            PacketCodecs.BYTE_ARRAY, VehicleNodePayload::nodeData,
            VehicleNodePayload::new
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }
}
