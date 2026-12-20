package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/** Lightweight server -> tracking clients coordinate sync (entity id + position + yaw). */
public record VehiclePositionPayload(int entityId, double x, double y, double z, float yaw) implements CustomPayload {
    public static final CustomPayload.Id<VehiclePositionPayload> ID =
            new CustomPayload.Id<>(Identifier.of("tawami", "vehicle_position"));
    public static final PacketCodec<RegistryByteBuf, VehiclePositionPayload> CODEC = PacketCodec.tuple(
            PacketCodecs.INTEGER, VehiclePositionPayload::entityId,
            PacketCodecs.DOUBLE, VehiclePositionPayload::x,
            PacketCodecs.DOUBLE, VehiclePositionPayload::y,
            PacketCodecs.DOUBLE, VehiclePositionPayload::z,
            PacketCodecs.FLOAT, VehiclePositionPayload::yaw,
            VehiclePositionPayload::new
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }
}
