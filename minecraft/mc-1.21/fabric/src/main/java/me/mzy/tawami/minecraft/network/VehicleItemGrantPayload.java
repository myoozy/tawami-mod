package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/** Client request (Creative mode) to receive a configured vehicle spawner item. */
public record VehicleItemGrantPayload(String vehicleName, String pcFileName, String paintColor) implements CustomPayload {
    public static final Id<VehicleItemGrantPayload> ID =
            new Id<>(Identifier.of("tawami", "vehicle_item_grant"));

    public static final PacketCodec<RegistryByteBuf, VehicleItemGrantPayload> CODEC = PacketCodec.tuple(
            PacketCodecs.STRING, VehicleItemGrantPayload::vehicleName,
            PacketCodecs.STRING, VehicleItemGrantPayload::pcFileName,
            PacketCodecs.STRING, VehicleItemGrantPayload::paintColor,
            VehicleItemGrantPayload::new
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }
}
