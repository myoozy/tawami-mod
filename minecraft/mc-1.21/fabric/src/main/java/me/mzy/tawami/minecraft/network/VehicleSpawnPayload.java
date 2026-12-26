package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/** Client request to create a server-side vehicle anchor using locally selected assets. */
public record VehicleSpawnPayload(String vehicleName, String pcFileName, String paintColor) implements CustomPayload {
    public VehicleSpawnPayload(String vehicleName, String pcFileName) {
        this(vehicleName, pcFileName, "");
    }

    public static final Id<VehicleSpawnPayload> ID =
            new Id<>(Identifier.of("tawami", "vehicle_spawn"));

    public static final PacketCodec<RegistryByteBuf, VehicleSpawnPayload> CODEC = PacketCodec.tuple(
            PacketCodecs.STRING, VehicleSpawnPayload::vehicleName,
            PacketCodecs.STRING, VehicleSpawnPayload::pcFileName,
            PacketCodecs.STRING, VehicleSpawnPayload::paintColor,
            VehicleSpawnPayload::new
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }
}
