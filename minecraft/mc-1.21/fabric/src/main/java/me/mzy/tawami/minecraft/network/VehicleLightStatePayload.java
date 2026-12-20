package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/**
 * Lightweight light-state sync payload (both directions).
 * runtimeFlags bits: 0 running, 1 reverse, 2 brake lights, 3 left blink phase, 4 right blink phase, 5 electric drive.
 */
public record VehicleLightStatePayload(int entityId, int packedControls, int runtimeFlags, float evSoc)
        implements CustomPayload {
    public static final int RUNTIME_RUNNING = 1;
    public static final int RUNTIME_REVERSE = 2;
    public static final int RUNTIME_BRAKE = 4;
    public static final int RUNTIME_LEFT_BLINK = 8;
    public static final int RUNTIME_RIGHT_BLINK = 16;
    public static final int RUNTIME_ELECTRIC = 32;

    public static final CustomPayload.Id<VehicleLightStatePayload> ID =
            new CustomPayload.Id<>(Identifier.of("tawami", "vehicle_light_state"));
    public static final PacketCodec<RegistryByteBuf, VehicleLightStatePayload> CODEC = PacketCodec.tuple(
            PacketCodecs.INTEGER, VehicleLightStatePayload::entityId,
            PacketCodecs.INTEGER, VehicleLightStatePayload::packedControls,
            PacketCodecs.INTEGER, VehicleLightStatePayload::runtimeFlags,
            PacketCodecs.FLOAT, VehicleLightStatePayload::evSoc,
            VehicleLightStatePayload::new
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }
}
