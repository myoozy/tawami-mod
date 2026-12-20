package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/**
 * Server -> client vehicle snapshot.
 * nodeData is little-endian float32 triplets (x, y, z) of every soft-body node relative to the entity origin.
 * Control.runtimeFlags bits: 0 running, 1 reverse, 2 brake lights, 3 left blink phase, 4 right blink phase, 5 electric drive.
 */
public record VehicleStatePayload(int entityId, double x, double y, double z,
                                  VehicleStatePayload.Control control, byte[] nodeData) implements CustomPayload {
    public static final int RUNTIME_RUNNING = 1;
    public static final int RUNTIME_REVERSE = 2;
    public static final int RUNTIME_BRAKE = 4;
    public static final int RUNTIME_LEFT_BLINK = 8;
    public static final int RUNTIME_RIGHT_BLINK = 16;
    public static final int RUNTIME_ELECTRIC = 32;

    public static final CustomPayload.Id<VehicleStatePayload> ID =
            new CustomPayload.Id<>(Identifier.of("tawami", "vehicle_state"));
    public static final PacketCodec<RegistryByteBuf, Control> CONTROL_CODEC = PacketCodec.tuple(
            PacketCodecs.INTEGER, Control::packedControls,
            PacketCodecs.INTEGER, Control::runtimeFlags,
            PacketCodecs.FLOAT, Control::evSoc,
            PacketCodecs.FLOAT, Control::rpm,
            PacketCodecs.STRING, Control::gearDisplay,
            Control::new
    );
    public static final PacketCodec<RegistryByteBuf, VehicleStatePayload> CODEC = PacketCodec.tuple(
            PacketCodecs.INTEGER, VehicleStatePayload::entityId,
            PacketCodecs.DOUBLE, VehicleStatePayload::x,
            PacketCodecs.DOUBLE, VehicleStatePayload::y,
            PacketCodecs.DOUBLE, VehicleStatePayload::z,
            CONTROL_CODEC, VehicleStatePayload::control,
            PacketCodecs.BYTE_ARRAY, VehicleStatePayload::nodeData,
            VehicleStatePayload::new
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }

    public record Control(int packedControls, int runtimeFlags, float evSoc, float rpm, String gearDisplay) {
    }
}
