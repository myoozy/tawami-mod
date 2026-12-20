package me.mzy.tawami.minecraft.network;

import net.minecraft.network.RegistryByteBuf;
import net.minecraft.network.codec.PacketCodec;
import net.minecraft.network.codec.PacketCodecs;
import net.minecraft.network.packet.CustomPayload;
import net.minecraft.util.Identifier;

/**
 * Client -> server driver input snapshot (sent every client tick while driving).
 * Flags bit layout:
 * 0 starter, 1 shift up edge, 2 shift down edge, 3 range box toggle edge,
 * 4 shift mode toggle, 5 auto clutch toggle, 6 headlight toggle, 7 left indicator,
 * 8 right indicator, 9 hazard, 10 fog, 11 reset vehicle.
 */
public record VehicleControlPayload(int entityId, float steering, float throttle, float brake, float clutch, int flags)
        implements CustomPayload {
    public static final int FLAG_STARTER = 1;
    public static final int FLAG_SHIFT_UP = 2;
    public static final int FLAG_SHIFT_DOWN = 4;
    public static final int FLAG_RANGE_BOX = 8;
    public static final int FLAG_SHIFT_MODE = 16;
    public static final int FLAG_AUTO_CLUTCH = 32;
    public static final int FLAG_HEADLIGHT = 64;
    public static final int FLAG_LEFT_INDICATOR = 128;
    public static final int FLAG_RIGHT_INDICATOR = 256;
    public static final int FLAG_HAZARD = 512;
    public static final int FLAG_FOG = 1024;
    public static final int FLAG_RESET = 2048;

    public static final CustomPayload.Id<VehicleControlPayload> ID =
            new CustomPayload.Id<>(Identifier.of("tawami", "vehicle_control"));
    public static final PacketCodec<RegistryByteBuf, VehicleControlPayload> CODEC = PacketCodec.tuple(
            PacketCodecs.INTEGER, VehicleControlPayload::entityId,
            PacketCodecs.FLOAT, VehicleControlPayload::steering,
            PacketCodecs.FLOAT, VehicleControlPayload::throttle,
            PacketCodecs.FLOAT, VehicleControlPayload::brake,
            PacketCodecs.FLOAT, VehicleControlPayload::clutch,
            PacketCodecs.INTEGER, VehicleControlPayload::flags,
            VehicleControlPayload::new
    );

    @Override
    public Id<? extends CustomPayload> getId() {
        return ID;
    }
}
