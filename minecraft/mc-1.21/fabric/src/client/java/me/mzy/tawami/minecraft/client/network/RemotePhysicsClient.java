package me.mzy.tawami.minecraft.client.network;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.entity.PhysicsVehicleEntity;
import me.mzy.tawami.minecraft.network.ServerHelloPayload;
import me.mzy.tawami.minecraft.network.VehicleLightStatePayload;
import me.mzy.tawami.minecraft.network.VehicleNodePayload;
import me.mzy.tawami.minecraft.network.VehiclePositionPayload;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import net.fabricmc.api.EnvType;
import net.fabricmc.api.Environment;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayConnectionEvents;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.client.MinecraftClient;
import net.minecraft.entity.Entity;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * Client-side light-sync receiver. Vehicle physics stays local on every client; when the server
 * announces the light-sync relay, clients forward their own vehicle's light state and apply
 * other vehicles' light snapshots received from the server.
 */
@Environment(EnvType.CLIENT)
public final class RemotePhysicsClient {
    private static volatile boolean enabled;

    private RemotePhysicsClient() {
    }

    public static void registerClient() {
        ClientPlayNetworking.registerGlobalReceiver(ServerHelloPayload.ID, (payload, context) ->
                context.client().execute(() -> {
                    if (payload.protocolVersion() == ServerHelloPayload.PROTOCOL_VERSION) {
                        enable(payload.protocolVersion());
                    } else {
                        Tawami.LOGGER.warn("Tawami server protocol {} is not supported by this client ({})",
                                payload.protocolVersion(), ServerHelloPayload.PROTOCOL_VERSION);
                    }
                }));
        ClientPlayNetworking.registerGlobalReceiver(VehicleLightStatePayload.ID, (payload, context) ->
                context.client().execute(() -> applyLightState(context.client(), payload)));
        ClientPlayNetworking.registerGlobalReceiver(VehiclePositionPayload.ID, (payload, context) ->
                context.client().execute(() -> applyPosition(context.client(), payload)));
        ClientPlayNetworking.registerGlobalReceiver(VehicleNodePayload.ID, (payload, context) ->
                context.client().execute(() -> applyNodes(context.client(), payload)));
        ClientPlayConnectionEvents.DISCONNECT.register((handler, client) -> disable());
    }

    private static void applyNodes(MinecraftClient client, VehicleNodePayload payload) {
        if (client.world == null) {
            return;
        }

        Entity raw = client.world.getEntityById(payload.entityId());
        if (!(raw instanceof PhysicsVehicleEntity entity)) {
            return;
        }

        if (client.player != null && client.player.getVehicle() == entity) {
            return;
        }

        SoftBodyVehicle vehicle = ClientVehicleManager.getVehicle(payload.entityId());
        byte[] data = payload.nodeData();
        if (vehicle == null || data == null) {
            return;
        }

        NodeContainer nodes = vehicle.nodes;
        int count = Math.min(nodes.count, data.length / 6);
        if (count <= 0) {
            return;
        }

        System.arraycopy(nodes.renderSnapCurrX, 0, nodes.renderSnapPrevX, 0, count);
        System.arraycopy(nodes.renderSnapCurrY, 0, nodes.renderSnapPrevY, 0, count);
        System.arraycopy(nodes.renderSnapCurrZ, 0, nodes.renderSnapPrevZ, 0, count);
        ByteBuffer buffer = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        float inverseScale = 1.0f / VehicleNodePayload.QUANT_SCALE;
        for (int i = 0; i < count; i++) {
            float x = buffer.getShort() * inverseScale;
            float y = buffer.getShort() * inverseScale;
            float z = buffer.getShort() * inverseScale;
            nodes.posX[i] = x;
            nodes.posY[i] = y;
            nodes.posZ[i] = z;
            nodes.renderSnapCurrX[i] = x;
            nodes.renderSnapCurrY[i] = y;
            nodes.renderSnapCurrZ[i] = z;
        }
    }

    private static void applyPosition(MinecraftClient client, VehiclePositionPayload payload) {
        if (client.world == null) {
            return;
        }

        Entity raw = client.world.getEntityById(payload.entityId());
        if (!(raw instanceof PhysicsVehicleEntity entity)) {
            return;
        }

        if (client.player != null && client.player.getVehicle() == entity) {
            return;
        }

        double previousX = entity.getX();
        double previousY = entity.getY();
        double previousZ = entity.getZ();
        entity.prevX = previousX;
        entity.prevY = previousY;
        entity.prevZ = previousZ;
        entity.setPosition(payload.x(), payload.y(), payload.z());
        entity.setYaw(payload.yaw());
    }

    public static boolean isEnabled() {
        return enabled;
    }

    private static void enable(int protocolVersion) {
        if (enabled) {
            return;
        }

        enabled = true;
        Tawami.LOGGER.info("Tawami light sync enabled (protocol {}; client-side physics remains active)", protocolVersion);
    }

    private static void disable() {
        enabled = false;
    }

    private static void applyLightState(MinecraftClient client, VehicleLightStatePayload payload) {
        if (!enabled || client.world == null) {
            return;
        }

        Entity entity = client.world.getEntityById(payload.entityId());
        if (!(entity instanceof PhysicsVehicleEntity)) {
            return;
        }

        if (client.player != null && client.player.getVehicle() == entity) {
            return;
        }

        SoftBodyVehicle vehicle = ClientVehicleManager.getVehicle(payload.entityId());
        if (vehicle == null) {
            return;
        }

        int runtime = payload.runtimeFlags();
        boolean running = (runtime & VehicleLightStatePayload.RUNTIME_RUNNING) != 0;
        boolean reverse = (runtime & VehicleLightStatePayload.RUNTIME_REVERSE) != 0;
        boolean braking = (runtime & VehicleLightStatePayload.RUNTIME_BRAKE) != 0;
        boolean leftBlink = (runtime & VehicleLightStatePayload.RUNTIME_LEFT_BLINK) != 0;
        boolean rightBlink = (runtime & VehicleLightStatePayload.RUNTIME_RIGHT_BLINK) != 0;
        vehicle.lighting.applyPackedControls(payload.packedControls());
        vehicle.lighting.applyNetworkRuntime(running, reverse, braking, payload.evSoc(), leftBlink, rightBlink);
    }
}
