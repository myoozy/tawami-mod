package me.mzy.tawami.minecraft.server;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.entity.PhysicsVehicleEntity;
import me.mzy.tawami.minecraft.network.VehicleLightStatePayload;
import me.mzy.tawami.minecraft.network.VehicleNodePayload;
import me.mzy.tawami.minecraft.network.VehiclePositionPayload;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerLifecycleEvents;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerTickEvents;
import net.fabricmc.fabric.api.networking.v1.PlayerLookup;
import net.fabricmc.fabric.api.networking.v1.ServerPlayNetworking;
import net.minecraft.entity.Entity;
import net.minecraft.server.MinecraftServer;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Lightweight light-state relay. Vehicle physics stays on each client (rider client publishes the
 * authoritative position through the existing VehicleSyncPayload); the server only stores the
 * rider's light state per vehicle and forwards that tiny payload to other tracking clients.
 */
public final class ServerVehicleManager {
    private static final Map<Integer, LightState> STATES = new ConcurrentHashMap<>();
    private static final Map<Integer, NodeState> NODE_STATES = new ConcurrentHashMap<>();
    private static boolean initialized;

    private ServerVehicleManager() {
    }

    public static synchronized void initialize() {
        if (initialized) {
            return;
        }

        initialized = true;
        ServerLifecycleEvents.SERVER_STARTING.register(server -> {
            STATES.clear();
            NODE_STATES.clear();
        });
        ServerLifecycleEvents.SERVER_STOPPING.register(server -> {
            STATES.clear();
            NODE_STATES.clear();
        });
        ServerTickEvents.END_SERVER_TICK.register(ServerVehicleManager::onServerTick);
        Tawami.LOGGER.info("Tawami light-sync relay initialized (client-side vehicle physics)");
    }

    private static void onServerTick(MinecraftServer server) {
        for (Map.Entry<Integer, NodeState> entry : NODE_STATES.entrySet()) {
            PhysicsVehicleEntity entity = entry.getValue().entity;
            if (entity == null || entity.isRemoved()) {
                NODE_STATES.remove(entry.getKey(), entry.getValue());
            }
        }

        if (STATES.isEmpty()) {
            return;
        }

        for (Map.Entry<Integer, LightState> entry : STATES.entrySet()) {
            LightState state = entry.getValue();
            PhysicsVehicleEntity entity = state.entity;
            if (entity == null || entity.isRemoved()) {
                STATES.remove(entry.getKey(), state);
                continue;
            }

            if (!(entity.getWorld() instanceof ServerWorld)) {
                continue;
            }

            VehicleLightStatePayload payload = new VehicleLightStatePayload(
                    entry.getKey(), state.packedControls, state.runtimeFlags, state.evSoc);
            VehiclePositionPayload positionPayload = state.hasPosition
                    ? new VehiclePositionPayload(entry.getKey(), state.x, state.y, state.z, state.yaw)
                    : null;
            for (ServerPlayerEntity player : PlayerLookup.tracking(entity)) {
                if (ServerPlayNetworking.canSend(player, VehicleLightStatePayload.ID)) {
                    ServerPlayNetworking.send(player, payload);
                }
                if (positionPayload != null
                        && player.getVehicle() != entity
                        && ServerPlayNetworking.canSend(player, VehiclePositionPayload.ID)) {
                    ServerPlayNetworking.send(player, positionPayload);
                }
            }
        }
    }

    public static void applyLightState(ServerPlayerEntity player, VehicleLightStatePayload payload) {
        Entity ridden = player.getVehicle();
        if (!(ridden instanceof PhysicsVehicleEntity vehicle) || vehicle.getId() != payload.entityId()) {
            return;
        }

        LightState state = STATES.get(payload.entityId());
        if (state == null) {
            state = new LightState(vehicle);
            STATES.put(payload.entityId(), state);
        }

        state.entity = vehicle;
        state.packedControls = payload.packedControls();
        state.runtimeFlags = payload.runtimeFlags();
        state.evSoc = payload.evSoc();
    }

    public static void applyNodes(ServerPlayerEntity player, VehicleNodePayload payload) {
        Entity ridden = player.getVehicle();
        if (!(ridden instanceof PhysicsVehicleEntity vehicle) || vehicle.getId() != payload.entityId()) {
            return;
        }

        byte[] nodeData = payload.nodeData();
        if (nodeData == null || nodeData.length == 0 || vehicle.isRemoved()) {
            return;
        }

        NODE_STATES.put(payload.entityId(), new NodeState(vehicle, nodeData));
        VehicleNodePayload outgoing = new VehicleNodePayload(payload.entityId(), nodeData);
        for (ServerPlayerEntity tracker : PlayerLookup.tracking(vehicle)) {
            if (tracker != player && ServerPlayNetworking.canSend(tracker, VehicleNodePayload.ID)) {
                ServerPlayNetworking.send(tracker, outgoing);
            }
        }
    }

    public static void applyPosition(ServerPlayerEntity player, PhysicsVehicleEntity vehicle) {
        if (vehicle == null || vehicle.isRemoved()) {
            return;
        }

        LightState state = STATES.get(vehicle.getId());
        if (state == null) {
            state = new LightState(vehicle);
            STATES.put(vehicle.getId(), state);
        }

        state.entity = vehicle;
        state.x = vehicle.getX();
        state.y = vehicle.getY();
        state.z = vehicle.getZ();
        state.yaw = vehicle.getYaw();
        state.hasPosition = true;
    }

    private static final class NodeState {
        volatile PhysicsVehicleEntity entity;
        final byte[] nodeData;

        NodeState(PhysicsVehicleEntity entity, byte[] nodeData) {
            this.entity = entity;
            this.nodeData = nodeData;
        }
    }

    private static final class LightState {
        volatile PhysicsVehicleEntity entity;
        volatile int packedControls;
        volatile int runtimeFlags;
        volatile float evSoc = Float.NaN;
        volatile double x;
        volatile double y;
        volatile double z;
        volatile float yaw;
        volatile boolean hasPosition;

        LightState(PhysicsVehicleEntity entity) {
            this.entity = entity;
        }
    }
}
