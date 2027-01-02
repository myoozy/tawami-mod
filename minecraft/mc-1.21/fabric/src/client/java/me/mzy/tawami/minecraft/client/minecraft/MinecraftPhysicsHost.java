package me.mzy.tawami.minecraft.client.minecraft;

import java.util.List;
import me.mzy.tawami.minecraft.entity.PhysicsVehicleEntity;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.simulation.physics.*;
import me.mzy.tawami.assets.jbeam.*;
import me.mzy.tawami.minecraft.client.physics.*;
import me.mzy.tawami.minecraft.network.VehicleSyncPayload;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.client.MinecraftClient;
import net.minecraft.util.math.BlockPos;

/** Minecraft state is captured/published only at the caller-thread step barrier. */
public final class MinecraftPhysicsHost implements PhysicsStepHost {
    private final MinecraftVoxelSampler sampler = new MinecraftVoxelSampler();
    private final BlockPos.Mutable blockPos = new BlockPos.Mutable();
    private final float[] riderAnchor = new float[3];

    @Override public void capture(List<SoftBodyVehicle> vehicles, VoxelSnapshot terrain, double dt) {
        var world = MinecraftClient.getInstance().world;
        for (SoftBodyVehicle vehicle : vehicles) {
            var entity = ClientVehicleManager.entityFor(vehicle);
            if (entity == null || entity.isRemoved()) continue;
            vehicle.setWorldOrigin(entity.getX(), entity.getY(), entity.getZ());
            sampler.capture(world, vehicle, terrain, blockPos, dt);
        }
    }

    @Override public void publish(List<SoftBodyVehicle> vehicles) {
        for (SoftBodyVehicle vehicle : vehicles) {
            var entity = ClientVehicleManager.entityFor(vehicle);
            if (entity == null || entity.isRemoved()) continue;
            vehicle.nodes.writeRenderBuffer();
            entity.setVelocity(0, 0, 0);
            entity.setPos(vehicle.entityX + vehicle.localOriginShift[0],
                    vehicle.entityY + vehicle.localOriginShift[1],
                    vehicle.entityZ + vehicle.localOriginShift[2]);
            boolean isEye = vehicle.resolveRiderAnchor(riderAnchor);
            entity.setRiderAnchor(riderAnchor[0], riderAnchor[1], riderAnchor[2], isEye);
            sendVehicleState(entity, isEye);
        }
    }

    private void sendVehicleState(PhysicsVehicleEntity entity, boolean isEye) {
        if (ClientPlayNetworking.canSend(VehicleSyncPayload.ID)) {
            ClientPlayNetworking.send(new VehicleSyncPayload(entity.getId(),
                    entity.getX(), entity.getY(), entity.getZ(), entity.getYaw(),
                    new VehicleSyncPayload.RiderAnchor(riderAnchor[0], riderAnchor[1], riderAnchor[2], isEye)));
        }
    }
}
