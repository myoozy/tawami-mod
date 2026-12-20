package me.mzy.tawami.minecraft.client.mixin;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.minecraft.client.render.VehicleCameraController;
import me.mzy.tawami.minecraft.client.render.VehicleCameraEffects;
import me.mzy.tawami.minecraft.client.render.VehicleCameraRecenter;
import me.mzy.tawami.minecraft.entity.PhysicsVehicleEntity;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.render.Camera;
import net.minecraft.entity.Entity;
import net.minecraft.util.math.MathHelper;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.BlockView;
import org.joml.Vector3f;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

@Mixin(Camera.class)
public abstract class VehicleCameraMixin {
    @Unique
    private int tawami$trackedVehicleId = Integer.MIN_VALUE;
    @Unique
    private float tawami$lastVehicleYaw;
    @Unique
    private float tawami$vehicleYawOffset;
    @Unique
    private VehicleCameraEffects tawami$cameraEffects;
    @Unique
    private VehicleCameraRecenter tawami$cameraRecenter;
    @Unique
    private long tawami$lastFrameNanos;

    @Shadow
    protected abstract void setPos(Vec3d pos);

    @Shadow
    protected abstract void setRotation(float yaw, float pitch);

    @Inject(method = "update", at = @At("TAIL"))
    private void tawami$placeVehicleCamera(
            BlockView area, Entity focusedEntity, boolean thirdPerson,
            boolean inverseView, float tickDelta, CallbackInfo ci) {
        if (!(focusedEntity instanceof ClientPlayerEntity player)
                || !(player.getVehicle() instanceof PhysicsVehicleEntity entity)) {
            tawami$finishTracking(focusedEntity);
            return;
        }
        SoftBodyVehicle vehicle = ClientVehicleManager.getVehicle(entity.getId());
        if (vehicle == null) {
            return;
        }

        tawami$ensureCameraState();
        long now = System.nanoTime();
        float frameDt = tawami$lastFrameNanos == 0L
                ? 0.016f
                : (float) ((now - tawami$lastFrameNanos) / 1_000_000_000.0);
        frameDt = Math.max(0.0f, Math.min(0.1f, frameDt));
        tawami$lastFrameNanos = now;

        Float vehicleYaw = VehicleCameraController.resolveVehicleYaw(vehicle, tickDelta);
        if (vehicleYaw == null) {
            tawami$trackedVehicleId = Integer.MIN_VALUE;
            tawami$vehicleYawOffset = 0.0f;
            tawami$cameraRecenter.reset();
        } else if (tawami$trackedVehicleId != entity.getId()) {
            tawami$trackedVehicleId = entity.getId();
            tawami$lastVehicleYaw = vehicleYaw;
            tawami$vehicleYawOffset = 0.0f;
            tawami$cameraEffects.reset();
            tawami$cameraRecenter.reset();
        } else {
            float deltaYaw = MathHelper.wrapDegrees(vehicleYaw - tawami$lastVehicleYaw);
            if (Float.isFinite(deltaYaw)) {
                tawami$vehicleYawOffset = MathHelper.wrapDegrees(
                        tawami$vehicleYawOffset + deltaYaw);
            }
            tawami$lastVehicleYaw = vehicleYaw;
        }

        Camera camera = (Camera) (Object) this;
        if (vehicleYaw != null) {
            // Camera.update has already applied the player's interpolated manual
            // yaw. Add the accumulated vehicle rotation only to this render
            // camera; feeding it back into player.prevYaw/yaw every frame makes
            // vanilla interpolate the automatic motion a second time.
            this.setRotation(
                    camera.getYaw() + tawami$vehicleYawOffset,
                    camera.getPitch()
            );

            // Auto-recenter: once the player has stopped moving the mouse for a
            // short moment, smoothly bring the look direction back behind the
            // vehicle and level the pitch. Apply the same delta to the player's
            // yaw/pitch (and their previous values) so vanilla interpolation and
            // the dismount offset remain consistent.
            float relativeYaw = MathHelper.wrapDegrees(camera.getYaw() - vehicleYaw);
            float recenter = tawami$cameraRecenter.blend(
                    player.getYaw(), player.getPitch(), frameDt, true);
            if (recenter > 0.0001f) {
                float yawDelta = -relativeYaw * recenter;
                float pitchDelta = -camera.getPitch() * recenter;
                this.setRotation(
                        camera.getYaw() + yawDelta,
                        camera.getPitch() + pitchDelta
                );
                player.setYaw(player.getYaw() + yawDelta);
                player.prevYaw += yawDelta;
                player.setPitch(player.getPitch() + pitchDelta);
                player.prevPitch += pitchDelta;
            }
            tawami$cameraRecenter.noteLook(player.getYaw(), player.getPitch());
        } else {
            tawami$cameraRecenter.blend(player.getYaw(), player.getPitch(), frameDt, false);
        }

        // Driving feel: acceleration/braking lag + speed/RPM-induced shake.
        // These offsets only affect this render camera and never feed back into
        // player rotation or physics.
        VehicleCameraEffects.Sample effects = tawami$cameraEffects.update(
                frameDt,
                vehicle.longitudinalAccelG,
                (float) vehicle.horizontalSpeedMps(),
                vehicle.powertrain.debugEngineRPM(),
                vehicle.powertrain.debugRunning()
        );
        if (effects != null) {
            this.setRotation(
                    camera.getYaw() + effects.yawDegrees(),
                    camera.getPitch() + effects.pitchDegrees()
            );
        }

        // Exterior placement depends on Camera#getHorizontalPlane. Resolve it
        // only after applying this frame's automatic vehicle-yaw delta, just as
        // vanilla already does for manual mouse yaw before this tail injection.
        Vec3d position = VehicleCameraController.resolve(
                (Camera) (Object) this, vehicle, thirdPerson, tickDelta);
        if (position != null) {
            if (effects != null) {
                position = tawami$applyCameraOffset(camera, position, effects);
            }
            this.setPos(position);
        }
    }

    @Unique
    private void tawami$ensureCameraState() {
        if (tawami$cameraEffects == null) {
            tawami$cameraEffects = new VehicleCameraEffects();
        }
        if (tawami$cameraRecenter == null) {
            tawami$cameraRecenter = new VehicleCameraRecenter();
        }
    }

    @Unique
    private static Vec3d tawami$applyCameraOffset(
            Camera camera, Vec3d position, VehicleCameraEffects.Sample effects) {
        Vector3f forward = camera.getHorizontalPlane();
        double forwardX = forward.x;
        double forwardZ = forward.z;
        double length = Math.sqrt(forwardX * forwardX + forwardZ * forwardZ);
        if (length > 1.0e-6) {
            forwardX /= length;
            forwardZ /= length;
        } else {
            forwardX = 0.0;
            forwardZ = 1.0;
        }
        double rightX = -forwardZ;
        double rightZ = forwardX;
        return position.add(
                rightX * effects.rightOffset() + forwardX * effects.forwardOffset(),
                effects.upOffset(),
                rightZ * effects.rightOffset() + forwardZ * effects.forwardOffset()
        );
    }

    @Unique
    private void tawami$finishTracking(Entity focusedEntity) {
        if (tawami$trackedVehicleId != Integer.MIN_VALUE
                && focusedEntity instanceof ClientPlayerEntity player
                && Float.isFinite(tawami$vehicleYawOffset)) {
            // Preserve the visible world-facing direction when dismounting,
            // while keeping the per-frame riding path free of player-state
            // feedback.
            player.prevYaw += tawami$vehicleYawOffset;
            player.setYaw(player.getYaw() + tawami$vehicleYawOffset);
            Camera camera = (Camera) (Object) this;
            this.setRotation(
                    camera.getYaw() + tawami$vehicleYawOffset,
                    camera.getPitch()
            );
        }
        tawami$trackedVehicleId = Integer.MIN_VALUE;
        tawami$vehicleYawOffset = 0.0f;
        tawami$lastFrameNanos = 0L;
        if (tawami$cameraEffects != null) {
            tawami$cameraEffects.reset();
        }
        if (tawami$cameraRecenter != null) {
            tawami$cameraRecenter.reset();
        }
    }
}
