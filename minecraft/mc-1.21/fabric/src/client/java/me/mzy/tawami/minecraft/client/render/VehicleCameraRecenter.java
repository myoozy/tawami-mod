package me.mzy.tawami.minecraft.client.render;

import net.minecraft.util.math.MathHelper;

/**
 * Auto-recenters the driver's look direction behind the vehicle after the
 * player stops moving the mouse. The mixin applies the returned blend to both
 * the render camera and the player's yaw/pitch so the rotation stays consistent
 * with vanilla interpolation and dismounting.
 */
public final class VehicleCameraRecenter {
    /** Player look delta above this (degrees per frame) counts as active mouse look. */
    public static final float LOOK_ACTIVITY_THRESHOLD_DEGREES = 0.02f;
    /** Idle time after the last mouse movement before recentering starts. */
    public static final float IDLE_BEFORE_RECENTER_SECONDS = 1.0f;
    /** Extra ramp-in time so recentering eases in instead of snapping. */
    public static final float RAMP_SECONDS = 0.35f;
    /** Exponential recenter rate (per second) once fully ramped in. */
    public static final float RECENTER_RATE = 4.5f;
    private static final float MAX_FRAME_DT = 0.1f;

    private float idleSeconds;
    private boolean hasLastLook;
    private float lastYaw;
    private float lastPitch;

    public void reset() {
        idleSeconds = 0.0f;
        hasLastLook = false;
        lastYaw = 0.0f;
        lastPitch = 0.0f;
    }

    public float idleSeconds() {
        return idleSeconds;
    }

    public static boolean isLookActivity(float previousYaw, float previousPitch, float yaw, float pitch) {
        return Math.abs(MathHelper.wrapDegrees(yaw - previousYaw))
                + Math.abs(pitch - previousPitch) > LOOK_ACTIVITY_THRESHOLD_DEGREES;
    }

    /**
     * Advances the idle timer and returns the per-frame blend in {@code [0,1)}
     * to apply toward straight-ahead (yaw relative to vehicle = 0, pitch = 0).
     * While the player moves the mouse the idle timer resets and the return is 0.
     */
    public float blend(float yaw, float pitch, float dt, boolean enabled) {
        float step = Float.isFinite(dt) ? Math.max(0.0f, Math.min(MAX_FRAME_DT, dt)) : 0.0f;
        if (!enabled) {
            idleSeconds = 0.0f;
            hasLastLook = false;
            lastYaw = yaw;
            lastPitch = pitch;
            return 0.0f;
        }
        if (!hasLastLook) {
            hasLastLook = true;
            lastYaw = yaw;
            lastPitch = pitch;
            idleSeconds = 0.0f;
            return 0.0f;
        }
        if (isLookActivity(lastYaw, lastPitch, yaw, pitch)) {
            idleSeconds = 0.0f;
        } else {
            idleSeconds = Math.min(10.0f, idleSeconds + step);
        }
        lastYaw = yaw;
        lastPitch = pitch;
        if (idleSeconds <= IDLE_BEFORE_RECENTER_SECONDS) {
            return 0.0f;
        }
        float ramp = clamp((idleSeconds - IDLE_BEFORE_RECENTER_SECONDS) / RAMP_SECONDS, 0.0f, 1.0f);
        return 1.0f - (float) Math.exp(-step * RECENTER_RATE * ramp);
    }

    /**
     * Records the player look after the mixin applied this frame's recenter
     * delta, so that recentering itself is never mistaken for mouse movement.
     */
    public void noteLook(float yaw, float pitch) {
        lastYaw = yaw;
        lastPitch = pitch;
        hasLastLook = true;
    }

    private static float clamp(float value, float min, float max) {
        return Math.max(min, Math.min(max, value));
    }
}
