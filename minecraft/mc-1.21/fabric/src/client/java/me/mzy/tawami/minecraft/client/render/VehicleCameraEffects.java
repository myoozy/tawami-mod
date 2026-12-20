package me.mzy.tawami.minecraft.client.render;

/**
 * Produces subtle driving camera motion without feeding it back into physics:
 * acceleration/braking shifts the camera and tilts its pitch, while speed,
 * engine RPM and idle vibration add a small deterministic road/engine shake.
 *
 * <p>The stateful {@link #update} smooths longitudinal acceleration over a few
 * frames; {@link #sample} is the pure mapping from state to offsets, kept
 * deterministic so it can be unit-tested.</p>
 */
public final class VehicleCameraEffects {
    private static final float ACCEL_SMOOTHING_RATE = 6.0f;
    private static final float MAX_ACCEL_G = 1.5f;
    private static final float MAX_FRAME_DT = 0.1f;
    private static final float SPEED_REFERENCE_MPS = 28.0f;
    private static final float RPM_REFERENCE = 7000.0f;

    private float smoothedAccelG;
    private float elapsedSeconds;
    private boolean hasSample;

    public void reset() {
        smoothedAccelG = 0.0f;
        elapsedSeconds = 0.0f;
        hasSample = false;
    }

    /** Smoothed longitudinal acceleration from the latest physics samples, in g. */
    public float smoothedAccelG() {
        return smoothedAccelG;
    }

    /**
     * Advances the effect by one render frame and returns camera-local offsets.
     * Offsets are in blocks (position) and degrees (rotation); positive
     * {@code forwardOffset} moves toward the camera's horizontal look direction.
     */
    public Sample update(float dt, float longitudinalAccelG, float speedMps, float rpm, boolean running) {
        float step = Float.isFinite(dt) ? Math.max(0.0f, Math.min(MAX_FRAME_DT, dt)) : 0.0f;
        if (hasSample) {
            elapsedSeconds += step;
        } else {
            hasSample = true;
            // Start from rest so the first frame does not snap into an offset.
            smoothedAccelG = 0.0f;
        }
        float target = clamp(finite(longitudinalAccelG), -MAX_ACCEL_G, MAX_ACCEL_G);
        float alpha = 1.0f - (float) Math.exp(-step * ACCEL_SMOOTHING_RATE);
        smoothedAccelG += (target - smoothedAccelG) * alpha;
        return sample(elapsedSeconds, smoothedAccelG, speedMps, rpm, running);
    }

    /**
     * Pure offset mapping. {@code accelG} uses the same convention as the
     * physics telemetry: positive is accelerating forward, negative is braking.
     */
    public static Sample sample(float timeSeconds, float accelG, float speedMps, float rpm, boolean running) {
        float time = finite(timeSeconds);
        float accel = clamp(finite(accelG), -MAX_ACCEL_G, MAX_ACCEL_G);
        float speedFactor = clamp(finite(speedMps) / SPEED_REFERENCE_MPS, 0.0f, 1.0f);
        float rpmFactor = running ? clamp(finite(rpm) / RPM_REFERENCE, 0.0f, 1.0f) : 0.0f;

        // Positive acceleration pulls the camera back and tips the view up;
        // braking pushes it forward and dips the view (Minecraft +pitch = down).
        float forwardOffset = clamp(-accel * 0.09f, -0.22f, 0.22f);
        float upOffset = clamp(accel * 0.012f, -0.03f, 0.03f);
        float pitchDegrees = clamp(-accel * 1.35f, -4.0f, 4.0f);

        boolean vibrating = running || speedFactor > 0.02f;
        float amplitude = vibrating
                ? 0.0015f + 0.0080f * speedFactor + 0.0040f * rpmFactor
                : 0.0f;
        float rightShake = (float) (Math.sin(time * 7.3) * 0.55 + Math.sin(time * 12.9 + 1.4) * 0.35)
                * amplitude * 0.8f;
        float upShake = (float) (Math.sin(time * 9.1) * 0.60 + Math.sin(time * 15.3 + 0.8) * 0.40)
                * amplitude;
        float forwardShake = (float) Math.sin(time * 11.7 + 2.2) * amplitude * 0.45f;
        float yawShake = (float) (Math.sin(time * 8.6 + 0.3) * 0.65 + Math.sin(time * 14.1 + 1.1) * 0.35)
                * amplitude * 15.0f;
        float pitchShake = (float) Math.sin(time * 10.4 + 0.5) * amplitude * 11.0f;

        return new Sample(
                forwardOffset + forwardShake,
                rightShake,
                upOffset + upShake,
                yawShake,
                pitchDegrees + pitchShake
        );
    }

    private static float finite(float value) {
        return Float.isFinite(value) ? value : 0.0f;
    }

    private static float clamp(float value, float min, float max) {
        return Math.max(min, Math.min(max, value));
    }

    /** Camera-local offsets: blocks along right/up/forward, degrees for yaw/pitch. */
    public record Sample(float forwardOffset, float rightOffset, float upOffset,
                         float yawDegrees, float pitchDegrees) {
        public static final Sample ZERO = new Sample(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
}
