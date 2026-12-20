package me.mzy.tawami.minecraft.client.render;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehicleCameraEffectsTest {
    @Test
    void restingCameraHasNoOffsetOrShake() {
        VehicleCameraEffects.Sample sample = VehicleCameraEffects.sample(0.0f, 0.0f, 0.0f, 0.0f, false);
        assertEquals(0.0f, sample.forwardOffset(), 1.0e-6f);
        assertEquals(0.0f, sample.rightOffset(), 1.0e-6f);
        assertEquals(0.0f, sample.upOffset(), 1.0e-6f);
        assertEquals(0.0f, sample.yawDegrees(), 1.0e-6f);
        assertEquals(0.0f, sample.pitchDegrees(), 1.0e-6f);
    }

    @Test
    void accelerationPullsCameraBackAndTiltsUpWhileBrakingPushesForwardAndDown() {
        VehicleCameraEffects.Sample accelerating = VehicleCameraEffects.sample(0.4f, 1.0f, 12.0f, 4500.0f, true);
        assertTrue(accelerating.forwardOffset() < -0.06f, "acceleration should lag the camera backward");
        assertTrue(accelerating.pitchDegrees() < -0.5f, "positive acceleration should tip the view up");

        VehicleCameraEffects.Sample braking = VehicleCameraEffects.sample(0.4f, -1.0f, 12.0f, 2500.0f, true);
        assertTrue(braking.forwardOffset() > 0.06f, "braking should push the camera forward");
        assertTrue(braking.pitchDegrees() > 0.5f, "negative acceleration should dip the view down");
        assertTrue(braking.forwardOffset() > accelerating.forwardOffset());
        assertTrue(braking.pitchDegrees() > accelerating.pitchDegrees());
    }

    @Test
    void extremeAccelerationIsClamped() {
        VehicleCameraEffects.Sample sample = VehicleCameraEffects.sample(0.2f, 50.0f, 0.0f, 0.0f, false);
        VehicleCameraEffects.Sample atLimit = VehicleCameraEffects.sample(0.2f, 1.5f, 0.0f, 0.0f, false);
        assertEquals(atLimit, sample);
        assertTrue(sample.forwardOffset() < -0.12f);
        assertTrue(sample.forwardOffset() >= -0.15f);
        assertTrue(sample.pitchDegrees() < -1.8f);
        assertTrue(sample.pitchDegrees() >= -2.2f);
    }

    @Test
    void shakeGrowsWithSpeedAndEngineRpmAndIsDeterministic() {
        float idlePeak = 0.0f;
        float fastPeak = 0.0f;
        float fastRpmPeak = 0.0f;
        for (int i = 0; i < 400; i++) {
            float t = i * 0.01f;
            VehicleCameraEffects.Sample fast = VehicleCameraEffects.sample(t, 0.0f, 28.0f, 1000.0f, true);
            VehicleCameraEffects.Sample fastRpm = VehicleCameraEffects.sample(t, 0.0f, 28.0f, 7000.0f, true);
            VehicleCameraEffects.Sample slow = VehicleCameraEffects.sample(t, 0.0f, 0.0f, 1000.0f, true);
            fastPeak = Math.max(fastPeak, Math.abs(fast.upOffset()));
            fastRpmPeak = Math.max(fastRpmPeak, Math.abs(fastRpm.upOffset()));
            idlePeak = Math.max(idlePeak, Math.abs(slow.upOffset()));
        }
        assertTrue(idlePeak > 0.0f);
        assertTrue(fastPeak > idlePeak);
        assertTrue(fastRpmPeak > fastPeak);
        assertEquals(
                VehicleCameraEffects.sample(1.23f, 0.2f, 15.0f, 3000.0f, true),
                VehicleCameraEffects.sample(1.23f, 0.2f, 15.0f, 3000.0f, true));
    }

    @Test
    void updateSmoothsAccelerationAndResetClearsState() {
        VehicleCameraEffects effects = new VehicleCameraEffects();
        VehicleCameraEffects.Sample first = effects.update(0.016f, 1.0f, 0.0f, 0.0f, false);
        assertTrue(first.forwardOffset() < 0.0f);
        assertTrue(first.forwardOffset() > -0.02f, "first frame should ease in without snapping");
        assertTrue(effects.smoothedAccelG() > 0.0f);
        assertTrue(effects.smoothedAccelG() < 1.0f);
        for (int i = 0; i < 120; i++) {
            effects.update(0.016f, 1.0f, 0.0f, 0.0f, false);
        }
        assertTrue(effects.smoothedAccelG() > 0.95f);
        effects.reset();
        assertEquals(0.0f, effects.smoothedAccelG(), 1.0e-6f);
        VehicleCameraEffects.Sample afterReset = effects.update(0.016f, 1.0f, 0.0f, 0.0f, false);
        assertTrue(afterReset.forwardOffset() > -0.02f, "reset should restart from a neutral sample");
    }
}
