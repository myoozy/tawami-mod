package me.mzy.tawami.minecraft.client.render;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehicleCameraRecenterTest {
    private static final float FRAME = 0.016f;

    @Test
    void recenterWaitsForIdleDelayThenEasesIn() {
        VehicleCameraRecenter recenter = new VehicleCameraRecenter();
        assertEquals(0.0f, recenter.blend(30.0f, 10.0f, FRAME, true), 1e-6f);
        float blend = 0.0f;
        for (int i = 0; i < 90; i++) {
            blend = recenter.blend(30.0f, 10.0f, FRAME, true);
            if (recenter.idleSeconds() <= VehicleCameraRecenter.IDLE_BEFORE_RECENTER_SECONDS) {
                assertEquals(0.0f, blend, 1e-6f);
            }
        }
        assertTrue(recenter.idleSeconds() > VehicleCameraRecenter.IDLE_BEFORE_RECENTER_SECONDS);
        assertTrue(blend > 0.0f && blend < 1.0f);
    }

    @Test
    void mouseLookResetsIdleAndStopsRecenter() {
        VehicleCameraRecenter recenter = new VehicleCameraRecenter();
        for (int i = 0; i < 120; i++) {
            recenter.blend(20.0f, 5.0f, FRAME, true);
        }
        assertTrue(recenter.idleSeconds() > 1.5f);
        assertEquals(0.0f, recenter.blend(20.0f + 3.0f, 5.0f, FRAME, true), 1e-6f);
        assertEquals(0.0f, recenter.idleSeconds(), 1e-6f);
    }

    @Test
    void noteLookAfterApplyingDeltaKeepsRecenterProgress() {
        VehicleCameraRecenter recenter = new VehicleCameraRecenter();
        for (int i = 0; i < 120; i++) {
            recenter.blend(20.0f, 5.0f, FRAME, true);
        }
        float idleBefore = recenter.idleSeconds();
        float blend = recenter.blend(20.0f, 5.0f, FRAME, true);
        assertTrue(blend > 0.0f);
        // Simulate the mixin applying the delta to the player and then noting it.
        float relativeYaw = 20.0f;
        float pitch = 5.0f;
        float newYaw = 20.0f - relativeYaw * blend;
        float newPitch = pitch - pitch * blend;
        recenter.noteLook(newYaw, newPitch);
        float nextBlend = recenter.blend(newYaw, newPitch, FRAME, true);
        assertTrue(recenter.idleSeconds() > idleBefore);
        assertTrue(nextBlend > 0.0f, "recenter delta itself must not reset the idle timer");
    }

    @Test
    void disabledRecenterResetsIdleTimer() {
        VehicleCameraRecenter recenter = new VehicleCameraRecenter();
        for (int i = 0; i < 120; i++) {
            recenter.blend(10.0f, 2.0f, FRAME, true);
        }
        assertTrue(recenter.idleSeconds() > 1.0f);
        assertEquals(0.0f, recenter.blend(10.0f, 2.0f, FRAME, false), 1e-6f);
        assertEquals(0.0f, recenter.idleSeconds(), 1e-6f);
    }

    @Test
    void lookActivityHandlesWrappedYawAndPitch() {
        assertFalse(VehicleCameraRecenter.isLookActivity(359.995f, 0.0f, 0.005f, 0.0f));
        assertTrue(VehicleCameraRecenter.isLookActivity(179.0f, 0.0f, -179.0f, 0.0f));
        assertTrue(VehicleCameraRecenter.isLookActivity(0.0f, 0.0f, 0.0f, 0.5f));
    }
}
