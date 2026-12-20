package me.mzy.tawami.minecraft.client.render;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class LatchDebugRendererTest {
    @Test
    void proximityFadesSmoothlyAroundTheCrosshair() {
        float centered = LatchDebugRenderer.proximityFactor(2.0, 0.0, 0.1, 5.0);
        float near = LatchDebugRenderer.proximityFactor(2.0, 0.05 * 0.05, 0.1, 5.0);
        float edge = LatchDebugRenderer.proximityFactor(2.0, 0.25 * 0.25, 0.1, 5.0);
        float far = LatchDebugRenderer.proximityFactor(2.0, 2.0 * 2.0, 0.1, 5.0);
        assertEquals(1.0f, centered, 1.0e-6f);
        assertTrue(near > 0.5f && near < 1.0f);
        assertTrue(edge > 0.0f && edge < near);
        assertEquals(0.0f, far, 0.0f);
    }

    @Test
    void proximityIgnoresTargetsBehindOrOutOfReach() {
        assertEquals(0.0f, LatchDebugRenderer.proximityFactor(-1.0, 0.0, 0.1, 5.0), 0.0f);
        assertEquals(0.0f, LatchDebugRenderer.proximityFactor(10.0, 0.0, 0.1, 5.0), 0.0f);
        assertEquals(0.0f, LatchDebugRenderer.proximityFactor(Double.NaN, 0.0, 0.1, 5.0), 0.0f);
        assertEquals(0.0f, LatchDebugRenderer.proximityFactor(1.0, Double.NaN, 0.1, 5.0), 0.0f);
    }
}
