package me.mzy.tawami.simulation.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class WheelVisualInterpolationTest {
    private static final int NODE_COUNT = 11;
    private static final int AXLE_A = 0;
    private static final int AXLE_B = 1;
    private static final int BODY = 10;
    private static final int RAYS = 4;
    private static final double HUB_RADIUS = 0.3;
    private static final double ROTATION = 2.0;

    @Test
    void rotatesSpinningWheelNodesAroundTheAxleWithoutShrinkingTheRadius() {
        WheelContainer wheels = wheel();
        float[][] lower = positions(0.0);
        float[][] upper = positions(ROTATION);
        float[] outX = new float[NODE_COUNT];
        float[] outY = new float[NODE_COUNT];
        float[] outZ = new float[NODE_COUNT];

        WheelVisualInterpolation.applySeparate(
                wheels, NODE_COUNT,
                lower[0], lower[1], lower[2],
                upper[0], upper[1], upper[2],
                0.5f, outX, outY, outZ);

        for (int ray = 0; ray < RAYS; ray++) {
            double expectedAngle = ray * Math.PI * 0.5 + ROTATION * 0.5;
            assertWheelNode(outX, outY, outZ, 2 + ray, expectedAngle);
            assertWheelNode(outX, outY, outZ, 6 + ray, expectedAngle);
        }
    }

    @Test
    void timelineSamplesWheelsByRotationAndBodyNodesLinearly() {
        PhysicsRenderTimeline timeline = new PhysicsRenderTimeline();
        WheelContainer wheels = wheel();
        float[][] lower = positions(0.0);
        float[][] upper = positions(ROTATION);
        PhysicsRenderTimeline.Writer writer = timeline.beginStep(
                0L, 50_000_000L, 2,
                0.0, 0.0, 0.0,
                lower[0], lower[1], lower[2], NODE_COUNT, wheels);
        assertTrue(writer.publish(1, 50_000_000L, upper[0], upper[1], upper[2]));

        float[] outX = new float[NODE_COUNT];
        float[] outY = new float[NODE_COUNT];
        float[] outZ = new float[NODE_COUNT];
        assertTrue(timeline.sampleAtTickDelta(0.5f, outX, outY, outZ, NODE_COUNT));

        for (int ray = 0; ray < RAYS; ray++) {
            double expectedAngle = ray * Math.PI * 0.5 + ROTATION * 0.5;
            assertWheelNode(outX, outY, outZ, 2 + ray, expectedAngle);
            assertWheelNode(outX, outY, outZ, 6 + ray, expectedAngle);
        }
        assertEquals(0.0f, outX[BODY], 1.0e-4f);
        assertEquals(0.0f, outY[BODY], 1.0e-4f);
        assertEquals(5.0f, outZ[BODY], 1.0e-4f);
    }

    private static void assertWheelNode(float[] outX, float[] outY, float[] outZ,
                                        int node, double expectedAngle) {
        double y = outY[node];
        double z = outZ[node];
        assertEquals(0.0f, outX[node], 1.0e-4f);
        assertEquals(HUB_RADIUS, Math.hypot(y, z), 1.0e-4);
        double angle = wrap(Math.atan2(z, y));
        assertEquals(0.0, wrap(angle - expectedAngle), 1.0e-3);
    }

    private static double wrap(double angle) {
        while (angle > Math.PI) angle -= Math.PI * 2.0;
        while (angle < -Math.PI) angle += Math.PI * 2.0;
        return angle;
    }

    private static WheelContainer wheel() {
        WheelContainer wheels = new WheelContainer(null);
        wheels.count = 1;
        wheels.node1[0] = AXLE_A;
        wheels.node2[0] = AXLE_B;
        wheels.numRays[0] = RAYS;
        wheels.tireRadius[0] = 0.0f;
        int base = 0;
        for (int ray = 0; ray < RAYS; ray++) {
            wheels.hubOuterNodes[base + ray] = 2 + ray;
            wheels.hubInnerNodes[base + ray] = 6 + ray;
            wheels.tireInnerNodes[base + ray] = -1;
            wheels.tireOuterNodes[base + ray] = -1;
        }
        return wheels;
    }

    private static float[][] positions(double angle) {
        float[] x = new float[NODE_COUNT];
        float[] y = new float[NODE_COUNT];
        float[] z = new float[NODE_COUNT];
        x[AXLE_A] = -0.5f;
        x[AXLE_B] = 0.5f;
        for (int ray = 0; ray < RAYS; ray++) {
            double lowerAngle = ray * Math.PI * 0.5;
            double upperAngle = lowerAngle + angle;
            y[2 + ray] = (float) (Math.cos(upperAngle) * HUB_RADIUS);
            z[2 + ray] = (float) (Math.sin(upperAngle) * HUB_RADIUS);
            y[6 + ray] = (float) (Math.cos(upperAngle) * HUB_RADIUS);
            z[6 + ray] = (float) (Math.sin(upperAngle) * HUB_RADIUS);
        }
        z[BODY] = (float) (angle / ROTATION * 10.0);
        return new float[][]{x, y, z};
    }
}
