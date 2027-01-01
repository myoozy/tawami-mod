package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.LampCircuit;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic tests for JBeam light clustering, crash shutoff/splitting, and stacked cookie baking. */
class VehicleLightClustererTest {

    private static SoftBodyVehicle createSyntheticVehicle() {
        SoftBodyVehicle v = new SoftBodyVehicle("synthetic_car");
        // 3 chassis nodes defining an orthonormal prop frame:
        // node 0 = origin (0, 0.75, 2), node 1 = +X right (-1, 0.75, 2), node 2 = +Y forward (0, 0.75, 3)
        // => ex = (-1,0,0), ey = (0,0,1) [forward], ez = ex x ey = (0,1,0) [up]
        // Default spotlight forward = +ey = (0,0,+1) [forward]!
        v.nodes.count = 6;
        setNode(v, 0, 0f, 0.75f, 2f);
        setNode(v, 1, -1f, 0.75f, 2f);
        setNode(v, 2, 0f, 0.75f, 3f);
        // Second independent frame for a side-mounted lamp or bent lamp (starts identical)
        setNode(v, 3, -0.75f, 0.75f, 2f);
        setNode(v, 4, -1.75f, 0.75f, 2f);
        setNode(v, 5, -0.75f, 0.75f, 3f);
        return v;
    }

    private static void setNode(SoftBodyVehicle v, int idx, float x, float y, float z) {
        v.nodes.baseX[idx] = v.nodes.posX[idx] = x;
        v.nodes.baseY[idx] = v.nodes.posY[idx] = y;
        v.nodes.baseZ[idx] = v.nodes.posZ[idx] = z;
    }

    private static VehicleLightClusterer.NodeSampler samplerFor(SoftBodyVehicle v) {
        return (idx, out) -> {
            if (idx < 0 || idx >= v.nodes.count) return false;
            out[0] = v.nodes.posX[idx];
            out[1] = v.nodes.posY[idx];
            out[2] = v.nodes.posZ[idx];
            return true;
        };
    }

    @Test
    void dualHeadlightsMergeIntoOneClusterWithStackedCookieAndHandleBreakOrBend() {
        SoftBodyVehicle v = createSyntheticVehicle();
        // Left lowbeam at x = +0.75, right lowbeam at x = -0.75
        v.lights.register(false, "lowbeam", "headlight_L", 0, 1, 2,
                3f, 0f, 0f, 0f, 0f, 0f, false,
                0.75f, 0f, 0f, true, 0f, 0f, 0f, false,
                1.0f, 0.93f, 0.80f, 35f, 0.8f, 25f, 65f, true, null);
        v.lights.register(false, "lowbeam", "headlight_R", 3, 4, 5,
                3f, 0f, 0f, 0f, 0f, 0f, false,
                0f, 0f, 0f, false, 0f, 0f, 0f, false,
                1.0f, 0.93f, 0.80f, 35f, 0.8f, 25f, 65f, true, null);

        VehicleLightClusterer clusterer = new VehicleLightClusterer();

        // Headlamps off -> 0 active clusters
        assertEquals(0, clusterer.evaluateAndCluster(v, samplerFor(v)));

        // Turn on lowbeams -> both merge into 1 cluster with 2 members
        v.lamps.press(LampCircuit.Control.HEADLAMPS);
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        VehicleLightClusterer.Cluster dual = clusterer.cluster(0);
        assertEquals(2, dual.memberCount);
        assertTrue(dual.castShadows);
        long dualSignature = dual.signature;

        // Bake stacked cookie: border must be strictly black and interior must be lit
        int size = 128;
        int[] eyes = new int[size * size];
        int[] shadow = new int[size * size];
        VehicleLightClusterer.bakeClusterCookie(dual, size, eyes, shadow);
        for (int i = 0; i < size; i++) {
            assertEquals(0, eyes[i], "Top border must be black");
            assertEquals(0, eyes[(size - 1) * size + i], "Bottom border must be black");
            assertEquals(0, eyes[i * size], "Left border must be black");
            assertEquals(0, eyes[i * size + (size - 1)], "Right border must be black");
        }
        int leftEnergy = regionRedSum(eyes, size, 16, size / 2 - 4, size / 2, size - 16);
        int rightEnergy = regionRedSum(eyes, size, size / 2 + 4, size - 16, size / 2, size - 16);
        assertTrue(leftEnergy > 5000 && rightEnergy > 5000,
                "Both left and right halves should carry strong stacked beam energy: L=" + leftEnergy + " R=" + rightEnergy);

        // Bend the right headlight frame 35 deg sideways -> auto-splits into 2 clusters
        float rad = (float) Math.toRadians(35.0);
        setNode(v, 4, -0.75f - (float) Math.cos(rad), 0.75f, 2f + (float) Math.sin(rad));
        setNode(v, 5, -0.75f + (float) Math.sin(rad), 0.75f, 2f + (float) Math.cos(rad));
        assertEquals(2, clusterer.evaluateAndCluster(v, samplerFor(v)));

        // Restore alignment and break the left headlight via deformGroup -> 1 surviving lamp with new signature
        setNode(v, 4, -1.75f, 0.75f, 2f);
        setNode(v, 5, -0.75f, 0.75f, 3f);
        v.triggerDeformGroup("headlight_L");
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        VehicleLightClusterer.Cluster single = clusterer.cluster(0);
        assertEquals(1, single.memberCount);
        assertNotEquals(dualSignature, single.signature);
    }

    @Test
    void sideWorkLightAndRearBrakeLightStayIndependentFromMainHeadlights() {
        SoftBodyVehicle v = createSyntheticVehicle();
        // Forward lowbeam
        v.lights.register(false, "lowbeam", null, 0, 1, 2,
                3f, 0f, 0f, 0f, 0f, 0f, false,
                0f, 0f, 0f, false, 0f, 0f, 0f, false,
                1.0f, 0.93f, 0.80f, 35f, 0.8f, 25f, 65f, true, null);
        // Side-aimed off-road lamp (90 deg yaw around Z)
        v.lights.register(false, "fog", null, 0, 1, 2,
                3f, 0f, 90f, 0f, 0f, 0f, false,
                0.8f, 0f, 1.0f, true, 0f, 0f, 0f, false,
                1.0f, 0.85f, 0.40f, 22f, 0.8f, 20f, 70f, true, null);
        // Short-range rear brake light (180 deg yaw, no shadows)
        v.lights.register(false, "brakelights", null, 0, 1, 2,
                0f, 0f, 180f, 0f, 0f, 0f, false,
                0f, 3.5f, 0f, true, 0f, 0f, 0f, false,
                1.0f, 0.1f, 0.05f, 5f, 0.7f, 30f, 90f, false, null);

        v.lamps.press(LampCircuit.Control.HEADLAMPS);
        v.lamps.press(LampCircuit.Control.FOG);
        v.lamps.advance(0.05, 1.0, false, true);

        VehicleLightClusterer clusterer = new VehicleLightClusterer();
        assertEquals(3, clusterer.evaluateAndCluster(v, samplerFor(v)));
        assertTrue(clusterer.cluster(0).castShadows);
        assertTrue(clusterer.cluster(1).castShadows);
        assertFalse(clusterer.cluster(2).castShadows);
    }

    @Test
    void lowHighBeamSwitchChangesRangeBrightnessAimAndCookiePattern() {
        SoftBodyVehicle v = createSyntheticVehicle();
        v.lights.register(false, "lowhighbeam", null, 0, 1, 2,
                3f, 0f, 0f, 0f, 0f, 0f, false,
                0f, 0f, 0f, false, 0f, 0f, 0f, false,
                1.0f, 0.93f, 0.80f, 45f, 0.8f, 25f, 65f, true, null);

        VehicleLightClusterer clusterer = new VehicleLightClusterer();

        // Press once -> low beam
        v.lamps.press(LampCircuit.Control.HEADLAMPS);
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        float lowRange = clusterer.cluster(0).frame.range;
        float lowFwdY = clusterer.cluster(0).frame.forward.y;
        long lowSig = clusterer.cluster(0).signature;
        int[] lowEyes = new int[64 * 64];
        VehicleLightClusterer.bakeClusterCookie(clusterer.cluster(0), 64, lowEyes, null);

        // Press twice -> high beam
        v.lamps.press(LampCircuit.Control.HEADLAMPS);
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        float highRange = clusterer.cluster(0).frame.range;
        float highFwdY = clusterer.cluster(0).frame.forward.y;
        long highSig = clusterer.cluster(0).signature;
        int[] highEyes = new int[64 * 64];
        VehicleLightClusterer.bakeClusterCookie(clusterer.cluster(0), 64, highEyes, null);

        assertTrue(highRange >= lowRange + 6f, "High beam must reach farther: low=" + lowRange + " high=" + highRange);
        assertTrue(highFwdY > lowFwdY, "High beam must aim higher than low beam");
        assertNotEquals(lowSig, highSig, "Switching low->high must trigger cookie rebake");
        // Above the cutoff (top quarter of cookie), high beam must emit much more light than low beam.
        int lowUpper = regionRedSum(lowEyes, 64, 16, 48, 4, 24);
        int highUpper = regionRedSum(highEyes, 64, 16, 48, 4, 24);
        assertTrue(highUpper > lowUpper * 3 + 500,
                "High beam should illuminate above low-beam cutoff: lowUpper=" + lowUpper + " highUpper=" + highUpper);
    }

    private static int regionRedSum(int[] abgr, int size, int x0, int x1, int y0, int y1) {
        int sum = 0;
        for (int y = y0; y < y1; y++) {
            int row = y * size;
            for (int x = x0; x < x1; x++) {
                sum += abgr[row + x] & 0xFF;
            }
        }
        return sum;
    }
}
