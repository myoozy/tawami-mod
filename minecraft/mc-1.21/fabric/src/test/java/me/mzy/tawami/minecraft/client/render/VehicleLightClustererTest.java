package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.LampCircuit;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic tests for JBeam light clustering, crash shutoff/splitting, and stacked cookie baking. */
class VehicleLightClustererTest {

    private static SoftBodyVehicle createSyntheticVehicle() {
        SoftBodyVehicle v = new SoftBodyVehicle("synthetic_car");
        // 3 chassis nodes defining an orthonormal vertical prop frame:
        // node 0 = origin (0, 0.75, 2), node 1 = +X right (-1, 0.75, 2), node 2 = +Y up (0, 1.75, 2)
        // => ex = (-1,0,0), ey = (0,1,0) [up], ez = ex x ey = (0,0,-1) [backward]
        // With PropRuntime's localObjectToProp: object +Y -> -ez = (0,0,+1) [forward], object +Z -> +ey = (0,1,0) [up].
        v.nodes.count = 6;
        setNode(v, 0, 0f, 0.75f, 2f);
        setNode(v, 1, -1f, 0.75f, 2f);
        setNode(v, 2, 0f, 1.75f, 2f);
        // Second independent frame for a side-mounted lamp or bent lamp (starts identical)
        setNode(v, 3, -0.75f, 0.75f, 2f);
        setNode(v, 4, -1.75f, 0.75f, 2f);
        setNode(v, 5, -0.75f, 1.75f, 2f);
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
    void dualHeadlightsMergeIntoOneSolverConeWithParallaxSeparatedDualBeamsInCookie() {
        SoftBodyVehicle v = createSyntheticVehicle();
        // Left lowbeam at x = +0.75 (ex = -X -> baseTransX = -0.75), right lowbeam at x = -0.75
        v.lights.register(false, "lowbeam", "headlight_L", 0, 1, 2,
                3f, 0f, 0f, 0f, 0f, 0f, false,
                -0.75f, 0f, 0f, true, 0f, 0f, 0f, false,
                1.0f, 0.93f, 0.80f, 35f, 0.8f, 25f, 65f, true, null);
        v.lights.register(false, "lowbeam", "headlight_R", 3, 4, 5,
                3f, 0f, 0f, 0f, 0f, 0f, false,
                0f, 0f, 0f, false, 0f, 0f, 0f, false,
                1.0f, 0.93f, 0.80f, 35f, 0.8f, 25f, 65f, true, null);

        VehicleLightClusterer clusterer = new VehicleLightClusterer();

        // Headlamps off -> 0 active clusters
        assertEquals(0, clusterer.evaluateAndCluster(v, samplerFor(v)));

        // Turn on lowbeam -> BOTH merge into 1 solver cluster with 2 members
        v.lamps.press(LampCircuit.Control.HEADLAMPS);
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        VehicleLightClusterer.Cluster dual = clusterer.cluster(0);
        assertEquals(2, dual.memberCount);
        assertTrue(dual.castShadows);
        long dualSignature = dual.signature;

        // Bake stacked parallax cookie: border must be strictly black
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
        // Near-bumper rows (bottom of cookie): left & right beams separate with a darker center grille gap!
        int nearLeft = regionRedSum(eyes, size, 24, 48, 96, 118);
        int nearCenter = regionRedSum(eyes, size, 56, 72, 96, 118);
        int nearRight = regionRedSum(eyes, size, 80, 104, 96, 118);
        double avgSide = 0.5 * (nearLeft + nearRight) / (24.0 * 22.0);
        double avgCenter = nearCenter / (16.0 * 22.0);
        assertTrue(avgSide > avgCenter * 1.25,
                "Near-bumper cookie should show two separated left/right beams with darker center gap: side="
                        + avgSide + " center=" + avgCenter);

        // Mid-road rows: overlapping center is brighter than a single lamp, AND outer horizontal wings stay bright!
        int midDualCenter = regionRedSum(eyes, size, 52, 76, 62, 78);
        int midOuterLeft = regionRedSum(eyes, size, 16, 36, 62, 78);
        int midOuterRight = regionRedSum(eyes, size, 92, 112, 62, 78);
        double avgOuterWing = 0.5 * (midOuterLeft + midOuterRight) / (20.0 * 16.0);
        assertTrue(avgOuterWing > 55.0,
                "Wide horizontal FOV should illuminate outer thirds of the beam clearly: avgOuterWing=" + avgOuterWing);

        // Break the left headlight via deformGroup -> 1 surviving lamp with new signature & lower center overlap
        v.triggerDeformGroup("headlight_L");
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        assertNotEquals(dualSignature, clusterer.cluster(0).signature);
        int[] singleEyes = new int[size * size];
        VehicleLightClusterer.bakeClusterCookie(clusterer.cluster(0), size, singleEyes, null);
        int midSingleCenter = regionRedSum(singleEyes, size, 52, 76, 62, 78);
        assertTrue(midDualCenter > midSingleCenter * 1.3,
                "Overlapping dual beams must brighten the center zone: dual=" + midDualCenter
                        + " single=" + midSingleCenter);
    }

    @Test
    void redTaillightOnLowHighBeamStaysShortAuxSignal() {
        SoftBodyVehicle v = createSyntheticVehicle();
        // Red taillight driven by "lowhighbeam" with lightRange=12 -> must NOT become a 25-block highbeam!
        v.lights.register(false, "lowhighbeam", null, 0, 1, 2,
                0f, 0f, 180f, 0f, 0f, 0f, false,
                0f, 0f, 0f, false, 0f, 0f, 0f, false,
                1.0f, 0.08f, 0.05f, 12f, 0.7f, 30f, 90f, false, null);
        v.lamps.press(LampCircuit.Control.HEADLAMPS);
        v.lamps.press(LampCircuit.Control.HEADLAMPS); // highbeam state

        VehicleLightClusterer clusterer = new VehicleLightClusterer();
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        assertFalse(clusterer.cluster(0).castShadows);
        assertTrue(clusterer.cluster(0).frame.range < 7.0f,
                "Red taillight range must stay short, got " + clusterer.cluster(0).frame.range);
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

    @Test
    void mirroredObliqueHousingFramesAimForwardAndStayUprightWhenClustered() {
        SoftBodyVehicle v = new SoftBodyVehicle("synthetic_mirrored");
        v.nodes.count = 6;
        // Right housing frame: idX points inward (+X), idY points up (+Y) -> ez points forward (+Z),
        // so baseRotation.x = -180 aims object +Y (-ez) straight forward (+Z) with inverted raw object +Z (-Y).
        setNode(v, 0, -0.8f, 0.7f, 2.0f);
        setNode(v, 1, -0.5f, 0.7f, 2.0f);
        setNode(v, 2, -0.8f, 1.0f, 2.0f);
        // Left mirrored housing frame: idX points inward (-X), idY points up (+Y) -> ez points backward (-Z),
        // so baseRotation.x = 0 aims object +Y (-ez) straight forward (+Z) with upright raw object +Z (+Y).
        setNode(v, 3, 0.8f, 0.7f, 2.0f);
        setNode(v, 4, 0.5f, 0.7f, 2.0f);
        setNode(v, 5, 0.8f, 1.0f, 2.0f);

        v.lights.register(false, "lowbeam", null, 0, 1, 2,
                -180f, 0f, 0f, 0f, 0f, 0f, false,
                0f, 0f, 0f, false, 0f, 0f, 0f, false,
                1f, 0.95f, 0.9f, 40f, 1.0f, 25f, 65f, true, null);
        v.lights.register(false, "lowbeam", null, 3, 4, 5,
                0f, 0f, 0f, 0f, 0f, 0f, false,
                0f, 0f, 0f, false, 0f, 0f, 0f, false,
                1f, 0.95f, 0.9f, 40f, 1.0f, 25f, 65f, true, null);

        v.lamps.press(LampCircuit.Control.HEADLAMPS);
        VehicleLightClusterer clusterer = new VehicleLightClusterer();
        assertEquals(1, clusterer.evaluateAndCluster(v, samplerFor(v)));
        VehicleLightClusterer.Cluster merged = clusterer.cluster(0);
        assertEquals(2, merged.memberCount);
        assertTrue(merged.frame.forward.z > 0.99f, "Merged beam must aim forward (+Z), got " + merged.frame.forward);
        assertTrue(merged.frame.up.y > 0.99f && Float.isFinite(merged.frame.up.y),
                "Merged beam up vector must stay finite and upright (+Y), got " + merged.frame.up);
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
