package me.mzy.tawami.simulation.physics;

import org.joml.Vector3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class LatchOpeningAssistTest {
    @Test
    void axialDriveBalancesForcesAndHoldingSlipsUnderClosingLoad() {
        var vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 1, 2, 0, 3, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("flap", 4, 6, 0, 2, 0, 0, 2, false, false, List.of()));
        vehicle.boundedBeams.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "body", "flap", null, List.of(), 0, List.of(), 0, false,
                0, 0, 0, 10000, 20000, 1, 0, false, 0,
                0.2f, 0.2f, -1, -1, 0.01f, 20000, 150, -1,
                -1, -1, -1, -1, -1, 0, 0, 0, 0, null), 0, 1, 5);
        var assist = LatchOpeningAssist.find(vehicle, 1);
        assertNotNull(assist);
        var nodes = vehicle.nodes;
        float dt = 0.0005f;
        assertTrue(assist.apply(nodes, vehicle.boundedBeams, dt));
        Vector3d bodyForce = new Vector3d(nodes.forceX[0], nodes.forceY[0], nodes.forceZ[0]);
        Vector3d flapForce = new Vector3d(nodes.forceX[1], nodes.forceY[1], nodes.forceZ[1]);
        assertTrue(flapForce.dot(3, 4, 0) > 0.0);
        assertEquals(0.0, bodyForce.add(flapForce, new Vector3d()).length(), 1e-6);
        Vector3d torque = new Vector3d(1, 2, 0).cross(bodyForce).add(new Vector3d(4, 6, 0).cross(flapForce));
        assertEquals(0.0, torque.length(), 1e-4);

        nodes.posX[1] = 4.6f;
        nodes.posY[1] = 6.8f;
        nodes.forceX[0] = 0;
        nodes.forceY[0] = 0;
        nodes.forceX[1] = -12;
        nodes.forceY[1] = -16;
        assertTrue(assist.apply(nodes, vehicle.boundedBeams, dt));
        assertEquals(nodes.forceX[0] / nodes.mass[0], nodes.forceX[1] / nodes.mass[1], 1e-5);
        assertEquals(nodes.forceY[0] / nodes.mass[0], nodes.forceY[1] / nodes.mass[1], 1e-5);

        nodes.velX[1] = -0.6f;
        nodes.velY[1] = -0.8f;
        assertTrue(assist.apply(nodes, vehicle.boundedBeams, dt));
        assertTrue(nodes.velX[1] + dt * nodes.forceX[1] / nodes.mass[1] < 0);
        nodes.posX[1] = 4.5f;
        nodes.posY[1] = 6.65f;
        assertFalse(assist.apply(nodes, vehicle.boundedBeams, dt));
    }

    @Test
    void forceLimitsScaleWithPanelMass() {
        var light = vehicleWithStop(10.0f, 0.0f, 20000.0f, 0.2f);
        var heavy = vehicleWithStop(60.0f, 0.0f, 20000.0f, 0.2f);
        var lightAssist = LatchOpeningAssist.find(light, 1);
        var heavyAssist = LatchOpeningAssist.find(heavy, 1);
        assertNotNull(lightAssist);
        assertNotNull(heavyAssist);
        assertTrue(heavyAssist.maxDriveForce() > lightAssist.maxDriveForce());
        assertTrue(heavyAssist.maxHoldForce() > lightAssist.maxHoldForce());
    }

    @Test
    void prefersLongestStrokeAndFallsBackToSprungStop() {
        var vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("flap", 1, 0, 0, 20, 0, 0, 2, false, false, List.of()));
        // Short-stroke, very stiff gap limiter (index 0)
        addStop(vehicle, 0, 1, 0.0f, 500_000.0f, 0.05f, 1.0f);
        // Long-stroke, softer opening stop (index 1)
        addStop(vehicle, 0, 1, 0.0f, 20_000.0f, 0.5f, 1.0f);
        var assist = LatchOpeningAssist.find(vehicle, 1);
        assertNotNull(assist);
        assertEquals(1, assist.driveBeam(), "Should choose the stop with the longest opening stroke");

        // Fallback when only a sprung bounded beam exists
        var sprung = vehicleWithStop(20.0f, 500.0f, 20_000.0f, 0.4f);
        var fallback = LatchOpeningAssist.find(sprung, 1);
        assertNotNull(fallback);
        assertEquals(0, fallback.driveBeam());
    }

    @Test
    void outwardPanelNormalLiftsPanelWhenStopBeamIsNearlyHorizontal() {
        var vehicle = new SoftBodyVehicle(null);
        // Synthetic chassis node below and behind the panel.
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("bodyStop", 0, 0.5f, 0.2f, 50, 0, 0, 1, false, false, List.of()));
        // Synthetic flat horizontal panel in XZ plane (y = 0.5).
        vehicle.addNode(new PhysicsSpecs.NodeSpec("p0", -0.5f, 0.5f, 0.0f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("p1", 0.5f, 0.5f, 0.0f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("p2", 0.0f, 0.5f, -0.8f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.triangles.addTriangle(
                new PhysicsSpecs.TriangleSpec("p0", "p1", "p2", List.of(), 2, true), 2, 3, 4);
        // Nearly horizontal stop beam (zero Y component -> dead point for pure axial push).
        vehicle.boundedBeams.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "bodyStop", "p2", null, List.of(), 0, List.of(), 0, false,
                0, 0, 0, 10000, 20000, 1, 0, false, 0,
                0.2f, 0.4f, -1, -1, 0.01f, 20_000, 150, -1,
                -1, -1, -1, -1, -1, 0, 0, 0, 0, null), 1, 4, 1.0f);

        var assist = LatchOpeningAssist.find(vehicle, 4, 0);
        assertNotNull(assist);
        assertTrue(assist.apply(vehicle.nodes, vehicle.boundedBeams, 0.0005f));
        assertTrue(vehicle.nodes.forceY[4] > 0.0f, "Outward panel normal should lift the latch node upward");
        assertEquals(-vehicle.nodes.forceY[4], vehicle.nodes.forceY[0], 1e-4f,
                "Reaction force must cancel on the body anchor");

        // Rotating live positions by 90 deg around Z turns the outward normal from +Y to -X.
        var n = vehicle.nodes;
        for (int i = 0; i < n.count; i++) {
            float x = n.baseX[i], y = n.baseY[i];
            n.posX[i] = -y;
            n.posY[i] = x;
            n.forceX[i] = n.forceY[i] = n.forceZ[i] = 0.0f;
        }
        assertTrue(assist.apply(n, vehicle.boundedBeams, 0.0005f));
        assertTrue(n.forceX[4] < 0.0f, "Live panel normal should rotate with the vehicle");
        assertEquals(0.0f, n.forceY[4], 1e-4f);

        // Overspeeding along the stop beam must never yank the panel backward into its latch.
        for (int i = 0; i < n.count; i++) {
            n.posX[i] = n.baseX[i];
            n.posY[i] = n.baseY[i];
            n.posZ[i] = n.baseZ[i];
            n.forceX[i] = n.forceY[i] = n.forceZ[i] = 0.0f;
        }
        n.velZ[4] = -5.0f; // moving rapidly away from bodyStop (z=+0.2)
        assertTrue(assist.apply(n, vehicle.boundedBeams, 0.0005f));
        assertTrue(n.forceY[4] >= 0.0f, "Opening assist must not apply negative closing force");
    }

    @Test
    void ignoresTinyCatchClearanceStops() {
        var vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("flap", 0, 1, 0, 20, 0, 0, 2, false, false, List.of()));
        // Tiny 0.02 m catch clearance stop only and no panel triangles -> no assist target.
        addStop(vehicle, 0, 1, 0.0f, 1_000_000.0f, 0.02f, 1.0f);
        assertNull(LatchOpeningAssist.find(vehicle, 1));
    }

    @Test
    void noBoundedStopOpensFromZeroGapAndPrefersPanelDeckNormal() {
        var vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        // Latch node coincident with body node (zero initial gap).
        vehicle.addNode(new PhysicsSpecs.NodeSpec("flap", 0, 0, 0, 5, 0, 0, 2, false, false, List.of()));
        // Horizontal top deck (two triangles totaling larger area than the single rear lip triangle).
        vehicle.addNode(new PhysicsSpecs.NodeSpec("d0", -0.6f, 0.5f, 0.0f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("d1", 0.6f, 0.5f, 0.0f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("d2", -0.6f, 0.5f, -0.8f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("d3", 0.6f, 0.5f, -0.8f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("lip", 0.0f, -0.05f, -0.8f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.triangles.addTriangle(new PhysicsSpecs.TriangleSpec("d0", "d1", "d2", List.of(), 2, true), 2, 3, 4);
        vehicle.triangles.addTriangle(new PhysicsSpecs.TriangleSpec("d1", "d3", "d2", List.of(), 2, true), 3, 5, 4);
        // Single slightly larger vertical lip triangle pointing -Z.
        vehicle.triangles.addTriangle(new PhysicsSpecs.TriangleSpec("d2", "d3", "lip", List.of(), 2, true), 4, 5, 6);

        var assist = LatchOpeningAssist.find(vehicle, 1, 0);
        assertNotNull(assist);
        assertEquals(-1, assist.driveBeam());
        assertTrue(assist.apply(vehicle.nodes, vehicle.boundedBeams, 0.0005f));
        assertTrue(vehicle.nodes.forceY[1] > 0.0f, "Should lift upward along deck normal from zero gap");
        assertTrue(vehicle.nodes.forceY[1] > Math.abs(vehicle.nodes.forceZ[1]),
                "Area-weighted deck normal should dominate over a single vertical lip triangle");
    }

    @Test
    void stallAfterMeaningfulOpeningTransitionsIntoGapHold() {
        var vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("flap", 0, 0, 0, 20, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("p0", -0.5f, 0.5f, 0.0f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("p1", 0.5f, 0.5f, 0.0f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("p2", 0.0f, 0.5f, -0.8f, 5, 0, 0, 2, false, false, List.of()));
        vehicle.triangles.addTriangle(new PhysicsSpecs.TriangleSpec("p0", "p1", "p2", List.of(), 2, true), 2, 3, 4);
        // Very long bounded stop that is never reached at the physical open pose.
        addStop(vehicle, 0, 1, 0.0f, 20_000.0f, 2.0f, 1.0f);

        var assist = LatchOpeningAssist.find(vehicle, 1, 0);
        assertNotNull(assist);
        var n = vehicle.nodes;
        n.posY[1] = 0.6f; // opened 0.6 m, well above MIN_STALL_HOLD_TRAVEL (0.15 m)
        float dt = 0.05f;
        for (int i = 0; i < 22; i++) {
            n.forceY[0] = n.forceY[1] = 0.0f;
            assertTrue(assist.apply(n, vehicle.boundedBeams, dt));
        }
        // Now drifted slightly toward closed with closing velocity: gap hold should push back open.
        n.posY[1] = 0.55f;
        n.velY[1] = -0.5f;
        n.forceY[0] = n.forceY[1] = 0.0f;
        assertTrue(assist.apply(n, vehicle.boundedBeams, 0.0005f));
        assertTrue(n.forceY[1] > 0.0f, "Gap hold should resist closing drift after stalling open");
    }

    private static SoftBodyVehicle vehicleWithStop(float flapMass, float spring, float limitSpring, float longBound) {
        var vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("flap", 1, 0, 0, flapMass, 0, 0, 2, false, false, List.of()));
        addStop(vehicle, 0, 1, spring, limitSpring, longBound, 1.0f);
        return vehicle;
    }

    private static void addStop(SoftBodyVehicle vehicle, int body, int flap,
                                float spring, float limitSpring, float longBound, float restLength) {
        vehicle.boundedBeams.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "body", "flap", null, List.of(), 0, List.of(), 0, false,
                spring, 0, 0, 10000, 20000, 1, 0, false, 0,
                0.2f, longBound, -1, -1, 0.01f, limitSpring, 150, -1,
                -1, -1, -1, -1, -1, 0, 0, 0, 0, null), body, flap, restLength);
    }
}
