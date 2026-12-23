package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CouplerContainerTest {

    @Test
    void attachedConstraintCancelsRelativeVelocityAndPreservesMomentum() {
        NodeContainer nodes = twoNodes(0.001f);
        nodes.velX[0] = 1.0f;
        nodes.velX[1] = -1.0f;
        CouplerContainer couplers = coupler(nodes, 10_000.0f, 0.005f, 0.2f);

        float momentumBefore = nodes.mass[0] * nodes.velX[0] + nodes.mass[1] * nodes.velX[1];
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        float momentumAfter = nodes.mass[0] * nodes.velX[0] + nodes.mass[1] * nodes.velX[1];

        assertEquals(CouplerContainer.ATTACHED, couplers.state[0]);
        assertEquals(nodes.velX[0], nodes.velX[1], 1e-6f);
        assertEquals(momentumBefore, momentumAfter, 1e-6f);
    }

    @Test
    void excessiveRequiredForceBreaksBeforeApplyingImpulse() {
        NodeContainer nodes = twoNodes(0.001f);
        nodes.velX[0] = 1.0f;
        nodes.velX[1] = -1.0f;
        CouplerContainer couplers = coupler(nodes, 1_000.0f, 0.005f, 0.2f);

        couplers.solveVelocityConstraints(nodes, 0.0005f);

        assertEquals(CouplerContainer.BROKEN, couplers.state[0]);
        assertEquals(1.0f, nodes.velX[0], 0.0f);
        assertEquals(-1.0f, nodes.velX[1], 0.0f);
    }

    @Test
    void latchingUsesConfiguredClosingSpeed() {
        NodeContainer nodes = twoNodes(0.1f);
        CouplerContainer couplers = coupler(nodes, 1_000.0f, 0.005f, 0.2f);

        couplers.solveVelocityConstraints(nodes, 0.0005f);

        assertEquals(CouplerContainer.LATCHING, couplers.state[0]);
        assertEquals(-0.2f, nodes.velX[1] - nodes.velX[0], 1e-6f);
    }

    @Test
    void releasedLatchMustLeaveCaptureRangeBeforeAutomaticallyRecoupling() {
        NodeContainer nodes = twoNodes(0.001f);
        CouplerContainer couplers = new CouplerContainer();
        couplers.add(new PhysicsSpecs.CouplerSpec(
                "a", "b", 10_000.0f, 0.04f, 0.005f, 0.2f, "damage"), 0, 1, "door");
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        assertTrue(couplers.toggleLatchGroup("door"));

        couplers.solveVelocityConstraints(nodes, 0.0005f);
        couplers.prepareSelfCollisionMask();
        assertEquals(CouplerContainer.RELEASED, couplers.state[0]);
        assertFalse(couplers.suppressesSelfCollision(0));
        assertEquals(0.0f, nodes.velX[0], 0.0f);

        nodes.posX[1] = 0.1f;
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        assertEquals(CouplerContainer.OPEN, couplers.state[0]);
        nodes.posX[1] = 0.004f;
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        couplers.prepareSelfCollisionMask();
        assertEquals(CouplerContainer.ATTACHED, couplers.state[0]);
        assertTrue(couplers.suppressesSelfCollision(0));
    }

    @Test
    void queuedUseReleasesAtStepBoundaryAndCanCloseFromOutsideCaptureRange() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("bodyLatch", 0.0f));
        vehicle.addNode(node("doorLatch", 0.001f));
        vehicle.addNode(node("bodyPush", -0.5f));
        vehicle.addNode(node("fixedA", -1.0f));
        vehicle.addNode(node("fixedB", -1.0f));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "bodyLatch", "doorLatch", 10_000.0f, 0.04f, 0.005f, 0.2f, "damage"), "door"));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "fixedA", "fixedB", 10_000.0f, 0.04f, 0.005f, 0.2f, null)));
        SoftBodyVehicle.LatchHandle handle = new SoftBodyVehicle.LatchHandle(1, 0.1, "door", 2, 1.0f);
        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        vehicle.couplers.solveVelocityConstraints(vehicle.nodes, 0.0005f);

        vehicle.queueLatchToggle(handle);
        assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[0]);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[0]);
        assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[1]);
        assertEquals(0.5f, vehicle.nodes.velX[1], 1e-6f);
        assertEquals(-0.5f, vehicle.nodes.velX[2], 1e-6f);

        vehicle.nodes.posX[1] = 0.5f;
        vehicle.nodes.velX[1] = 0.0f;
        vehicle.nodes.velX[2] = 0.0f;
        vehicle.couplers.solveVelocityConstraints(vehicle.nodes, 0.0005f);
        assertEquals(CouplerContainer.OPEN, vehicle.couplers.state[0]);
        vehicle.queueLatchToggle(handle);
        world.prepareStep(0.0005);
        vehicle.couplers.solveVelocityConstraints(vehicle.nodes, 0.0005f);
        assertEquals(CouplerContainer.LATCHING, vehicle.couplers.state[0]);
        assertEquals(0.5f, vehicle.nodes.posX[1], 0.0f);
        assertEquals(-0.2f, vehicle.nodes.velX[1] - vehicle.nodes.velX[0], 1e-6f);
        for (int step = 0; step < 5_200; step++) {
            vehicle.solveInternalForces(0.0005f, 1.0f);
        }
        assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[0]);

        vehicle.triggerBreakGroup("damage");
        vehicle.queueLatchToggle(handle);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.BROKEN, vehicle.couplers.state[0]);
        vehicle.queueLatchToggle(handle);
        vehicle.reset();
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.LATCHING, vehicle.couplers.state[0]);
    }

    @Test
    void manualCloseAcceleratesAtRangeAndUsesAuthoredSpeedNearCapture() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("body", 0.0f));
        vehicle.addNode(node("door", 1.0f));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "body", "door", 10_000.0f, 0.04f, 0.005f, 0.2f, null), "door"));
        var couplers = vehicle.couplers;
        var nodes = vehicle.nodes;
        couplers.state[0] = CouplerContainer.OPEN;
        assertFalse(couplers.toggleLatchGroup("door", true));
        float dt = 0.0005f;
        couplers.solveVelocityConstraints(nodes, dt);
        assertEquals(CouplerContainer.LATCHING, couplers.state[0]);
        assertEquals(-0.6f, nodes.velX[1] - nodes.velX[0], 1e-6f);
        assertEquals(0.0f, nodes.velX[0] + nodes.velX[1], 1e-6f);

        nodes.posX[1] = 0.03f;
        couplers.solveVelocityConstraints(nodes, dt);
        assertEquals(-0.2f, nodes.velX[1] - nodes.velX[0], 1e-6f);
    }

    @Test
    void remainsFiniteWhileLatchingAndHoldingAtPhysicsRate() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("a", 0.0f));
        vehicle.addNode(node("b", 0.1f));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "a", "b", 1_000.0f, 0.2f, 0.005f, 0.2f, null)));

        for (int step = 0; step < 4_000; step++) {
            vehicle.solveInternalForces(0.0005f, 1.0f);
        }

        float separation = Math.abs(vehicle.nodes.posX[1] - vehicle.nodes.posX[0]);
        assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[0]);
        assertTrue(separation <= 0.0051f, "separation=" + separation);
        for (int i = 0; i < vehicle.nodes.count; i++) {
            assertTrue(Float.isFinite(vehicle.nodes.posX[i]));
            assertTrue(Float.isFinite(vehicle.nodes.posY[i]));
            assertTrue(Float.isFinite(vehicle.nodes.posZ[i]));
            assertTrue(Float.isFinite(vehicle.nodes.velX[i]));
            assertTrue(Float.isFinite(vehicle.nodes.velY[i]));
            assertTrue(Float.isFinite(vehicle.nodes.velZ[i]));
        }
    }

    @Test
    void latchEndpointsSelectsLighterPartEvenWhenPreferredPartIsChassis() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("bodyA", 0, 0, 0, 50, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("bodyB", 1, 0, 0, 50, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("panel", 0, 0.01f, 0, 15, 0, 0, 2, false, false, List.of()));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "bodyA", "panel", 10_000.0f, 0.1f, 0.01f, 0.2f, null), "frunkLatch"));

        var endpoints = vehicle.couplers.latchEndpoints("frunkLatch", 1, vehicle.nodes);
        assertEquals(2, endpoints.flap());
        assertEquals(0, endpoints.body());
    }

    @Test
    void twoStageLatchStartsAssistOnlyAfterLastEngagedLatchReleases() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("panel", 0, 1, 0, 20, 0, 0, 2, false, false, List.of()));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "body", "panel", 10_000.0f, 0.1f, 0.01f, 0.2f, null), "primaryCustom"));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "body", "panel", 10_000.0f, 0.1f, 0.01f, 0.2f, null), "secondaryCatch"));
        vehicle.boundedBeams.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "body", "panel", null, List.of(), 0, List.of(), 0, false,
                0, 0, 0, 10000, 20000, 1, 0, false, 0,
                0.2f, 0.5f, -1, -1, 0.01f, 20000, 150, -1,
                -1, -1, -1, -1, -1, 0, 0, 0, 0, null), 0, 1, 1.0f);

        var primaryHandle = new SoftBodyVehicle.LatchHandle(1, 0.1, "primaryCustom", 0, 0);
        var secondaryHandle = new SoftBodyVehicle.LatchHandle(1, 0.1, "secondaryCatch", 0, 0);
        var primaryTrigger = new LatchTrigger("primary", primaryHandle, null, 0, 0, 1,
                true, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO,
                PhysicsSpecs.Vec3.ZERO, 1.0);
        var secondaryTrigger = new LatchTrigger("secondary", secondaryHandle, "primaryCustom", 0, 0, 1,
                true, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO,
                PhysicsSpecs.Vec3.ZERO, 1.0);

        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);

        // Releasing stage 1 while stage 2 is still engaged must not start opening assist.
        vehicle.queueLatchToggle(primaryTrigger);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[0]);
        assertEquals(CouplerContainer.LATCHING, vehicle.couplers.state[1]);
        vehicle.nodes.forceY[1] = 0.0f;
        vehicle.applyLatchOpeningForces(0.0005f);
        assertEquals(0.0f, vehicle.nodes.forceY[1], 0.0f);

        // Releasing stage 2 clears the last engaged latch and starts opening assist.
        vehicle.queueLatchToggle(secondaryTrigger);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[1]);
        vehicle.applyLatchOpeningForces(0.0005f);
        assertTrue(vehicle.nodes.forceY[1] > 0.0f, "Assist should push the panel once all latches release");
        world.removeVehicle(vehicle);
    }

    @Test
    void assistStartsEvenWhenCatchCouplerHasNoExternalPushFromNode() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("catchOnPanelPart", 0, 1, 0, 1, 0, 0, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("panelLatch", 0, 1, 0, 20, 0, 0, 2, false, false, List.of()));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "catchOnPanelPart", "panelLatch", 10_000.0f, 0.1f, 0.01f, 0.2f, null), "catchOnly"));
        vehicle.boundedBeams.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "body", "panelLatch", null, List.of(), 0, List.of(), 0, false,
                0, 0, 0, 10000, 20000, 1, 0, false, 0,
                0.2f, 0.5f, -1, -1, 0.01f, 20000, 150, -1,
                -1, -1, -1, -1, -1, 0, 0, 0, 0, null), 0, 2, 1.0f);

        // pushFrom == -1 simulates a same-partId secondary catch coupler.
        var handle = new SoftBodyVehicle.LatchHandle(2, 0.1, "catchOnly", -1, 0);
        var trigger = new LatchTrigger("catch", handle, null, 0, 0, 2,
                true, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO,
                PhysicsSpecs.Vec3.ZERO, 1.0);

        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        vehicle.queueLatchToggle(trigger);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[0]);
        vehicle.applyLatchOpeningForces(0.0005f);
        assertTrue(vehicle.nodes.forceY[2] > 0.0f, "Assist should still engage without a pushFrom node");
        world.removeVehicle(vehicle);
    }

    @Test
    void manualCloseSeatsFlushBelowLockRadius() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("body", 0.0f));
        vehicle.addNode(node("door", 0.05f));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "body", "door", 10_000.0f, 0.1f, 0.005f, 0.2f, null), "door"));
        vehicle.couplers.state[0] = CouplerContainer.OPEN;
        assertFalse(vehicle.couplers.toggleLatchGroup("door", true));

        for (int step = 0; step < 1_000; step++) {
            vehicle.solveInternalForces(0.0005f, 1.0f);
        }

        float separation = Math.abs(vehicle.nodes.posX[1] - vehicle.nodes.posX[0]);
        assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[0]);
        assertTrue(separation <= 0.0011f, "Expected flush seating <= 1.1 mm, got " + separation);
    }

    @Test
    void releasedLatchUsesHysteresisBeforeReenteringOpen() {
        NodeContainer nodes = twoNodes(0.001f);
        CouplerContainer couplers = new CouplerContainer();
        couplers.add(new PhysicsSpecs.CouplerSpec(
                "a", "b", 10_000.0f, 0.1f, 0.005f, 0.2f, null), 0, 1, "door");
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        assertTrue(couplers.toggleLatchGroup("door", true));

        // Barely crossing captureRadius should not immediately flip to OPEN and re-latch on wobble.
        nodes.posX[1] = 0.105f;
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        assertEquals(CouplerContainer.RELEASED, couplers.state[0]);

        // Clearing the hysteresis band transitions cleanly to OPEN.
        nodes.posX[1] = 0.12f;
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        assertEquals(CouplerContainer.OPEN, couplers.state[0]);

        // Falling back inside captureRadius from OPEN re-engages LATCHING and seats flush.
        nodes.posX[1] = 0.09f;
        couplers.solveVelocityConstraints(nodes, 0.0005f);
        assertEquals(CouplerContainer.LATCHING, couplers.state[0]);
        for (int step = 0; step < 1_500; step++) {
            couplers.solveVelocityConstraints(nodes, 0.0005f);
            nodes.posX[0] += nodes.velX[0] * 0.0005f;
            nodes.posX[1] += nodes.velX[1] * 0.0005f;
        }
        assertEquals(CouplerContainer.ATTACHED, couplers.state[0]);
        assertTrue(Math.abs(nodes.posX[1] - nodes.posX[0]) <= 0.0011f,
                "Expected recaptured latch to seat flush, got " + Math.abs(nodes.posX[1] - nodes.posX[0]));
    }

    @Test
    void closingPrimaryLatchCancelsActivePanelOpeningAssist() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 0, 0, 0, 100, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("panel", 0, 1, 0, 20, 0, 0, 2, false, false, List.of()));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "body", "panel", 10_000.0f, 0.1f, 0.01f, 0.2f, null), "primary"));
        assertTrue(vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                "body", "panel", 10_000.0f, 0.1f, 0.01f, 0.2f, null), "secondary"));
        vehicle.boundedBeams.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "body", "panel", null, List.of(), 0, List.of(), 0, false,
                0, 0, 0, 10000, 20000, 1, 0, false, 0,
                0.2f, 0.5f, -1, -1, 0.01f, 20000, 150, -1,
                -1, -1, -1, -1, -1, 0, 0, 0, 0, null), 0, 1, 1.0f);

        var primary = new LatchTrigger("p", new SoftBodyVehicle.LatchHandle(1, 0.1, "primary", 0, 0),
                null, 0, 0, 1, true, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO,
                PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO, 1.0);
        var secondary = new LatchTrigger("s", new SoftBodyVehicle.LatchHandle(1, 0.1, "secondary", 0, 0),
                "primary", 0, 0, 1, true, PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO,
                PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO, 1.0);

        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        vehicle.queueLatchToggle(primary);
        world.prepareStep(0.0005);
        vehicle.queueLatchToggle(secondary);
        world.prepareStep(0.0005);
        vehicle.nodes.forceY[1] = 0.0f;
        vehicle.applyLatchOpeningForces(0.0005f);
        assertTrue(vehicle.nodes.forceY[1] > 0.0f, "Assist should be active after both latches release");

        // Closing the primary latch while secondary assist is running must cancel that assist.
        vehicle.couplers.state[0] = CouplerContainer.OPEN;
        vehicle.queueLatchToggle(primary);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.LATCHING, vehicle.couplers.state[0]);
        vehicle.nodes.forceY[1] = 0.0f;
        vehicle.applyLatchOpeningForces(0.0005f);
        assertEquals(0.0f, vehicle.nodes.forceY[1], 0.0f,
                "Closing primary latch should cancel opening assist on the same panel");
        world.removeVehicle(vehicle);
    }

    private static CouplerContainer coupler(NodeContainer nodes, float strength,
                                             float lockRadius, float latchSpeed) {
        CouplerContainer result = new CouplerContainer();
        result.add(new PhysicsSpecs.CouplerSpec(
                "a", "b", strength, 0.2f, lockRadius, latchSpeed, null), 0, 1);
        return result;
    }

    private static NodeContainer twoNodes(float separation) {
        NodeContainer result = new NodeContainer();
        result.addNode(node("a", 0.0f));
        result.addNode(node("b", separation));
        return result;
    }

    private static PhysicsSpecs.NodeSpec node(String name, float x) {
        return new PhysicsSpecs.NodeSpec(
                name, x, 0.0f, 0.0f,
                1.0f, 0.5f, 0.5f,
                0, false, false, List.of());
    }
}
