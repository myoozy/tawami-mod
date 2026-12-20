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
    void authoredOpenAndCloseForcesActAlongTheCouplerAxisForTheirDuration() {
        NodeContainer nodes = twoNodes(1.0f);
        CouplerContainer couplers = new CouplerContainer();
        couplers.add(new PhysicsSpecs.CouplerSpec(
                "body", "flap", 50_000.0f, 0.04f, 0.005f, 0.2f, null), 0, 1, "hood");
        couplers.configureLatchGroupForces("hood", 50.0f, 0.5f, 100.0f, 1.0f);
        couplers.solveVelocityConstraints(nodes, 0.0005f);

        assertTrue(couplers.toggleLatchGroup("hood"));
        couplers.applyLatchGroupForces(nodes, 0.0005f);
        assertEquals(-50.0f, nodes.forceX[0], 1e-5f, "opening pushes body node away from flap");
        assertEquals(50.0f, nodes.forceX[1], 1e-5f, "opening pushes flap node away from body");
        assertEquals(0.0f, nodes.forceX[0] + nodes.forceX[1], 1e-5f, "equal and opposite opening force");
        assertEquals(0.0f, nodes.forceY[0] + nodes.forceY[1], 1e-5f);
        assertEquals(0.0f, nodes.forceZ[0] + nodes.forceZ[1], 1e-5f);

        // Force is finite-duration: once the authored duration elapses it stops.
        for (int i = 0; i < 1001; i++) {
            nodes.forceX[0] = nodes.forceX[1] = 0.0f;
            couplers.applyLatchGroupForces(nodes, 0.0005f);
        }
        assertEquals(0.0f, nodes.forceX[0], 0.0f);
        assertEquals(0.0f, nodes.forceX[1], 0.0f);

        // Closing force pulls the flap back toward the body while latching.
        nodes.posX[0] = 0.0f;
        nodes.posX[1] = 1.0f;
        couplers.state[0] = CouplerContainer.OPEN;
        assertFalse(couplers.toggleLatchGroup("hood"));
        couplers.applyLatchGroupForces(nodes, 0.0005f);
        assertEquals(100.0f, nodes.forceX[0], 1e-5f);
        assertEquals(-100.0f, nodes.forceX[1], 1e-5f);
        assertEquals(0.0f, nodes.forceX[0] + nodes.forceX[1], 1e-5f);

        // The close timer also expires cleanly.
        for (int i = 0; i < 2001; i++) {
            nodes.forceX[0] = nodes.forceX[1] = 0.0f;
            couplers.applyLatchGroupForces(nodes, 0.0005f);
        }
        assertEquals(0.0f, nodes.forceX[0], 0.0f);
        assertEquals(0.0f, nodes.forceX[1], 0.0f);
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
