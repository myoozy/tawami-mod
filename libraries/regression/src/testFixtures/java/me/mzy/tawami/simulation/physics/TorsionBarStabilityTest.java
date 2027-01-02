// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TorsionBarStabilityTest {

    @Test
    void stackedStiffDampedTorsionBarsStayStableWithoutSelfYielding() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n1", 1.0f, 0.0f, 0.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n2", 0.0f, 0.0f, 0.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n3", 0.0f, 0.0f, 1.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n4", 1.0f, 0.0f, 1.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));

        // Stack 4 very stiff, heavily damped torsionbars on the same nodes (analogous to
        // overlapping frame rail torsion constraints) with finite deform/strength limits.
        float veryStiff = 5.0e8f;
        float heavyDamp = 5.0e5f;
        float deformLimit = 2.0e5f;
        float strengthLimit = 1.0e6f;
        for (int i = 0; i < 4; i++) {
            vehicle.addTorsionBar(new PhysicsSpecs.TorsionBarSpec(
                    "n1", "n2", "n3", "n4",
                    veryStiff, heavyDamp, veryStiff, heavyDamp,
                    deformLimit, strengthLimit, 0.0f, 0.0f));
        }

        // Introduce a small initial angular perturbation and step 2000 substeps at 2000 Hz (zero gravity).
        vehicle.nodes.posY[3] += 0.002f;
        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(vehicle);
        float dt = 0.0005f;
        for (int step = 0; step < 2000; step++) {
            solver.solve(dt, 0.0f, ElectricSnapshot.EMPTY, 0.0f);
        }

        for (int i = 0; i < vehicle.torsionbars.count; i++) {
            assertFalse(vehicle.torsionbars.broken[i], "Stacked torsionbar " + i + " should not snap from instability");
            assertTrue(Math.abs(vehicle.torsionbars.restAngle[i] - vehicle.torsionbars.baseRestAngle[i]) < 1e-4f,
                    "Stacked torsionbar " + i + " should not self-yield into permanent twist");
        }
        for (int i = 0; i < vehicle.nodes.count; i++) {
            assertTrue(Float.isFinite(vehicle.nodes.posX[i]) && Float.isFinite(vehicle.nodes.posY[i])
                    && Float.isFinite(vehicle.nodes.posZ[i]));
            assertTrue(Math.abs(vehicle.nodes.velY[i]) < 1.0f,
                    "Node " + i + " should damp out rather than oscillate: velY=" + vehicle.nodes.velY[i]);
        }
    }

    @Test
    void positivePrecompressionRotatesNode1RightHandedAroundAxisN2ToN3() {
        // Mirror a trailing-arm torsion spring in engine space (Y-up, -Z forward, +X left):
        // n2->n3 points along -X; n1 sits behind n2 (+Z) so a right-hand rotation of n1
        // around -X pushes n1 downward (-Y, extending the suspension to lift the chassis).
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("hubL",  0.5f, 0.2f,  1.15f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("pivL",  0.4f, 0.2f,  1.30f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("pivR", -0.4f, 0.2f,  1.30f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("refR", -0.4f, 0.4f,  1.30f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));

        vehicle.addTorsionBar(new PhysicsSpecs.TorsionBarSpec(
                "hubL", "pivL", "pivR", "refR",
                500.0f, 0.0f, 500.0f, 0.0f,
                1e6f, 1e6f, 0.5f, 0.0f));

        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(vehicle);
        solver.solve(0.0005f, 0.0f, ElectricSnapshot.EMPTY, 0.0f);

        // Positive precompressionAngle must drive hubL downward (-Y), not upward (+Y).
        assertTrue(vehicle.nodes.forceY[0] < -100.0f,
                "Expected positive precompressionAngle to push hubL downward (-Y), got forceY=" + vehicle.nodes.forceY[0]);
    }

    @Test
    void frictionDamperTorsionBarYieldsAtConstantTorqueWithoutWorkHardening() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n1", 1.0f, 0.0f, 0.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n2", 0.0f, 0.0f, 0.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n3", 0.0f, 0.0f, 1.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("n4", 1.0f, 0.0f, 1.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));

        float frictionTorque = 25.0f;
        vehicle.addTorsionBar(new PhysicsSpecs.TorsionBarSpec(
                "n1", "n2", "n3", "n4",
                5000.0f, 0.0f, 5000.0f, 0.0f,
                frictionTorque, Float.MAX_VALUE, 0.0f, 0.0f));

        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(vehicle);
        // Repeatedly displace n4 far past yield; deform must stay at 25 Nm and torque must stay capped.
        for (int step = 0; step < 20; step++) {
            double theta = 0.05 * (step + 1);
            vehicle.nodes.posX[3] = (float) Math.cos(theta);
            vehicle.nodes.posY[3] = (float) Math.sin(theta);
            solver.solve(0.0005f, 1.0f, ElectricSnapshot.EMPTY, 0.0f);
            assertTrue(Math.abs(vehicle.torsionbars.deform[0] - frictionTorque) < 1e-4f,
                    "Torsionbar yield threshold must not work-harden: " + vehicle.torsionbars.deform[0]);
            double forceMag = Math.hypot(vehicle.nodes.forceX[3], vehicle.nodes.forceY[3]);
            assertTrue(forceMag <= frictionTorque + 1e-2,
                    "Yielding friction damper force must remain capped near deform torque, got " + forceMag);
        }
    }
}
