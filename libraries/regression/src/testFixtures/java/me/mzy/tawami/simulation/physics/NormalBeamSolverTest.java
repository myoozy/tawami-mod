// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class NormalBeamSolverTest {
    static SoftBodyVehicle fixture(int beamCount) {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        for (int i = 0; i < beamCount * 2; i++) {
            v.addNode(new PhysicsSpecs.NodeSpec("n" + i, (i / 2) * 3.0f + (i % 2) * 1.2f,
                    0, 0, 0, 1, 1, 0, false, false, List.of()));
        }
        for (int i = 0; i < beamCount; i++) {
            v.normalBeams.addBeam(TestBeamBuilder.normal().spring(200).damp(3).build(),
                    i * 2, i * 2 + 1, 1);
        }
        return v;
    }

    @Test
    void analyticStretchCompressionDampingAndExistingForceAccumulate() {
        SoftBodyVehicle v = fixture(4);
        v.nodes.posX[3] = v.nodes.posX[2] + .8f; // compression
        v.nodes.posX[5] = v.nodes.posX[4] + 1; // pure damping
        v.nodes.velX[5] = 2;
        v.nodes.forceX[0] = 7; v.nodes.forceX[1] = 11;
        new VehicleInternalForceSolver(v).solveNormalBeams(0);
        assertEquals(47, v.nodes.forceX[0], 1e-4);
        assertEquals(-29, v.nodes.forceX[1], 1e-4);
        assertEquals(-40, v.nodes.forceX[2], 1e-4);
        assertEquals(40, v.nodes.forceX[3], 1e-4);
        assertEquals(6, v.nodes.forceX[4], 1e-4);
        assertEquals(-6, v.nodes.forceX[5], 1e-4);
    }

    @Test
    void brokenAndZeroLengthBeamsDoNotWriteForce() {
        SoftBodyVehicle v = fixture(4);
        v.normalBeams.broken[0] = true;
        v.nodes.posX[3] = v.nodes.posX[2];
        new VehicleInternalForceSolver(v).solveNormalBeams(1);
        for (int i = 0; i < 4; i++) assertEquals(0, v.nodes.forceX[i]);
        assertEquals(1, v.normalBeams.restLength[1]);
    }

    @Test
    void yieldAndFractureThresholdsKeepStrictComparison() {
        for (float threshold : new float[]{49.99f, 50, 50.01f}) {
            for (boolean fracture : new boolean[]{false, true}) {
                SoftBodyVehicle v = fixture(2);
                v.nodes.posX[1] = 1.25f; // Exactly 50 N spring load.
                if (fracture) v.normalBeams.strength[0] = threshold;
                else {
                    v.normalBeams.baseDeform[0] = v.normalBeams.deform[0] = threshold;
                    v.normalBeams.maxDeform[0] = 100;
                }
                new VehicleInternalForceSolver(v).solveNormalBeams(1);
                if (fracture) assertEquals(threshold < 50 ? 1 : 0, v.normalBeams.pendingBreakCount());
                else assertEquals(threshold < 50, v.normalBeams.restLength[0] > 1);
            }
        }
    }

    @Test
    void plasticResidualBreakGroupAndResetWorkEndToEnd() {
        SoftBodyVehicle v = fixture(4);
        v.normalBeams.deform[0] = 1; v.normalBeams.baseDeform[0] = 1;
        v.normalBeams.maxDeform[0] = 100;
        v.normalBeams.strength[1] = 1;
        v.normalBeams.assignedBreakGroups[1] = List.of("test");
        v.normalBeams.assignedBreakGroups[2] = List.of("test");
        v.breakGroupMap.put("test", List.of(new BeamPointer(v.normalBeams, 1), new BeamPointer(v.normalBeams, 2)));
        v.triangles.count = 1;
        v.triangles.node1[0] = 2; v.triangles.node2[0] = 3; v.triangles.node3[0] = 4;
        v.triangles.buildBreakIndices();
        v.wheels.count = 1; v.normalBeams.wheelId[1] = 0;
        v.physicsEventTraceEnabled = true;

        v.solveInternalForces(.0005f, 1);
        assertTrue(v.normalBeams.restLength[0] > 1);
        assertTrue(v.normalBeams.broken[1]);
        assertTrue(v.normalBeams.broken[2]);
        assertTrue(v.triangles.broken[0]);
        assertTrue(v.wheels.isDeflated[0]);

        float residual = v.normalBeams.restLength[0];
        v.nodes.posX[1] = v.nodes.posX[0] + residual;
        v.solveInternalForces(.0005f, 1);
        assertEquals(residual, v.normalBeams.restLength[0]);

        v.reset();
        assertEquals(1, v.normalBeams.restLength[0]);
        assertFalse(v.normalBeams.broken[1]);
        assertFalse(v.triangles.broken[0]);
        assertFalse(v.wheels.isDeflated[0]);
    }

    @Test
    void oscillationFrequencyEnergyDecayAndStaticDeflectionStayWithinContract() {
        for (float damp : new float[]{0, 3}) {
            SoftBodyVehicle v = fixture(2);
            for (int i = 0; i < 2; i++) v.normalBeams.damp[i] = damp;
            v.nodes.mass[1] = 1;
            float prev = v.nodes.posX[1] - 1;
            double first = -1, last = 0;
            int crossings = 0;
            double peakEnergy = 0, finalEnergy = 0;
            for (int step = 0; step < 4000; step++) {
                v.solveInternalForces(.0005f, 0, ElectricSnapshot.EMPTY, 0);
                float x = v.nodes.posX[1] - 1;
                if (prev > 0 && x <= 0) {
                    double time = (step + prev / (prev - x)) * .0005;
                    if (first < 0) first = time;
                    last = time;
                    crossings++;
                }
                prev = x;
                double e = 100 * x * x + .5 * v.nodes.velX[1] * v.nodes.velX[1];
                peakEnergy = Math.max(peakEnergy, e);
                finalEnergy = e;
            }
            assertTrue(crossings >= 4);
            double period = (last - first) / (crossings - 1);
            assertEquals(2 * Math.PI / Math.sqrt(200 - damp * damp / 4), period, .001);
            if (damp == 0) {
                assertTrue(peakEnergy < 4.05 && finalEnergy > 3.95, "Undamped energy must remain bounded");
            }
        }

        SoftBodyVehicle v = fixture(2);
        v.nodes.mass[1] = 1;
        v.normalBeams.damp[0] = 20;
        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(v);
        for (int step = 0; step < 6000; step++) {
            Arrays.fill(v.nodes.forceX, 0);
            v.nodes.forceX[1] = 10;
            solver.solveNormalBeams(0);
            v.nodes.velX[1] += v.nodes.forceX[1] * .0005f;
            v.nodes.posX[1] += v.nodes.velX[1] * .0005f;
        }
        assertEquals(.05, v.nodes.posX[1] - 1, .001);
    }
}
