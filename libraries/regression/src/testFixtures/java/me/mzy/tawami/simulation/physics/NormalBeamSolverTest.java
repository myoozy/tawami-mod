// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import jdk.incubator.vector.FloatVector;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import me.mzy.tawami.simulation.physics.VehicleInternalForceSolver.NormalBeamMode;
import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import static me.mzy.tawami.simulation.physics.VehicleInternalForceSolver.NormalBeamMode.*;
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

    // Derive the expectation from the JVM, independently of the solver's availability flag.
    private static NormalBeamMode expectedMode(NormalBeamMode requested, int width) {
        return width <= FloatVector.SPECIES_PREFERRED.length() ? requested : SCALAR;
    }

    private static void configure(SoftBodyVehicle v, VehicleInternalForceSolver.NormalBeamMode mode, int width) {
        v.configureNormalBeamExecution(mode, width);
        if (mode.isSimd()) assertEquals(expectedMode(mode, width).isSimd(), v.normalBeamSimdAvailable,
                "Unexpected SIMD availability for width " + width);
        if (mode != SCALAR) assertTrue(v.normalBeamPacketPlan.beamIds.length > 0, "Must execute a full packet");
    }

    private static void compare(float[] a, float[] b, int count) {
        for (int i = 0; i < count; i++) {
            assertEquals(a[i], b[i], 1e-5f * Math.max(1, Math.abs(a[i])), "element " + i);
        }
    }

    static void compareState(SoftBodyVehicle a, SoftBodyVehicle b) {
        int n = a.nodes.count, m = a.normalBeams.count;
        compare(a.nodes.forceX, b.nodes.forceX, n); compare(a.nodes.forceY, b.nodes.forceY, n);
        compare(a.nodes.forceZ, b.nodes.forceZ, n);
        compare(a.nodes.posX, b.nodes.posX, n); compare(a.nodes.posY, b.nodes.posY, n); compare(a.nodes.posZ, b.nodes.posZ, n);
        compare(a.nodes.prevPosX, b.nodes.prevPosX, n); compare(a.nodes.prevPosY, b.nodes.prevPosY, n);
        compare(a.nodes.prevPosZ, b.nodes.prevPosZ, n);
        compare(a.nodes.velX, b.nodes.velX, n); compare(a.nodes.velY, b.nodes.velY, n); compare(a.nodes.velZ, b.nodes.velZ, n);
        compare(a.normalBeams.restLength, b.normalBeams.restLength, m);
        compare(a.normalBeams.deform, b.normalBeams.deform, m);
        compare(a.normalBeams.dampFilterState, b.normalBeams.dampFilterState, m);
        assertArrayEquals(Arrays.copyOf(a.normalBeams.broken, m), Arrays.copyOf(b.normalBeams.broken, m));
        assertEquals(a.normalBeams.pendingBreakCount(), b.normalBeams.pendingBreakCount());
        for (int i = 0; i < a.normalBeams.pendingBreakCount(); i++) {
            assertEquals(a.normalBeams.pendingBreakIndex(i), b.normalBeams.pendingBreakIndex(i));
        }
    }

    @ParameterizedTest
    @EnumSource(value = NormalBeamMode.class, names = {"SIMD", "SIMD_FUSED"})
    void analyticStretchCompressionDampingAndExistingForceSurviveScatter(NormalBeamMode simdMode) {
        for (int width : new int[]{4, 8}) {
            SoftBodyVehicle v = fixture(width);
            v.nodes.posX[3] = v.nodes.posX[2] + .8f; // compression
            v.nodes.posX[5] = v.nodes.posX[4] + 1; // pure damping
            v.nodes.velX[5] = 2;
            v.nodes.forceX[0] = 7; v.nodes.forceX[1] = 11;
            configure(v, simdMode, width);
            assertEquals(expectedMode(simdMode, width), new VehicleInternalForceSolver(v).solveNormalBeams(0));
            assertEquals(47, v.nodes.forceX[0], 1e-4);
            assertEquals(-29, v.nodes.forceX[1], 1e-4);
            assertEquals(-40, v.nodes.forceX[2], 1e-4);
            assertEquals(40, v.nodes.forceX[3], 1e-4);
            assertEquals(6, v.nodes.forceX[4], 1e-4);
            assertEquals(-6, v.nodes.forceX[5], 1e-4);
        }
    }

    @ParameterizedTest
    @EnumSource(value = NormalBeamMode.class, names = {"SIMD", "SIMD_FUSED"})
    void samePacketOrderMatchesEveryNormalWriteAcrossDynamicInputsAndColdEvents(NormalBeamMode simdMode) {
        for (int width : new int[]{4, 8}) {
            SoftBodyVehicle a = fixture(140), b = fixture(140);
            // Shared/duplicate physical edges force reordering and scalar tails.
            for (SoftBodyVehicle v : List.of(a, b)) {
                for (int i = 0; i < 140; i += 3) {
                    v.normalBeams.node1[i] = 0;
                    v.normalBeams.node2[i] = 1;
                }
                v.normalBeams.dampCutoffHz[5] = 20;
            }
            // A scalar fallback visits shared nodes in original beam order, not packet order.
            NormalBeamMode expected = expectedMode(simdMode, width);
            NormalBeamMode reference = expected == SCALAR ? SCALAR : PACKET_SCALAR;
            configure(a, reference, width); configure(b, simdMode, width);
            Random random = new Random(529);
            for (int step = 0; step < 20; step++) {
                for (int i = 0; i < a.nodes.count; i++) {
                    float x = random.nextFloat() * 3, y = random.nextFloat(), z = random.nextFloat();
                    float vx = random.nextFloat() - .5f, vy = random.nextFloat() - .5f, vz = random.nextFloat() - .5f;
                    for (SoftBodyVehicle v : List.of(a, b)) {
                        v.nodes.posX[i] = x; v.nodes.posY[i] = y; v.nodes.posZ[i] = z;
                        v.nodes.velX[i] = vx; v.nodes.velY[i] = vy; v.nodes.velZ[i] = vz;
                        v.nodes.forceX[i] = 3; v.nodes.forceY[i] = -2; v.nodes.forceZ[i] = 1;
                    }
                }
                for (int i = 0; i < 140; i++) {
                    float spring = random.nextFloat() * 300, damp = random.nextFloat() * 10;
                    float actuation = .5f + random.nextFloat();
                    for (SoftBodyVehicle v : List.of(a, b)) {
                        v.normalBeams.spring[i] = spring; v.normalBeams.damp[i] = damp;
                        v.normalBeams.actuationRatio[i] = actuation;
                        v.normalBeams.deform[i] = 10; v.normalBeams.maxDeform[i] = 100;
                        v.normalBeams.strength[i] = i % 7 == 0 ? 40 : 100_000;
                    }
                }
                for (SoftBodyVehicle v : List.of(a, b)) v.normalBeams.prepareDampingFilters(.0005f);
                assertEquals(reference, new VehicleInternalForceSolver(a).solveNormalBeams(.25f));
                assertEquals(expected, new VehicleInternalForceSolver(b).solveNormalBeams(.25f));
                compareState(a, b);
                a.commitPendingBeamBreaks(); b.commitPendingBeamBreaks();
                compareState(a, b);
            }
        }
    }

    @ParameterizedTest
    @EnumSource(value = NormalBeamMode.class, names = {"SIMD", "SIMD_FUSED"})
    void brokenAndZeroLengthLanesDoNotWriteAndPlanInvalidationFallsBack(NormalBeamMode simdMode) {
        for (int width : new int[]{4, 8}) {
            SoftBodyVehicle v = fixture(width);
            v.normalBeams.broken[0] = true;
            v.nodes.posX[3] = v.nodes.posX[2];
            configure(v, simdMode, width);
            assertEquals(expectedMode(simdMode, width), new VehicleInternalForceSolver(v).solveNormalBeams(1));
            for (int i = 0; i < 4; i++) assertEquals(0, v.nodes.forceX[i]);
            assertEquals(1, v.normalBeams.restLength[1]);
            v.normalBeams.dampCutoffHz[2] = 10;
            assertEquals(SCALAR, new VehicleInternalForceSolver(v).solveNormalBeams(1));
            v.normalBeams.dampCutoffHz[2] = 0;
            v.normalBeams.node1[2] = 0;
            assertEquals(SCALAR, new VehicleInternalForceSolver(v).solveNormalBeams(1));
        }
    }

    @ParameterizedTest
    @EnumSource(value = NormalBeamMode.class, names = {"SIMD", "SIMD_FUSED"})
    void yieldAndFractureThresholdsKeepTheirStrictComparison(NormalBeamMode simdMode) {
        for (int width : new int[]{4, 8}) for (float threshold : new float[]{49.99f, 50, 50.01f}) {
            for (boolean fracture : new boolean[]{false, true}) {
                SoftBodyVehicle a = fixture(width), b = fixture(width);
                for (SoftBodyVehicle v : List.of(a, b)) {
                    v.nodes.posX[1] = 1.25f; // Exactly 50 N spring load.
                    if (fracture) v.normalBeams.strength[0] = threshold;
                    else {
                        v.normalBeams.baseDeform[0] = v.normalBeams.deform[0] = threshold;
                        v.normalBeams.maxDeform[0] = 100;
                    }
                }
                configure(a, PACKET_SCALAR, width); configure(b, simdMode, width);
                assertEquals(PACKET_SCALAR, new VehicleInternalForceSolver(a).solveNormalBeams(1));
                assertEquals(expectedMode(simdMode, width), new VehicleInternalForceSolver(b).solveNormalBeams(1));
                compareState(a, b);
                if (fracture) assertEquals(threshold < 50 ? 1 : 0, b.normalBeams.pendingBreakCount());
                else assertEquals(threshold < 50, b.normalBeams.restLength[0] > 1);
            }
        }
    }

    @ParameterizedTest
    @EnumSource(value = NormalBeamMode.class, names = {"SIMD", "SIMD_FUSED"})
    void plasticResidualBreakGroupAndResetUseRealFullSolver(NormalBeamMode simdMode) {
        for (int width : new int[]{4, 8}) {
            SoftBodyVehicle a = fixture(width + 1), b = fixture(width + 1);
            for (SoftBodyVehicle v : List.of(a, b)) {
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
            }
            configure(a, PACKET_SCALAR, width); configure(b, simdMode, width);
            a.solveInternalForces(.0005f, 1); b.solveInternalForces(.0005f, 1);
            compareState(a, b);
            for (InternalForceProfile.Metric metric : InternalForceProfile.METRICS) {
                if (!metric.nanos) assertEquals(a.internalForceProfile.values[metric.ordinal()],
                        b.internalForceProfile.values[metric.ordinal()], metric.name());
            }
            assertTrue(b.normalBeams.restLength[0] > 1);
            assertTrue(b.normalBeams.broken[1]); assertTrue(b.normalBeams.broken[2]);
            assertTrue(b.triangles.broken[0]); assertTrue(b.wheels.isDeflated[0]);
            float residual = b.normalBeams.restLength[0];
            a.nodes.posX[1] = a.nodes.posX[0] + residual;
            b.nodes.posX[1] = b.nodes.posX[0] + residual;
            a.solveInternalForces(.0005f, 1); b.solveInternalForces(.0005f, 1);
            assertEquals(residual, b.normalBeams.restLength[0]);
            compareState(a, b);
            a.reset(); b.reset();
            assertEquals(1, b.normalBeams.restLength[0]); assertFalse(b.normalBeams.broken[1]);
            assertFalse(b.triangles.broken[0]); assertFalse(b.wheels.isDeflated[0]);
            a.solveInternalForces(.0005f, 1); b.solveInternalForces(.0005f, 1);
            compareState(a, b);
            b.clear(); assertNull(b.normalBeamPacketPlan);
        }
    }

    @ParameterizedTest
    @EnumSource(value = NormalBeamMode.class, names = {"SIMD", "SIMD_FUSED"})
    void oscillationFrequencyEnergyDecayAndStaticDeflectionStayWithinContract(NormalBeamMode simdMode) {
        for (int width : new int[]{4, 8}) for (float damp : new float[]{0, 3}) {
            SoftBodyVehicle a = fixture(width), b = fixture(width);
            for (SoftBodyVehicle v : List.of(a, b)) {
                for (int i = 0; i < width; i++) v.normalBeams.damp[i] = damp;
                v.nodes.mass[1] = 1;
            }
            configure(a, SCALAR, width); configure(b, simdMode, width);
            double[] periods = new double[2], finalEnergy = new double[2];
            int run = 0;
            for (SoftBodyVehicle v : List.of(a, b)) {
                float prev = v.nodes.posX[1] - 1;
                double first = -1, last = 0; int crossings = 0;
                double peakEnergy = 0;
                for (int step = 0; step < 4000; step++) {
                    v.solveInternalForces(.0005f, 0, ElectricSnapshot.EMPTY, 0);
                    float x = v.nodes.posX[1] - 1;
                    if (prev > 0 && x <= 0) {
                        double time = (step + prev / (prev - x)) * .0005;
                        if (first < 0) first = time;
                        last = time; crossings++;
                    }
                    prev = x;
                    double e = 100 * x * x + .5 * v.nodes.velX[1] * v.nodes.velX[1];
                    peakEnergy = Math.max(peakEnergy, e);
                    finalEnergy[run] = e;
                }
                assertTrue(crossings >= 4);
                periods[run] = (last - first) / (crossings - 1);
                if (damp == 0) {
                    assertTrue(peakEnergy < 4.05 && finalEnergy[run] > 3.95, "Undamped energy must remain bounded");
                }
                run++;
            }
            assertEquals(periods[0], periods[1], periods[0] * .01);
            assertEquals(2 * Math.PI / Math.sqrt(200 - damp * damp / 4), periods[1], .001);
            assertEquals(finalEnergy[0], finalEnergy[1], finalEnergy[0] * .05);
            compareState(a, b);
        }
        for (int width : new int[]{4, 8}) {
            SoftBodyVehicle v = fixture(width);
            v.nodes.mass[1] = 1; v.normalBeams.damp[0] = 20;
            configure(v, simdMode, width);
            // A constant axial load of 10 N gives extension F/k = .05 m.
            VehicleInternalForceSolver solver = new VehicleInternalForceSolver(v);
            for (int step = 0; step < 6000; step++) {
                Arrays.fill(v.nodes.forceX, 0);
                v.nodes.forceX[1] = 10;
                assertEquals(expectedMode(simdMode, width), solver.solveNormalBeams(0));
                v.nodes.velX[1] += v.nodes.forceX[1] * .0005f;
                v.nodes.posX[1] += v.nodes.velX[1] * .0005f;
            }
            assertEquals(.05, v.nodes.posX[1] - 1, .001);
        }
    }
}
