// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic split driveline with two separately commanded axle locks. */
class MultiAxlePowertrainTest {
    static SoftBodyVehicle rig(Map<String, Object> split, Map<String, Object> axle0,
                                       Map<String, Object> axle1, double ratio0, double ratio1, boolean dct) {
        var rows = new ArrayList<>(SplitPowertrainRuntimeTest.devices(split, false, ratio0, ratio1));
        rows.set(5, replaceParameters(rows.get(5), withRatio(axle0, ratio0)));
        rows.set(8, replaceParameters(rows.get(8), withRatio(axle1, ratio1)));
        if (dct) {
            rows.remove(1);
            rows.set(1, new Device("dctGearbox", "box", "engine", 1,
                    Map.of("gearRatios", List.of(-2, 0, 2, 1), "clutchTorque", 200,
                            "clutchStiffness", 10000, "additionalEngineInertia", .1)));
        }
        var v = SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(rows);
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount(), v.powertrain.configurationDiagnostics().toString());
        return v;
    }

    private static Device replaceParameters(Device d, Map<String, Object> parameters) {
        return new Device(d.type(), d.name(), d.inputName(), d.inputIndex(), parameters);
    }

    private static Map<String, Object> withRatio(Map<String, Object> parameters, double ratio) {
        var result = new java.util.LinkedHashMap<>(parameters);
        result.put("gearRatio", ratio);
        return result;
    }

    private static Map<String, Object> lock(String mode, double capacity) {
        return mode.equals("activeLock")
                ? Map.of("gearRatio", 1, "diffType", mode, "activeLockTorque", capacity)
                : Map.of("gearRatio", 1, "diffType", mode, "lockTorque", capacity);
    }

    private static void speeds(SoftBodyVehicle v, double... speed) {
        for (int i = 0; i < speed.length; i++) SplitPowertrainRuntimeTest.speed(v, i, speed[i]);
    }

    private static double energy(SoftBodyVehicle v) {
        double result = 0;
        for (int i = 0; i < 4; i++) {
            double omega = v.wheels.getAngularVelocity(i);
            result += .5 * v.wheels.getDriveRotationalInertia(i) * omega * omega;
        }
        return result;
    }

    /** Bounds the float multiply/subtract rounding in the synthetic node-force moment sum. */
    private static double nodeMomentRoundingBound(SoftBodyVehicle v) {
        double bound = 0;
        for (int i = 0; i < v.nodes.count; i++) {
            float first = v.nodes.posY[i] * v.nodes.forceZ[i];
            float second = v.nodes.posZ[i] * v.nodes.forceY[i];
            float moment = first - second;
            bound += .5 * (Math.ulp(first) + Math.ulp(second) + Math.ulp(moment));
        }
        return bound + 1e-6;
    }

    @Test
    void namedLocksHaveIndependentDefaultsCommandsAndResetAndRejectAmbiguousApi() {
        var v = rig(Map.of("splitType", "locked", "lockTorque", 900),
                lock("activeLock", 40), lock("locked", 30), 1, 1, false);
        assertEquals(2, v.powertrain.differentialLockCount(0));
        assertEquals("axle0", v.powertrain.differentialLockName(0, 0));
        assertEquals("axle1", v.powertrain.differentialLockName(0, 1));
        assertEquals(0, v.powertrain.differentialLockCapacity(0, "axle0"));
        assertEquals(30, v.powertrain.differentialLockCapacity(0, "axle1"));
        assertThrows(IllegalArgumentException.class, () -> v.powertrain.setDifferentialLockRatio(0, .5));
        assertThrows(IllegalArgumentException.class, () -> v.powertrain.differentialLockCapacity(0));

        v.powertrain.setDifferentialLockRatio(0, "axle0", .5);
        v.powertrain.setDifferentialLockRatio(0, "axle1", .25);
        assertEquals(20, v.powertrain.differentialLockCapacity(0, "axle0"));
        assertEquals(7.5, v.powertrain.differentialLockCapacity(0, "axle1"));
        v.powertrain.reset();
        assertEquals(0, v.powertrain.differentialLockCapacity(0, "axle0"));
        assertEquals(30, v.powertrain.differentialLockCapacity(0, "axle1"));
    }

    @Test
    void splitDisabledStillAllowsNamedAxleLocksToActIndependentlyInNeutral() {
        var v = rig(Map.of("splitType", "locked", "lockTorque", 1000),
                lock("activeLock", 100), lock("activeLock", 100), 1, 1, false);
        v.powertrain.setSplitClutchRatio(0, 0);
        v.powertrain.setDifferentialLockRatio(0, "axle0", 1);
        v.powertrain.setDifferentialLockRatio(0, "axle1", .5);
        speeds(v, 12, 6, 1, -5);
        v.powertrain.solve(.01f);
        assertEquals(0, v.powertrain.debugClutchTorque());
        assertTrue(SplitPowertrainRuntimeTest.torque(v, 0) < 0);
        assertEquals(-SplitPowertrainRuntimeTest.torque(v, 0), SplitPowertrainRuntimeTest.torque(v, 1), 1e-4);
        assertTrue(Math.abs(SplitPowertrainRuntimeTest.torque(v, 2))
                < Math.abs(SplitPowertrainRuntimeTest.torque(v, 0)));
        assertEquals(-SplitPowertrainRuntimeTest.torque(v, 2), SplitPowertrainRuntimeTest.torque(v, 3), 1e-4);
    }

    @Test
    void splitWithTwoLsdAxlesCompilesAndCouplesEachLocalDifferential() {
        Map<String, Object> lsd = Map.of("gearRatio", 1, "diffType", "lsd", "lsdPreload", 20,
                "lsdLockCoef", .2, "lsdRevLockCoef", .1);
        var v = rig(Map.of("splitType", "locked", "lockTorque", 1000), lsd, lsd, 1, 1, false);
        assertEquals(1, v.powertrain.driveCount(), v.powertrain.configurationDiagnostics().toString());
        assertEquals(0, v.powertrain.differentialLockCount(0));
        speeds(v, 12, -4, 10, -2);
        v.powertrain.solve(.01f);
        assertTrue(SplitPowertrainRuntimeTest.torque(v, 0) < 0);
        assertTrue(SplitPowertrainRuntimeTest.torque(v, 1) > 0);
        assertTrue(SplitPowertrainRuntimeTest.torque(v, 2) < 0);
        assertTrue(SplitPowertrainRuntimeTest.torque(v, 3) > 0);
    }

    @Test
    void neutralLockAccountsForShaftMountMotionWithoutRepeatedImpulse() {
        var rows = SplitPowertrainRuntimeTest.devices(
                Map.of("splitType", "locked", "lockTorque", 100000), true, 1, 1);
        for (int i : new int[]{6, 10}) rows.set(i, replaceParameters(rows.get(i), lock("locked", 100000)));
        var v = SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(rows);
        v.powertrain.finalizeSetup();
        assertEquals(3, v.powertrain.mountedReactionCount());
        v.powertrain.selectGear(0, 1);
        // Excite only the first branch mount. Its input moment is returned to
        // wheel supports, which also receive the wheel counter-torques.
        v.nodes.velZ[57] = 1;
        v.powertrain.solve(.01f);
        assertEquals(0, v.powertrain.transmittedTorque(0), 1e-6);
        assertTrue(Math.abs(SplitPowertrainRuntimeTest.torque(v, 0)) > 1e-3);
        SplitPowertrainRuntimeTest.integrate(v);
        SplitPowertrainRuntimeTest.clearForces(v);
        v.powertrain.solve(.01f);
        for (int w = 0; w < 4; w++) assertEquals(0, SplitPowertrainRuntimeTest.torque(v, w), 1e-3);
    }

    @Test
    void twoLocksAndSplitLockEqualAllFourSignedLocalSpeeds() {
        checkLockedSpeeds(false);
    }

    @Test
    void locksEqualizeSpeedsRelativeToMovingReactionMounts() {
        checkLockedSpeeds(true);
    }

    private void checkLockedSpeeds(boolean movingMounts) {
        double ratio0 = 2, ratio1 = -1;
        var v = rig(Map.of("splitType", "locked", "lockTorque", 100000),
                lock("locked", 100000), lock("locked", 100000), ratio0, ratio1, false);
        if (!movingMounts) {
            for (int w = 0; w < 4; w++) v.wheels.setReactionNodes(w, -1, -1, -1);
        }
        speeds(v, 20, -4, 8, 1);
        v.powertrain.solve(.01f);
        SplitPowertrainRuntimeTest.integrate(v);
        double[] local = new double[4];
        for (int w = 0; w < 4; w++) {
            // The fixture's first and third mount nodes are one unit apart along Y.
            int b = 13 * w;
            double mountSpeed = v.nodes.velZ[b + 2] - v.nodes.velZ[b];
            if (movingMounts) assertTrue(Math.abs(mountSpeed) > 1e-4);
            local[w] = (w < 2 ? ratio0 : ratio1) * (v.wheels.getAngularVelocity(w) - mountSpeed);
        }
        for (int i = 1; i < local.length; i++) assertEquals(local[0], local[i], 1e-4);
    }

    @Test
    void dctForwardReverseBackdriveAndHandoffStayFiniteWithBothAxleLocks() {
        for (boolean reverse : new boolean[]{false, true}) {
            var v = rig(Map.of("splitType", "locked", "lockTorque", 100000),
                    lock("activeLock", 100000), lock("locked", 100000), 1, 1, true);
            if (reverse) v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
            v.powertrain.engineState(0).angularVelocity = 0;
            v.powertrain.engineState(0).running = false;
            speeds(v, 0, 0, 15, 15);
            v.powertrain.solve(.01f);
            assertTrue(Double.isFinite(v.powertrain.debugClutchTorque()));
            for (int w = 0; w < 4; w++) assertTrue(Double.isFinite(SplitPowertrainRuntimeTest.torque(v, w)));
            assertNotEquals(0, v.powertrain.debugClutchTorque(), 1e-6, "secondary hubs should backdrive the crank");
            assertEquals(0, LsdPowertrainRuntimeTest.moment(v, 0, v.nodes.count - 1), 1e-2);

            SplitPowertrainRuntimeTest.clearForces(v);
            v.powertrain.requestShiftUp();
            v.powertrain.solve(.01f);
            assertTrue(Double.isFinite(v.powertrain.debugClutchTorque()), "shift handoff must remain finite");
            for (int w = 0; w < 4; w++) assertTrue(Double.isFinite(SplitPowertrainRuntimeTest.torque(v, w)));
        }
    }

    @Test
    void neutralClosedFourHubNetworkDissipatesEnergyAndBalancesHubMoments() {
        var v = rig(Map.of("splitType", "locked", "lockTorque", 100000),
                lock("locked", 100000), lock("locked", 100000), 1, 1, false);
        speeds(v, 14, -2, 7, 1);
        double previous = energy(v);
        for (int step = 0; step < 300; step++) {
            double[] before = new double[4], torque = new double[4], inertia = new double[4];
            for (int i = 0; i < 4; i++) {
                before[i] = v.wheels.getAngularVelocity(i);
                inertia[i] = v.wheels.getDriveRotationalInertia(i);
            }
            v.powertrain.solve(.01f);
            double netMoment = 0;
            for (int i = 0; i < 4; i++) {
                torque[i] = SplitPowertrainRuntimeTest.torque(v, i);
                netMoment += torque[i];
            }
            assertEquals(0, netMoment, nodeMomentRoundingBound(v),
                    "internal lock torques balance within node force moment rounding");
            SplitPowertrainRuntimeTest.integrate(v);
            for (int i = 0; i < 4; i++)
                assertEquals(before[i] + .01 * torque[i] / inertia[i], v.wheels.getAngularVelocity(i), 2e-5);
            double current = energy(v);
            assertTrue(current <= previous + 1e-6, "closed hub energy grew at step " + step);
            previous = current;
            SplitPowertrainRuntimeTest.clearForces(v);
        }
    }

    @Test
    void invalidHubOrSplitCommandDoesNotCommitForcesCrankOrDctMemory() {
        for (boolean invalidSplit : new boolean[]{false, true}) {
            var actual = rig(Map.of("splitType", "locked", "lockTorque", 1000),
                    lock("activeLock", 100), lock("activeLock", 100), 1, 1, true);
            var reference = rig(Map.of("splitType", "locked", "lockTorque", 1000),
                    lock("activeLock", 100), lock("activeLock", 100), 1, 1, true);
            for (var v : List.of(actual, reference)) {
                v.powertrain.setDualClutchChannel(0, 0, 2, .6);
                v.powertrain.setDualClutchChannel(0, 1, 3, .4);
                v.powertrain.engineState(0).angularVelocity = 100;
                speeds(v, 0, 0, 4, 4);
                v.powertrain.solve(.01f);
                SplitPowertrainRuntimeTest.clearForces(v);
            }
            double engineBefore = actual.powertrain.engineState(0).angularVelocity;
            if (invalidSplit) actual.powertrain.setSplitClutchRatio(0, Double.NaN);
            else for (int i = 31; i <= 34; i++) actual.nodes.mass[i] = 0;
            actual.powertrain.solve(.01f);
            assertEquals(engineBefore, actual.powertrain.engineState(0).angularVelocity);
            for (float force : actual.nodes.forceX) assertEquals(0, force);
            for (float force : actual.nodes.forceY) assertEquals(0, force);
            for (float force : actual.nodes.forceZ) assertEquals(0, force);
            if (invalidSplit) actual.powertrain.setSplitClutchRatio(0, 1);
            else for (int i = 31; i <= 34; i++) actual.nodes.mass[i] = 2;
            actual.powertrain.solve(.01f);
            reference.powertrain.solve(.01f);
            assertEquals(reference.powertrain.engineState(0).angularVelocity,
                    actual.powertrain.engineState(0).angularVelocity, 1e-5);
            for (int w = 0; w < 4; w++)
                assertEquals(SplitPowertrainRuntimeTest.torque(reference, w),
                        SplitPowertrainRuntimeTest.torque(actual, w), 1e-4);
        }
    }
}
