/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (c) 2026 M1AO
 * Synthetic tests for independently authored rotational dynamics.
 */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class NaturallyAspiratedEngineSolverTest {
    @Test void torqueCurveIsLinearInsideAndZeroOutside() {
        var p=new NaturallyAspiratedEngineSolver.Parameters(1,500,7000,0,0,100,400,200,
                new double[]{0,1000,2000},new double[]{0,100,60});
        assertEquals(80,p.torqueAtRpm(1500));
        assertEquals(60,p.torqueAtRpm(2000));
        assertEquals(0,p.torqueAtRpm(Math.nextUp(2000.0)));
        assertEquals(0,p.torqueAtRpm(-1));
    }
    private static final double RPM_TO_OMEGA = Math.PI / 30.0;

    private static NaturallyAspiratedEngineSolver.Parameters parameters(double friction, double viscosity) {
        return new NaturallyAspiratedEngineSolver.Parameters(1, 800, 6000,
                friction, viscosity, 100, 400, 200,
                new double[]{0, 2000, 6000}, new double[]{100, 200, 100});
    }

    @Test void idleYieldsAtTargetThenDirectlyBalancesLoadWithReserveBelowIt() {
        var parameters = parameters(10, 0.2);
        var state = new NaturallyAspiratedEngineSolver.State();
        NaturallyAspiratedEngineSolver.reset(state, parameters);
        NaturallyAspiratedEngineSolver.step(state, parameters, 0.001, 0, false, 15);
        assertEquals(0, state.actualThrottle);
        assertTrue(state.angularVelocity < 800 * RPM_TO_OMEGA);
        double previousOmega = state.angularVelocity;
        double availableTorque = 100 + 100 * (previousOmega / RPM_TO_OMEGA) / 2000;
        NaturallyAspiratedEngineSolver.step(state, parameters, 0.001, 0, false, 15);
        assertTrue(state.running);
        assertEquals(25 + 0.2 * previousOmega + 0.05 * availableTorque,
                state.combustionTorque, 1e-10);
        assertTrue(state.angularVelocity > previousOmega);
    }

    @Test void idleRescueHasNoRecoveryTimerOrErrorProportionalOpening() {
        var parameters = new NaturallyAspiratedEngineSolver.Parameters(1, 800, 6000,
                10, 0, 100, 400, 200, new double[]{0, 6000}, new double[]{100, 100});
        var fastState = new NaturallyAspiratedEngineSolver.State();
        var slowState = new NaturallyAspiratedEngineSolver.State();
        fastState.running = slowState.running = true;
        fastState.angularVelocity = 700 * RPM_TO_OMEGA;
        slowState.angularVelocity = 400 * RPM_TO_OMEGA;
        NaturallyAspiratedEngineSolver.step(fastState, parameters, 0.001, 0, false, 20);
        NaturallyAspiratedEngineSolver.step(slowState, parameters, 0.001, 0, false, 20);
        assertEquals(0.35, fastState.actualThrottle, 1e-12);
        assertEquals(fastState.actualThrottle, slowState.actualThrottle);
        assertEquals(300 * RPM_TO_OMEGA, fastState.angularVelocity - slowState.angularVelocity, 1e-10);
    }

    @Test void idleCannotExceedFullThrottleOrSuppressDriverAndYieldsAboveTarget() {
        var state = new NaturallyAspiratedEngineSolver.State();
        state.running = true;
        state.angularVelocity = 700 * RPM_TO_OMEGA;
        NaturallyAspiratedEngineSolver.step(state, parameters(10, 0), 0.001, 0.8, false, 0);
        assertEquals(0.8, state.actualThrottle);
        state.angularVelocity = 700 * RPM_TO_OMEGA;
        NaturallyAspiratedEngineSolver.step(state, parameters(10, 0), 0.001, 0, false, 200);
        assertEquals(1, state.actualThrottle);
        state.angularVelocity = 801 * RPM_TO_OMEGA;
        NaturallyAspiratedEngineSolver.step(state, parameters(10, 0), 0.001, 0.2, false, 100);
        assertEquals(0.2, state.actualThrottle);
    }

    @Test void fullThrottleUsesLinearCurveAndInertia() {
        var state = new NaturallyAspiratedEngineSolver.State();
        state.running = true;
        state.angularVelocity = 1000 * RPM_TO_OMEGA;
        NaturallyAspiratedEngineSolver.step(state, parameters(0, 0), 0.01, 1, false, 50);
        assertEquals(150, state.combustionTorque, 1e-10);
        assertEquals(1000 * RPM_TO_OMEGA + 1, state.angularVelocity, 1e-10);
    }

    @Test void cutoffRemovesFuelAtMaximumRpmAndResumesBelowIt() {
        var state = new NaturallyAspiratedEngineSolver.State();
        state.running = true;
        state.angularVelocity = 6000 * RPM_TO_OMEGA;
        NaturallyAspiratedEngineSolver.step(state, parameters(10, 0), 0.01, 1, false, 0);
        assertTrue(state.limiterActive);
        assertEquals(0, state.combustionTorque);
        NaturallyAspiratedEngineSolver.step(state, parameters(10, 0), 0.01, 1, false, 0);
        assertFalse(state.limiterActive);
        assertTrue(state.combustionTorque > 0);
    }

    @Test void frictionCannotCauseReverseButExternalLoadCan() {
        var state = new NaturallyAspiratedEngineSolver.State();
        state.angularVelocity = 1;
        NaturallyAspiratedEngineSolver.step(state, parameters(100, 1), 1, 0, false, 0);
        assertEquals(0, state.angularVelocity);
        NaturallyAspiratedEngineSolver.step(state, parameters(0, 0), 0.1, 1, false, 50);
        assertEquals(-5, state.angularVelocity);
        assertEquals(0, state.combustionTorque);
        assertFalse(state.running);
        NaturallyAspiratedEngineSolver.step(state, parameters(0, 0), 0.1, 0, false, -10);
        assertEquals(-4, state.angularVelocity);
    }

    @Test void overloadStallsAndStarterCanRestart() {
        var parameters = parameters(10, 0);
        var state = new NaturallyAspiratedEngineSolver.State();
        NaturallyAspiratedEngineSolver.reset(state, parameters);
        NaturallyAspiratedEngineSolver.step(state, parameters, 0.1, 0, false, 1000);
        assertFalse(state.running);
        state.angularVelocity = 0;
        for (int i = 0; i < 300; i++) {
            NaturallyAspiratedEngineSolver.step(state, parameters, 0.001, 0, true, 0);
        }
        assertTrue(state.running);
        assertTrue(state.angularVelocity >= parameters.crankingRPM() * RPM_TO_OMEGA);
    }

    @Test void stalledCrankRecoversThroughExternalBackdriveWithoutStarter() {
        var p = parameters(0, 0);
        var state = new NaturallyAspiratedEngineSolver.State();
        // A stalled shaft cannot burn fuel or start itself from rest.
        NaturallyAspiratedEngineSolver.step(state, p, .0005, 1, false, 0);
        assertFalse(state.running);
        assertEquals(0, state.angularVelocity);
        assertEquals(0, state.actualThrottle);
        // An external torque (e.g. the engaged driveline) brings it to firing speed.
        NaturallyAspiratedEngineSolver.step(state, p, .1, 1, false, -300);
        assertTrue(state.running);
        assertEquals(0, state.combustionTorque); // The crossing step began below firing speed.
        NaturallyAspiratedEngineSolver.step(state, p, .0005, .7, false, 0);
        assertTrue(state.running);
        assertEquals(.7, state.actualThrottle);
        assertTrue(state.combustionTorque > 0);
    }

    @Test void recoveredSpeedRestoresIdleRescueAndPedalAfterRepeatedStalls() {
        var p = parameters(10, 0);
        var state = new NaturallyAspiratedEngineSolver.State();
        for (int i = 0; i < 3; i++) {
            state.angularVelocity = 100 * RPM_TO_OMEGA;
            NaturallyAspiratedEngineSolver.step(state, p, .0005, 1, false, 0);
            assertFalse(state.running);
            assertEquals(0, state.actualThrottle);
            state.angularVelocity = 700 * RPM_TO_OMEGA;
            NaturallyAspiratedEngineSolver.step(state, p, .0005, 0, false, 0);
            assertTrue(state.running);
            assertTrue(state.actualThrottle > 0, "Idle rescue resumes below idle");
            state.angularVelocity = 1000 * RPM_TO_OMEGA;
            NaturallyAspiratedEngineSolver.step(state, p, .0005, .6, false, 0);
            assertEquals(.6, state.actualThrottle);
            assertTrue(state.combustionTorque > 0);
        }
    }

    @Test void firingThresholdUsesForwardCrankingSpeedRatherThanIdleOrAbsoluteSpeed() {
        var p = parameters(0, 0);
        for (double rpm : new double[]{-1000, 0, 199, 200, 201, 700, 801}) {
            var state = new NaturallyAspiratedEngineSolver.State();
            state.angularVelocity = rpm * RPM_TO_OMEGA;
            var prepared = NaturallyAspiratedEngineSolver.prepare(state, p, .0005, 1, false, 0);
            assertEquals(rpm >= 200, prepared.runningForStep(), "rpm=" + rpm);
            assertEquals(rpm >= 200 ? 1 : 0, prepared.actualThrottle());
            assertEquals(0, prepared.starterTorque());
            NaturallyAspiratedEngineSolver.advance(prepared);
            assertEquals(rpm >= 200, state.running, "rpm=" + rpm);
        }
    }

    @Test void starterStopsApplyingTorqueAtItsMaximumSpeed() {
        var state = new NaturallyAspiratedEngineSolver.State();
        state.running = true;
        state.angularVelocity = 1000 * RPM_TO_OMEGA;
        var parameters = parameters(0, 0);
        NaturallyAspiratedEngineSolver.step(state, parameters, 0.01, 0, true, 0);
        assertEquals(1000 * RPM_TO_OMEGA, state.angularVelocity, 1e-10);
    }

    @Test void parametersRejectMalformedDataAndProtectCurveArrays() {
        assertThrows(IllegalArgumentException.class, () -> parameters(Double.NaN, 0));
        assertThrows(IllegalArgumentException.class, () -> new NaturallyAspiratedEngineSolver.Parameters(
                1, 800, 6000, 0, 0, 1, 400, 200,
                new double[]{0, 0}, new double[]{100, 100}));
        double[] rpm = {0, 6000};
        double[] torque = {100, 100};
        var parameters = new NaturallyAspiratedEngineSolver.Parameters(
                1, 800, 6000, 0, 0, 100, 400, 200, rpm, torque);
        torque[0] = 999;
        parameters.copyTorqueCurve()[0] = 888;
        assertArrayEquals(new double[]{100, 100}, parameters.copyTorqueCurve());
        var state = new NaturallyAspiratedEngineSolver.State();
        assertThrows(IllegalArgumentException.class, () -> NaturallyAspiratedEngineSolver.step(
                state, parameters, 0, 0, false, 0));
        assertThrows(IllegalArgumentException.class, () -> NaturallyAspiratedEngineSolver.step(
                state, parameters, 0.01, Double.NaN, false, 0));
    }
}
