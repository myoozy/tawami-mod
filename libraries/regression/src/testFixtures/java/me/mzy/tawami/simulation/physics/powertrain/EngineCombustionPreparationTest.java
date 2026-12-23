/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (c) 2026 M1AO
 * Synthetic input/ownership checks; no upstream implementation consulted.
 */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class EngineCombustionPreparationTest {
    private static final double RPM_TO_OMEGA = Math.PI / 30.0;
    private static NaturallyAspiratedEngineSolver.Parameters parameters() {
        return new NaturallyAspiratedEngineSolver.Parameters(1, 800, 6000, 10, .2,
                100, 400, 200, new double[]{0, 2000, 6000}, new double[]{100, 200, 100});
    }
    private static NaturallyAspiratedEngineSolver.State state(double rpm, boolean running) {
        var s = new NaturallyAspiratedEngineSolver.State();
        s.angularVelocity = rpm * RPM_TO_OMEGA;
        s.running = running;
        return s;
    }

    @Test void preparationUsesBeginningSpeedAndLeavesStateUntouched() {
        var s = state(1000, true);
        s.combustionTorque = 17;
        s.actualThrottle = .7;
        s.limiterActive = true;
        var p = NaturallyAspiratedEngineSolver.prepare(s, parameters(), .001, 1, false, 50, .4);
        assertEquals(1000, p.rpmBegin(), 1e-10);
        assertEquals(150, p.availableBaseTorque(), 1e-10);
        assertEquals(60, p.baseCombustionTorque(), 1e-10);
        assertEquals(60 * 1000 * RPM_TO_OMEGA, p.positiveCombustionPower(), 1e-9);
        assertEquals(1000 * RPM_TO_OMEGA, s.angularVelocity);
        assertEquals(17, s.combustionTorque);
        assertEquals(.7, s.actualThrottle);
        assertTrue(s.running);
        assertTrue(s.limiterActive);
        NaturallyAspiratedEngineSolver.advance(p);
        assertEquals(60, s.combustionTorque, 1e-10);
        assertFalse(s.limiterActive);
        assertFalse(p.isReady());
        assertEquals(1000, p.rpmBegin(), 1e-10);
    }

    @Test void packetIsReusedAndCannotBeConsumedTwice() {
        var s = state(1000, true);
        var params = parameters();
        var first = NaturallyAspiratedEngineSolver.prepare(s, params, .001, .5, false, 0);
        NaturallyAspiratedEngineSolver.advance(first);
        double after = s.angularVelocity;
        assertThrows(IllegalStateException.class, () -> NaturallyAspiratedEngineSolver.advance(first));
        assertEquals(after, s.angularVelocity);
        var next = NaturallyAspiratedEngineSolver.prepare(s, params, .001, 1, false, 0);
        assertSame(first, next);
        assertTrue(next.isReady());
        NaturallyAspiratedEngineSolver.advance(next);
    }

    @Test void changedBeginningSpeedOrRunningRejectsPendingWork() {
        var s = state(1000, true);
        var params = parameters();
        var p = NaturallyAspiratedEngineSolver.prepare(s, params, .001, 1, false, 0);
        s.angularVelocity += 1;
        double changed = s.angularVelocity;
        assertThrows(IllegalStateException.class, () -> NaturallyAspiratedEngineSolver.advance(p));
        assertEquals(changed, s.angularVelocity);
        var pending = NaturallyAspiratedEngineSolver.prepare(s, params, .001, 1, false, 0);
        s.running = false;
        assertThrows(IllegalStateException.class, () -> NaturallyAspiratedEngineSolver.advance(pending));
        assertFalse(s.running);
    }

    @Test void resetAndInvalidReplacementInvalidatePreparedValues() {
        var s = state(1000, true);
        var params = parameters();
        var p = NaturallyAspiratedEngineSolver.prepare(s, params, .001, 1, false, 0);
        NaturallyAspiratedEngineSolver.reset(s, params);
        assertThrows(IllegalStateException.class, p::baseCombustionTorque);
        assertThrows(IllegalStateException.class, () -> NaturallyAspiratedEngineSolver.advance(p));
        NaturallyAspiratedEngineSolver.prepare(s, params, .001, 1, false, 0);
        assertThrows(IllegalArgumentException.class, () -> NaturallyAspiratedEngineSolver.prepare(
                s, params, .001, 1, false, 0, 1.1));
        assertFalse(p.isReady());
        assertThrows(IllegalStateException.class, p::positiveCombustionPower);
    }

    @Test void stepEndStallDoesNotEraseThisStepsCombustion() {
        var s = state(200.01, true);
        var p = NaturallyAspiratedEngineSolver.prepare(s, parameters(), .0005, 1, false, 1000);
        assertTrue(p.runningForStep());
        assertTrue(p.baseCombustionTorque() > 0);
        double power = p.positiveCombustionPower();
        NaturallyAspiratedEngineSolver.advance(p);
        assertFalse(s.running);
        assertEquals(power, p.positiveCombustionPower());
        assertEquals(s.combustionTorque, p.baseCombustionTorque());
        var following = NaturallyAspiratedEngineSolver.prepare(s, parameters(), .0005, 1, false, 0);
        assertEquals(0, following.baseCombustionTorque());
        assertEquals(0, following.positiveCombustionPower());
    }

    @Test void starterCutoffAndReductionAreSeparateFromBaseFuel() {
        var params = parameters();
        var stopped = state(0, false);
        var p = NaturallyAspiratedEngineSolver.prepare(stopped, params, .0005, 1, true, 0);
        assertEquals(100, p.starterTorque());
        assertEquals(0, p.baseCombustionTorque());
        assertEquals(0, p.positiveCombustionPower());
        var limited = state(6001, true);
        p = NaturallyAspiratedEngineSolver.prepare(limited, params, .0005, 1, false, 0);
        assertTrue(p.limiterActive());
        assertEquals(0, p.availableBaseTorque());
        assertEquals(1, p.actualThrottle());
        assertEquals(0, p.positiveCombustionPower());
        var idling = state(700, true);
        p = NaturallyAspiratedEngineSolver.prepare(idling, params, .0005, 0, false, 15, 0);
        assertTrue(p.actualThrottle() > 0);
        assertEquals(0, p.baseCombustionTorque());
        assertEquals(0, p.positiveCombustionPower());
    }

    @Test void derivedPowerOverflowIsDiagnosedWithoutChangingNaIntegration() {
        var params = new NaturallyAspiratedEngineSolver.Parameters(1, 800, 1e200, 0, 0,
                0, 400, 200, new double[]{0, 1e200}, new double[]{1e300, 1e300});
        var s = state(1000, true);
        s.angularVelocity = 1e100;
        var p = NaturallyAspiratedEngineSolver.prepare(s, params, .001, 1, false, 0);
        assertThrows(IllegalStateException.class, p::positiveCombustionPower);
        NaturallyAspiratedEngineSolver.advance(p);
        assertTrue(Double.isFinite(s.angularVelocity));
    }
}
