/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

class HydrodynamicCouplingSolverTest {
    private static HydrodynamicCouplingSolver.Parameters parameters(double fluidCapacity, double lockCapacity) {
        return HydrodynamicCouplingSolver.Parameters.calibrated(.30, 10, 1.8, .9, fluidCapacity, lockCapacity);
    }

    @Test
    void calibrationHasExplicitReferenceAndDiameterFifthPowerRatherThanHiddenDefaults() {
        var reference = parameters(Double.POSITIVE_INFINITY, 0);
        double speed = 2000 * Math.PI / 30;
        assertEquals(250, reference.coefficient() * speed * speed, 1e-10);
        var twiceDiameter = HydrodynamicCouplingSolver.Parameters.calibrated(.60, 20, 1.8, .9,
                Double.POSITIVE_INFINITY, 0);
        assertEquals(64 * reference.coefficient(), twiceDiameter.coefficient(), 1e-12);
    }

    @Test
    void stallHasAuthoredMultiplierAndBalancedStatorReaction() {
        var out = new HydrodynamicCouplingSolver.Result();
        HydrodynamicCouplingSolver.solve(.0005, 200, 0, .2, 0, 0, parameters(1000, 0), out);
        assertEquals(1.8, out.multiplier);
        assertTrue(out.fluidTorque > 0);
        assertEquals(1.8 * out.fluidTorque, out.turbineDriveTorque, 1e-10);
        assertEquals(0, -out.pumpLoadTorque + out.turbineDriveTorque + out.housingTorque, 1e-10);
        assertEquals(0, out.nextTurbineAV);
        assertTrue(out.fluidDissipationPower > 0);
    }

    @Test
    void fluidOnlyScalarHasIndependentClosedFormSolution() {
        var p = new HydrodynamicCouplingSolver.Parameters(.02, 1, .9, Double.POSITIVE_INFINITY, 0);
        var out = new HydrodynamicCouplingSolver.Result();
        double dt = .1, inertia = .5, compliance = .25, freeSlip = 10;
        HydrodynamicCouplingSolver.solve(dt, 13, 3, inertia, compliance, 0, p, out);
        double response = 1 / inertia + compliance;
        double conductance = p.conductance(13, 3, 1);
        // Post-slip x solves x + dt*A*g*x = freeSlip.
        double x = freeSlip / (1 + dt * response * conductance);
        assertEquals(conductance * x, out.fluidTorque, 1e-11);
        assertEquals(x, out.nextPumpAV - out.nextTurbineAV, 1e-11);
    }

    @Test
    void highSpeedSmallSlipTransfersTurbomachineryTorqueRatherThanPureSlipSquared() {
        var p = parameters(Double.POSITIVE_INFINITY, 0);
        var out = new HydrodynamicCouplingSolver.Result();
        double pumpAV = 5000 * Math.PI / 30;
        double turbineAV = 4500 * Math.PI / 30;
        HydrodynamicCouplingSolver.solve(.0005, pumpAV, turbineAV, 1000, 0, 0, p, out);
        // Euler/Föttinger scaling: T ~ K * (pumpAV^2 - turbineAV^2) >> K * (pumpAV - turbineAV)^2.
        double slip = pumpAV - turbineAV;
        double expected = p.coefficient() * (pumpAV * pumpAV - turbineAV * turbineAV);
        assertEquals(expected, out.fluidTorque, 1.0);
        assertTrue(out.fluidTorque > 15 * p.coefficient() * slip * slip);
    }

    @Test
    void overrunAndOppositeRotationUsePassiveEqualTorqueBranch() {
        var out = new HydrodynamicCouplingSolver.Result();
        for (double[] speed : new double[][]{{20, 100}, {0, 30}, {20, -30}, {-20, 30}, {-20, -100}}) {
            HydrodynamicCouplingSolver.solve(.02, speed[0], speed[1], .3, .5, 0, parameters(1000, 0), out);
            assertEquals(1, out.multiplier);
            assertEquals(0, out.housingTorque, 0);
            assertTrue(out.fluidDissipationPower >= -1e-9);
            assertTrue(Math.abs(out.nextPumpAV - out.nextTurbineAV) <= Math.abs(speed[0] - speed[1]) + 1e-9);
        }
    }

    @Test
    void randomFluidAndLockupJointSolveSatisfiesConstitutivePowerAndEnergyBalances() {
        var random = new Random(7812903);
        var out = new HydrodynamicCouplingSolver.Result();
        for (int sample = 0; sample < 2000; sample++) {
            double pump = random.nextDouble() * 600 - 300, turbine = random.nextDouble() * 600 - 300;
            double inertia = .1 + random.nextDouble(), compliance = .02 + random.nextDouble() * 5;
            double dt = .0005 + .1 * random.nextDouble(), command = random.nextDouble();
            var p = parameters(random.nextDouble() * 1000, random.nextDouble() * 1000);
            HydrodynamicCouplingSolver.solve(dt, pump, turbine, inertia, compliance, command, p, out);
            double slip = out.nextPumpAV - out.multiplier * out.nextTurbineAV;
            double conductance = p.conductance(pump, turbine, out.multiplier);
            double expectedFluid = Math.copySign(Math.min(conductance * Math.abs(slip), p.fluidTorqueCapacity()), slip);
            assertEquals(expectedFluid, out.fluidTorque, 2e-8);
            double lockSlip = out.nextPumpAV - out.nextTurbineAV;
            assertTrue(Math.abs(out.lockupTorque) <= command * p.lockupTorqueCapacity() + 1e-9);
            if (Math.abs(out.lockupTorque) < command * p.lockupTorqueCapacity() - 1e-7)
                assertEquals(0, lockSlip, 1e-7);
            assertTrue(out.fluidDissipationPower >= -1e-6);
            assertTrue(out.lockupDissipationPower >= -1e-6);
            assertEquals(0, -out.pumpLoadTorque + out.turbineDriveTorque + out.housingTorque, 1e-10);
            double before = .5 * inertia * pump * pump + .5 / compliance * turbine * turbine;
            double after = .5 * inertia * out.nextPumpAV * out.nextPumpAV
                    + .5 / compliance * out.nextTurbineAV * out.nextTurbineAV;
            double numericalLoss = .5 * dt * dt * (out.pumpLoadTorque * out.pumpLoadTorque / inertia
                    + compliance * out.turbineDriveTorque * out.turbineDriveTorque);
            assertEquals(dt * (out.fluidDissipationPower + out.lockupDissipationPower) + numericalLoss,
                    before - after, 2e-8);
        }
    }

    @Test
    void lockupCanStickWhileFluidTorqueStillSatisfiesItsOwnEndStepLaw() {
        var p = parameters(500, 10000);
        var out = new HydrodynamicCouplingSolver.Result();
        HydrodynamicCouplingSolver.solve(.1, 100, 20, .5, .25, 1, p, out);
        assertEquals(out.nextPumpAV, out.nextTurbineAV, 1e-9);
        // Frozen m>1 may give a reverse fluid torque when lockup enforces equal speeds.
        // The joint solution remains passive; this is explicitly a surrogate limitation.
        assertTrue(out.fluidDissipationPower >= -1e-9);
        assertEquals(0, out.lockupDissipationPower, 1e-8);
    }

    @Test
    void longCoastIncludingLockupDoesNotCreateEnergy() {
        var p = parameters(700, 400);
        var out = new HydrodynamicCouplingSolver.Result();
        double pump = 300, turbine = -100, inertia = .2, compliance = .4;
        double previous = .5 * inertia * pump * pump + .5 / compliance * turbine * turbine;
        for (int step = 0; step < 1000; step++) {
            HydrodynamicCouplingSolver.solve(.0005, pump, turbine, inertia, compliance, step > 300 ? 1 : 0, p, out);
            pump = out.nextPumpAV;
            turbine = out.nextTurbineAV;
            double next = .5 * inertia * pump * pump + .5 / compliance * turbine * turbine;
            assertTrue(next <= previous + 1e-9);
            previous = next;
        }
    }

    @Test
    void zeroFluidAndLockupCapacityGiveFreeEndpoints() {
        var out = new HydrodynamicCouplingSolver.Result();
        HydrodynamicCouplingSolver.solve(.01, 100, 20, .5, .2, 1, parameters(0, 0), out);
        assertEquals(100, out.nextPumpAV);
        assertEquals(20, out.nextTurbineAV);
        assertEquals(0, out.fluidTorque);
        assertEquals(0, out.lockupTorque);
    }

    @Test
    void multiplierIsFinitePassiveAndContinuousAcrossSelectedForwardRegion() {
        var p = new HydrodynamicCouplingSolver.Parameters(.01, 4.21, .67, 1000, 0);
        for (int i = 0; i <= 1000; i++) {
            double s = i / 1000.0;
            double m = HydrodynamicCouplingSolver.multiplier(100, s * 100, p);
            assertTrue(m >= 1 && m <= p.stallTorqueRatio());
            assertTrue(m * s <= 1 + 1e-12);
        }
        assertEquals(1, HydrodynamicCouplingSolver.multiplier(100, 67, p));
    }

    @Test
    void invalidPhysicsDoesNotBecomeAnInventedFallback() {
        assertThrows(IllegalArgumentException.class, () -> new HydrodynamicCouplingSolver.Parameters(.1, .9, .9, 100, 0));
        assertThrows(IllegalArgumentException.class, () -> new HydrodynamicCouplingSolver.Parameters(.1, 2, 0, 100, 0));
        assertThrows(IllegalArgumentException.class, () -> HydrodynamicCouplingSolver.Parameters.calibrated(0, 10, 2, .9, 100, 0));
        assertThrows(IllegalArgumentException.class, () -> HydrodynamicCouplingSolver.solve(.01, 10, 0, .2, -.1, 0,
                parameters(1000, 0), new HydrodynamicCouplingSolver.Result()));
    }
}
