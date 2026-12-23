/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

/** Additional original synthetic DCT graph, mounting and actual hub-force integration checks. */
class DualClutchMappingTest {
    private static final float DT = .01f;

    private static List<Device> dual(List<Device> input) {
        var rows = new ArrayList<>(input);
        rows.remove(1);
        rows.set(1, new Device("dctGearbox", "box", "engine", 1,
                Map.of("gearRatios", List.of(-2, 0, 2, 1), "clutchTorque", 200,
                        "clutchStiffness", 10000, "additionalEngineInertia", .1)));
        return rows;
    }

    private static SoftBodyVehicle rig(List<Device> rows) {
        var vehicle = SplitPowertrainRuntimeTest.body();
        vehicle.powertrain.addSpecs(rows);
        vehicle.powertrain.finalizeSetup();
        assertEquals(1, vehicle.powertrain.driveCount(), vehicle.powertrain.configurationDiagnostics().toString());
        return vehicle;
    }

    private static void drive(SoftBodyVehicle vehicle, boolean reverse) {
        if (reverse) vehicle.powertrain.requestShiftDown(); else vehicle.powertrain.requestShiftUp();
        vehicle.powertrain.engineState(0).angularVelocity = 100;
        vehicle.powertrain.engineState(0).running = false;
    }

    private static double weighted(SoftBodyVehicle vehicle) { return DualClutchPowertrainTest.weighted(vehicle); }
    private static double torque(SoftBodyVehicle vehicle, int wheel) { return CenterPowertrainTest.torque(vehicle, wheel); }
    private static double moment(SoftBodyVehicle vehicle, int mount) {
        return LsdPowertrainRuntimeTest.moment(vehicle, 52 + mount * 3, 54 + mount * 3);
    }

    @Test
    void asymmetricCenterKeepsBothSignedReductionsAndOutputSideViscosity() {
        for (double share : new double[]{.2, .73}) for (boolean reverse : new boolean[]{false, true}) {
            var vehicle = rig(dual(CenterPowertrainTest.devices(
                    CenterPowertrainTest.parameters(10, 50, 1, share), false, 2, -1)));
            drive(vehicle, reverse);
            double[] initial = {12, 8, 1, -1};
            for (int wheel = 0; wheel < 4; wheel++) CenterPowertrainTest.speed(vehicle, wheel, initial[wheel]);
            vehicle.powertrain.solve(DT);
            double input = 2 * weighted(vehicle); // upstream ideal shaft's authored ratio is 2
            double lambda = input * share - torque(vehicle, 0); // left axle ratio=2, each share=.5
            assertEquals(input * share - lambda, torque(vehicle, 1), 1e-4);
            assertEquals(-.5 * (input * (1 - share) + lambda), torque(vehicle, 2), 1e-4);
            assertEquals(torque(vehicle, 2), torque(vehicle, 3), 1e-4);
            double[] expected = new double[4];
            for (int wheel = 0; wheel < 4; wheel++) {
                assertEquals(initial[wheel], vehicle.wheels.getAngularVelocity(wheel), 1e-6);
                expected[wheel] = initial[wheel] + DT * torque(vehicle, wheel) / (wheel < 2 ? 4 : 8);
            }
            LsdPowertrainRuntimeTest.integrate(vehicle, DT);
            for (int wheel = 0; wheel < 4; wheel++)
                assertEquals(expected[wheel], vehicle.wheels.getAngularVelocity(wheel), 1e-5);
            double postSlip = CenterPowertrainTest.axle(vehicle, 0, 2) - CenterPowertrainTest.axle(vehicle, 1, -1);
            assertEquals(Math.clamp(10 * postSlip, -50, 50), lambda, 2e-4);
            assertEquals(0, LsdPowertrainRuntimeTest.moment(vehicle, 0, vehicle.nodes.count - 1), 1e-2);
        }
    }

    @Test
    void primaryPortTwoAndZeroCommandDriveOnlyItsActualSignedBranch() {
        for (boolean reverse : new boolean[]{false, true}) {
            var vehicle = rig(dual(SplitPowertrainRuntimeTest.devices(
                    Map.of("splitType", "locked", "lockTorque", 50, "defaultClutchRatio", 0,
                            "primaryOutputID", 2), true, 2, -1)));
            drive(vehicle, reverse);
            vehicle.powertrain.solve(DT);
            double weighted = weighted(vehicle);
            assertTrue(Math.abs(weighted) > 0);
            assertEquals(0, torque(vehicle, 0), 1e-6);
            assertEquals(0, torque(vehicle, 1), 1e-6);
            assertEquals(-5 * weighted, torque(vehicle, 2), 1e-4); // up=2, branch=5, axle=-1, two wheels
            assertEquals(-5 * weighted, torque(vehicle, 3), 1e-4);
            assertEquals(-weighted, moment(vehicle, 0), 1e-3);
            assertEquals(0, moment(vehicle, 1), 1e-3);
            assertEquals(-weighted, moment(vehicle, 2), 1e-3);
            assertEquals(0, LsdPowertrainRuntimeTest.moment(vehicle, 0, vehicle.nodes.count - 1), 1e-2);
        }
    }

    @Test
    void primaryPortTwoInNeutralUsesCouplingInLocalBranchCoordinates() {
        var vehicle = rig(dual(SplitPowertrainRuntimeTest.devices(
                Map.of("splitType", "viscous", "viscousCoef", 10, "viscousTorque", 30,
                        "primaryOutputID", 2), false, 2, -1)));
        for (int wheel = 0; wheel < 4; wheel++) CenterPowertrainTest.speed(vehicle, wheel, wheel < 2 ? 10 : 0);
        vehicle.powertrain.solve(DT);
        assertEquals(0, vehicle.powertrain.debugClutchTorque());
        double lambda = torque(vehicle, 0); // secondary axle ratio 2: .5*2*lambda
        assertTrue(lambda < 0);
        assertEquals(lambda, torque(vehicle, 1), 1e-5);
        assertEquals(.5 * lambda, torque(vehicle, 2), 1e-5); // primary -1: -.5*(-1)*lambda
        assertEquals(.5 * lambda, torque(vehicle, 3), 1e-5);
        LsdPowertrainRuntimeTest.integrate(vehicle, DT);
        double postSlip = CenterPowertrainTest.axle(vehicle, 1, -1) - CenterPowertrainTest.axle(vehicle, 0, 2);
        assertEquals(Math.clamp(10 * postSlip, -30, 30), lambda, 1e-4);
    }

    private static List<Device> rangeRows() {
        var rows = dual(CenterPowertrainTest.devices(CenterPowertrainTest.parameters(0, 0, 1, .5), false, 1, 1));
        rows.set(2, new Device("torsionReactor", "up", "box", 1, SplitPowertrainRuntimeTest.mount(0, 1)));
        rows.set(3, new Device("differential", "split", "last", 1, CenterPowertrainTest.parameters(0, 0, 1, .5)));
        rows.add(new Device("rangeBox", "rangeA", "up", 1, Map.of("gearRatios", List.of(2, 5))));
        rows.add(new Device("torsionReactor", "middle", "rangeA", 1, SplitPowertrainRuntimeTest.mount(1, 1)));
        rows.add(new Device("rangeBox", "rangeB", "middle", 1, Map.of("gearRatios", List.of(3, 7))));
        rows.add(new Device("torsionReactor", "last", "rangeB", 1, SplitPowertrainRuntimeTest.mount(2, 1)));
        return rows;
    }

    @Test
    void twoNonunitRangesMoveEachMountsInputMomentAtItsOwnDepth() {
        for (boolean reverse : new boolean[]{false, true}) for (int selectionA = 0; selectionA < 2; selectionA++)
            for (int selectionB = 0; selectionB < 2; selectionB++) {
                var vehicle = rig(rangeRows());
                double a = selectionA == 0 ? 2 : 5, b = selectionB == 0 ? 3 : 7;
                vehicle.powertrain.setRange(0, 0, selectionA);
                vehicle.powertrain.setRange(0, 1, selectionB);
                drive(vehicle, reverse);
                vehicle.powertrain.solve(DT);
                double weighted = weighted(vehicle);
                assertEquals(3, vehicle.powertrain.mountedReactionCount());
                for (int wheel = 0; wheel < 4; wheel++) assertEquals(.25 * a * b * weighted, torque(vehicle, wheel), 2e-3);
                assertEquals(-weighted, moment(vehicle, 0), 2e-3);
                assertEquals((1 - a) * weighted, moment(vehicle, 1), 2e-3);
                assertEquals(a * (1 - b) * weighted, moment(vehicle, 2), 3e-3);
                assertEquals(0, LsdPowertrainRuntimeTest.moment(vehicle, 0, vehicle.nodes.count - 1), 2e-2);
            }
    }

    @Test
    void neutralOrPedalDisconnectionRetainsCenterButZeroSplitCommandDoesNot() {
        for (boolean neutral : new boolean[]{false, true}) {
            var vehicle = rig(dual(CenterPowertrainTest.devices(CenterPowertrainTest.parameters(10, 50, 1, .3), false, 1, 1)));
            if (!neutral) drive(vehicle, false);
            vehicle.powertrain.setControls(0, 1);
            for (int wheel = 0; wheel < 4; wheel++) CenterPowertrainTest.speed(vehicle, wheel, wheel < 2 ? 10 : 0);
            vehicle.powertrain.solve(DT);
            assertEquals(0, vehicle.powertrain.debugClutchTorque());
            assertTrue(torque(vehicle, 0) < 0);
            assertTrue(torque(vehicle, 2) > 0);
            assertEquals(0, vehicle.powertrain.dualClutchElasticEnergy(0));
        }
        var split = rig(dual(SplitPowertrainRuntimeTest.devices(
                Map.of("splitType", "locked", "lockTorque", 50, "defaultClutchRatio", 0), false, 1, 1)));
        for (int wheel = 0; wheel < 4; wheel++) CenterPowertrainTest.speed(split, wheel, wheel < 2 ? 10 : 0);
        split.powertrain.solve(DT);
        for (int wheel = 0; wheel < 4; wheel++) assertEquals(0, torque(split, wheel), 1e-6);
    }

    private static double energy(SoftBodyVehicle vehicle) {
        double omega = vehicle.powertrain.engineState(0).angularVelocity;
        return .5 * 1.1 * omega * omega + vehicle.powertrain.dualClutchElasticEnergy(0)
                + DrivelineTestPhysics.kineticEnergy(vehicle);
    }

    @Test
    void engagementIncreaseHandoffAndPedalVariationDoNotCreateMechanicalEnergy() {
        var vehicle = rig(dual(CenterPowertrainTest.devices(CenterPowertrainTest.parameters(10, 50, 1, .3), false, 1, 1)));
        drive(vehicle, false);
        // Keep this a passive mechanics test even when backdrive reaches firing speed.
        vehicle.powertrain.setEngineTorqueFactor(0, 0);
        for (int wheel = 0; wheel < 4; wheel++) CenterPowertrainTest.speed(vehicle, wheel, wheel < 2 ? 8 : -2);
        float dt = .0005f;
        double previous = energy(vehicle);
        double peakElastic = 0;
        for (int step = 0; step < 500; step++) {
            if (step == 130) vehicle.powertrain.requestShiftUp();
            if (step == 280) vehicle.powertrain.setControls(0, .8f);
            if (step == 320) vehicle.powertrain.setControls(0, .2f);
            if (step == 400) vehicle.powertrain.requestShiftDown();
            vehicle.powertrain.solve(dt);
            LsdPowertrainRuntimeTest.integrate(vehicle, dt);
            double next = energy(vehicle);
            peakElastic = Math.max(peakElastic, vehicle.powertrain.dualClutchElasticEnergy(0));
            assertTrue(next <= previous + .003, "energy grew at step " + step + ": " + previous + " -> " + next);
            previous = next;
            SplitPowertrainRuntimeTest.clearForces(vehicle);
        }
        assertTrue(peakElastic > 0, "exercise actual spring memory rather than only capacity saturation");
    }

    @Test
    void raisingEngagementWithStoredTwistAndStationaryEndpointsDoesNotInjectSpringEnergy() {
        var vehicle = rig(dual(CenterPowertrainTest.devices(CenterPowertrainTest.parameters(0, 0, 1, .3), false, 1, 1)));
        drive(vehicle, false);
        vehicle.powertrain.engineState(0).angularVelocity = 1;
        vehicle.powertrain.solve(.05f); // Establish unsaturated elastic memory, finish initial engagement.
        assertTrue(vehicle.powertrain.dualClutchElasticEnergy(0) > 0);
        SplitPowertrainRuntimeTest.clearForces(vehicle);
        vehicle.powertrain.engineState(0).angularVelocity = 0;
        for (int wheel = 0; wheel < 4; wheel++) CenterPowertrainTest.speed(vehicle, wheel, 0);
        vehicle.powertrain.setControls(0, .9f);
        vehicle.powertrain.solve(.0005f); // Lower stiffness while retaining nonzero twist.
        SplitPowertrainRuntimeTest.clearForces(vehicle);
        vehicle.powertrain.engineState(0).angularVelocity = 0;
        for (int wheel = 0; wheel < 4; wheel++) CenterPowertrainTest.speed(vehicle, wheel, 0);
        double before = energy(vehicle);
        assertTrue(before > 1e-7);
        vehicle.powertrain.setControls(0, .8f); // Double engagement and effective stiffness.
        float dt = 1e-8f; // Isolate coefficient-change work from genuine endpoint work.
        vehicle.powertrain.solve(dt);
        LsdPowertrainRuntimeTest.integrate(vehicle, dt);
        assertTrue(energy(vehicle) <= before + 1e-9,
                "clutch actuator must not create energy by increasing stiffness at fixed twist");
    }
}
