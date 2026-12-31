// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic multi-axle (6x6 / 8x8), multiShaft, and nested splitShaft tree verification. */
class GeneralTreePowertrainTest {
    private static final float DT = 0.0005f;
    private static final Map<String, Object> ENGINE = Map.of(
            "inertia", 0.5, "idleRPM", 800, "maxRPM", 5000, "torque", 300);
    private static final Map<String, Object> GEARS = Map.of("gearRatios", List.of(-3, 0, 3));

    private static SoftBodyVehicle bodyWithWheels(int wheelCount) {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        v.nodes.count = wheelCount * 13;
        v.wheels.count = wheelCount;
        for (int w = 0; w < wheelCount; w++) {
            int b = w * 13;
            node(v, b, "s" + w + "a", 0, w * 4 + 2, 0, 300);
            node(v, b + 1, "s" + w + "b", 1, w * 4 + 2, 0, 300);
            node(v, b + 2, "s" + w + "c", 0, w * 4 + 3, 0, 300);
            node(v, b + 3, "ax" + w + "a", 0, w * 4, 0, 1);
            node(v, b + 4, "ax" + w + "b", 1, w * 4, 0, 1);
            for (int i = 0; i < 4; i++) {
                float y = i == 0 ? 1 : i == 1 ? -1 : 0;
                float z = i == 2 ? 1 : i == 3 ? -1 : 0;
                node(v, b + 5 + i, "h" + w + i, .5f, w * 4 + y, z, 1.5f);
                node(v, b + 9 + i, "t" + w + i, .5f, w * 4 + 2 * y, 2 * z, 10f);
            }
            v.wheels.name[w] = "W" + w;
            v.wheels.nameToIndex.put("W" + w, w);
            v.wheels.node1[w] = b + 3;
            v.wheels.node2[w] = b + 4;
            v.wheels.numRays[w] = 2;
            v.wheels.wheelDir[w] = 1;
            v.wheels.tireRadius[w] = 2;
            int ring = w * WheelContainer.MAX_RAYS;
            v.wheels.hubInnerNodes[ring] = b + 5;
            v.wheels.hubOuterNodes[ring] = b + 6;
            v.wheels.hubInnerNodes[ring + 1] = b + 7;
            v.wheels.hubOuterNodes[ring + 1] = b + 8;
            v.wheels.tireInnerNodes[ring] = b + 9;
            v.wheels.tireOuterNodes[ring] = b + 10;
            v.wheels.tireInnerNodes[ring + 1] = b + 11;
            v.wheels.tireOuterNodes[ring + 1] = b + 12;
            v.wheels.setReactionNodes(w, b, b + 1, b + 2);
        }
        return v;
    }

    private static void node(SoftBodyVehicle v, int i, String name, float x, float y, float z, float mass) {
        v.nodes.nameToIndex.put(name, i);
        v.nodes.mass[i] = mass;
        v.nodes.posX[i] = x;
        v.nodes.posY[i] = y;
        v.nodes.posZ[i] = z;
    }

    private static void setWheelSpeed(SoftBodyVehicle v, int wheel, double omega) {
        LsdPowertrainRuntimeTest.speed(v, wheel, omega);
    }

    private static double wheelEnergy(SoftBodyVehicle v, int wheelCount) {
        double e = 0;
        for (int w = 0; w < wheelCount; w++) {
            double j = v.wheels.getDriveRotationalInertia(w);
            double om = v.wheels.predictDriveAngularVelocity(w, 0);
            e += 0.5 * j * om * om;
        }
        return e;
    }

    private static void integrateNodes(SoftBodyVehicle v) {
        for (int i = 0; i < v.nodes.count; i++) {
            if (v.nodes.mass[i] > 0) {
                float scale = DT / v.nodes.mass[i];
                v.nodes.velX[i] += v.nodes.forceX[i] * scale;
                v.nodes.velY[i] += v.nodes.forceY[i] * scale;
                v.nodes.velZ[i] += v.nodes.forceZ[i] * scale;
            }
        }
        Arrays.fill(v.nodes.forceX, 0);
        Arrays.fill(v.nodes.forceY, 0);
        Arrays.fill(v.nodes.forceZ, 0);
    }

    static SoftBodyVehicle eightByEightAllocationRig() {
        SoftBodyVehicle v = bodyWithWheels(8);
        List<Device> devices = new ArrayList<>();
        devices.add(new Device("combustionEngine", "engine", "dummy", 0, ENGINE));
        devices.add(new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 500)));
        devices.add(new Device("manualGearbox", "gearbox", "clutch", 1, GEARS));
        devices.add(new Device("differential", "center", "gearbox", 1, Map.of("diffType", "locked", "lockTorque", 600)));
        devices.add(new Device("differential", "frontPair", "center", 1, Map.of("diffType", "locked", "lockTorque", 500)));
        devices.add(new Device("differential", "rearPair", "center", 2, Map.of("diffType", "locked", "lockTorque", 500)));
        devices.add(new Device("differential", "axle0", "frontPair", 1, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        devices.add(new Device("differential", "axle1", "frontPair", 2, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        devices.add(new Device("differential", "axle2", "rearPair", 1, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        devices.add(new Device("differential", "axle3", "rearPair", 2, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        for (int a = 0; a < 4; a++) {
            devices.add(new Device("shaft", "w" + (a * 2), "axle" + a, 1, Map.of("wheelName", "W" + (a * 2))));
            devices.add(new Device("shaft", "w" + (a * 2 + 1), "axle" + a, 2, Map.of("wheelName", "W" + (a * 2 + 1))));
        }
        v.powertrain.addSpecs(devices);
        v.powertrain.finalizeSetup();
        return v;
    }

    @Test void eightByEightWithSevenDryLocksCompilesAndRunsPassivelyThroughPgs() {
        SoftBodyVehicle v = bodyWithWheels(8);
        List<Device> devices = new ArrayList<>();
        devices.add(new Device("combustionEngine", "engine", "dummy", 0, ENGINE));
        devices.add(new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 500)));
        devices.add(new Device("manualGearbox", "gearbox", "clutch", 1, GEARS));
        devices.add(new Device("differential", "center", "gearbox", 1, Map.of("diffType", "locked", "lockTorque", 600)));
        devices.add(new Device("differential", "frontPair", "center", 1, Map.of("diffType", "locked", "lockTorque", 500)));
        devices.add(new Device("differential", "rearPair", "center", 2, Map.of("diffType", "locked", "lockTorque", 500)));
        devices.add(new Device("differential", "axle0", "frontPair", 1, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        devices.add(new Device("differential", "axle1", "frontPair", 2, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        devices.add(new Device("differential", "axle2", "rearPair", 1, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        devices.add(new Device("differential", "axle3", "rearPair", 2, Map.of("diffType", "locked", "lockTorque", 400, "gearRatio", 2)));
        for (int a = 0; a < 4; a++) {
            devices.add(new Device("shaft", "w" + (a * 2), "axle" + a, 1, Map.of("wheelName", "W" + (a * 2))));
            devices.add(new Device("shaft", "w" + (a * 2 + 1), "axle" + a, 2, Map.of("wheelName", "W" + (a * 2 + 1))));
        }

        v.powertrain.addSpecs(devices);
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount(), v.powertrain.configurationDiagnostics().toString());
        assertEquals(7, v.powertrain.differentialLockCount(0));

        // Passive spin-down test with unequal wheel speeds (8 channels: 1 clutch + 7 locks -> PGS).
        v.powertrain.selectGear(0, 2);
        v.powertrain.setEngineTorqueFactor(0, 0);
        v.powertrain.engineState(0).angularVelocity = 150;
        double[] speeds = {30, 10, 25, 5, 20, -5, 15, -10};
        for (int w = 0; w < 8; w++) setWheelSpeed(v, w, speeds[w]);
        double energyBefore = wheelEnergy(v, 8) + 0.5 * 0.5 * 150 * 150;

        for (int step = 0; step < 600; step++) {
            v.powertrain.solve(DT);
            integrateNodes(v);
        }
        double omega = v.powertrain.engineState(0).angularVelocity;
        double energyAfter = wheelEnergy(v, 8) + 0.5 * 0.5 * omega * omega;
        assertTrue(Double.isFinite(omega));
        assertTrue(energyAfter <= energyBefore + 1e-3, "8x8 coupled solve must remain passive");
        // Verify all 7 locks synchronized the 8 driven hubs to the exact chassis-recoil equilibrium
        // (40 * J_hub / (J_hub + J_support) = 40 * 6 / 156 ~= 1.5385 rad/s).
        double spreadAfter = 0;
        double hub0 = v.wheels.predictDriveAngularVelocity(0, 0);
        for (int w = 1; w < 8; w++) {
            spreadAfter = Math.max(spreadAfter, Math.abs(v.wheels.predictDriveAngularVelocity(w, 0) - hub0));
        }
        assertEquals(40.0 * 6.0 / 156.0, spreadAfter, 0.05,
                "Locked 8x8 hubs should reach exact angular-momentum equilibrium");
    }

    @Test void sixBySixMultiShaftWithThreeLsdAxlesDistributesTorqueEvenly() {
        SoftBodyVehicle v = bodyWithWheels(6);
        List<Device> devices = new ArrayList<>();
        devices.add(new Device("combustionEngine", "engine", "dummy", 0, ENGINE));
        devices.add(new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 400)));
        devices.add(new Device("manualGearbox", "gearbox", "clutch", 1, GEARS));
        devices.add(new Device("multiShaft", "splitter", "gearbox", 1, Map.of("gearRatio", 1.5, "numberOfOutputPorts", 3)));
        for (int a = 0; a < 3; a++) {
            devices.add(new Device("differential", "axle" + a, "splitter", a + 1,
                    Map.of("diffType", "lsd", "lsdPreload", 20, "lsdLockCoef", 0.25, "gearRatio", 2)));
            devices.add(new Device("shaft", "w" + (a * 2), "axle" + a, 1, Map.of("wheelName", "W" + (a * 2))));
            devices.add(new Device("shaft", "w" + (a * 2 + 1), "axle" + a, 2, Map.of("wheelName", "W" + (a * 2 + 1))));
        }

        var build = BaselinePowertrainCompiler.compile(devices, v.wheels);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertEquals(6, build.drives().getFirst().wheels().size());
        for (var wl : build.drives().getFirst().wheels()) {
            assertEquals(1.0 / 6.0, wl.share(), 1e-12);
            assertEquals(3.0, wl.ratio(), 1e-12);
        }

        v.powertrain.addSpecs(devices);
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount());
        v.powertrain.selectGear(0, 2);
        v.powertrain.setControls(1f, 0f);
        v.powertrain.engineState(0).running = true;
        v.powertrain.engineState(0).angularVelocity = 200;

        for (int step = 0; step < 30; step++) {
            v.powertrain.solve(DT);
            integrateNodes(v);
        }
        double w0 = v.wheels.getAngularVelocity(0);
        assertTrue(w0 > 0.1, "Wheels should accelerate forward");
        for (int w = 1; w < 6; w++) {
            assertEquals(w0, v.wheels.getAngularVelocity(w), 1e-4, "Symmetric 6x6 multiShaft should accelerate all 6 wheels equally");
        }
    }

    @Test void sixBySixTorqueConverterWithFiveDryLocksRunsThroughFluidPgsNetwork() {
        SoftBodyVehicle v = bodyWithWheels(6);
        List<Device> devices = new ArrayList<>();
        devices.add(new Device("combustionEngine", "engine", "dummy", 0, ENGINE));
        devices.add(new Device("torqueConverter", "converter", "engine", 1,
                Map.of("converterDiameter", 0.32, "stallTorqueRatio", 2.0, "lockupClutchTorque", 400)));
        devices.add(new Device("automaticGearbox", "gearbox", "converter", 1, GEARS));
        devices.add(new Device("differential", "transfer", "gearbox", 1, Map.of("diffType", "locked", "lockTorque", 200)));
        devices.add(new Device("differential", "frontAxle", "transfer", 1, Map.of("diffType", "locked", "lockTorque", 100, "gearRatio", 2)));
        devices.add(new Device("differential", "tandem", "transfer", 2, Map.of("diffType", "locked", "lockTorque", 150)));
        devices.add(new Device("differential", "midAxle", "tandem", 1, Map.of("diffType", "locked", "lockTorque", 100, "gearRatio", 2)));
        devices.add(new Device("differential", "rearAxle", "tandem", 2, Map.of("diffType", "locked", "lockTorque", 100, "gearRatio", 2)));
        devices.add(new Device("shaft", "w0", "frontAxle", 1, Map.of("wheelName", "W0")));
        devices.add(new Device("shaft", "w1", "frontAxle", 2, Map.of("wheelName", "W1")));
        devices.add(new Device("shaft", "w2", "midAxle", 1, Map.of("wheelName", "W2")));
        devices.add(new Device("shaft", "w3", "midAxle", 2, Map.of("wheelName", "W3")));
        devices.add(new Device("shaft", "w4", "rearAxle", 1, Map.of("wheelName", "W4")));
        devices.add(new Device("shaft", "w5", "rearAxle", 2, Map.of("wheelName", "W5")));

        v.powertrain.addSpecs(devices);
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount(), v.powertrain.configurationDiagnostics().toString());
        assertEquals(5, v.powertrain.differentialLockCount(0));

        v.powertrain.selectGear(0, 2);
        v.powertrain.setConverterLockup(0, 0.5);
        v.powertrain.setEngineTorqueFactor(0, 0);
        v.powertrain.engineState(0).angularVelocity = 200;
        for (int w = 0; w < 6; w++) setWheelSpeed(v, w, 5 + w * 4);
        double energyBefore = wheelEnergy(v, 6) + 0.5 * 0.5 * 200 * 200;

        for (int step = 0; step < 30; step++) {
            v.powertrain.solve(DT);
            integrateNodes(v);
        }
        double omega = v.powertrain.engineState(0).angularVelocity;
        double energyAfter = wheelEnergy(v, 6) + 0.5 * 0.5 * omega * omega;
        assertTrue(v.powertrain.converterTurbineTorque(0) > 0);
        assertTrue(energyAfter <= energyBefore + 1e-2, "Hydraulic 6x6 dry-lock network must remain passive");
    }

    @Test void nestedSplitShaftRoutesPrimaryPathAndSecondarySplitsCleanly() {
        SoftBodyVehicle v = bodyWithWheels(6);
        List<Device> devices = new ArrayList<>();
        devices.add(new Device("combustionEngine", "engine", "dummy", 0, ENGINE));
        devices.add(new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 400)));
        devices.add(new Device("manualGearbox", "gearbox", "clutch", 1, GEARS));
        devices.add(new Device("splitShaft", "transfer", "gearbox", 1,
                Map.of("splitType", "locked", "lockTorque", 200, "primaryOutputID", 1, "defaultClutchRatio", 0)));
        devices.add(new Device("differential", "frontAxle", "transfer", 1, Map.of("diffType", "open", "gearRatio", 2)));
        devices.add(new Device("splitShaft", "rearSplit", "transfer", 2,
                Map.of("splitType", "locked", "lockTorque", 150, "primaryOutputID", 1, "defaultClutchRatio", 0)));
        devices.add(new Device("differential", "midAxle", "rearSplit", 1, Map.of("diffType", "open", "gearRatio", 2)));
        devices.add(new Device("differential", "rearAxle", "rearSplit", 2, Map.of("diffType", "open", "gearRatio", 2)));
        devices.add(new Device("shaft", "w0", "frontAxle", 1, Map.of("wheelName", "W0")));
        devices.add(new Device("shaft", "w1", "frontAxle", 2, Map.of("wheelName", "W1")));
        devices.add(new Device("shaft", "w2", "midAxle", 1, Map.of("wheelName", "W2")));
        devices.add(new Device("shaft", "w3", "midAxle", 2, Map.of("wheelName", "W3")));
        devices.add(new Device("shaft", "w4", "rearAxle", 1, Map.of("wheelName", "W4")));
        devices.add(new Device("shaft", "w5", "rearAxle", 2, Map.of("wheelName", "W5")));

        v.powertrain.addSpecs(devices);
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount(), v.powertrain.configurationDiagnostics().toString());
        assertTrue(v.powertrain.hasSplitClutch(0));

        // With splitCommand = 0, only primary axle (W0, W1) should accelerate.
        v.powertrain.selectGear(0, 2);
        v.powertrain.setControls(1f, 0f);
        v.powertrain.engineState(0).running = true;
        v.powertrain.engineState(0).angularVelocity = 150;
        for (int step = 0; step < 20; step++) {
            v.powertrain.solve(DT);
            integrateNodes(v);
        }
        assertTrue(v.wheels.getAngularVelocity(0) > 0.1);
        assertEquals(0, v.wheels.getAngularVelocity(2), 1e-6);
        assertEquals(0, v.wheels.getAngularVelocity(4), 1e-6);

        // Engage split clutches -> secondary axles also accelerate.
        v.powertrain.setSplitClutchRatio(0, 1.0);
        for (int step = 0; step < 30; step++) {
            v.powertrain.solve(DT);
            integrateNodes(v);
        }
        assertTrue(v.wheels.getAngularVelocity(2) > 0.1);
        assertTrue(v.wheels.getAngularVelocity(4) > 0.1);
    }
}
