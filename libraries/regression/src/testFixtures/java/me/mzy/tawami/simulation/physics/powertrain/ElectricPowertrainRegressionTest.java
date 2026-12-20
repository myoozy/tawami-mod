/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.assets.jbeam.powertrain.PowertrainInputAssembler;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Synthetic electric-drive tests: no upstream assets required. */
class ElectricPowertrainRegressionTest {
    private static final float DT = 0.005f;
    private static final double CAPACITY_KWH = 50.0;

    private static SoftBodyVehicle electricRig() {
        SoftBodyVehicle v = new SoftBodyVehicle("ev");
        v.nodes.count = 24;
        v.wheels.count = 4;
        for (int wheel = 0; wheel < 4; wheel++) {
            int base = wheel * 6;
            for (int i = 0; i < 6; i++) v.nodes.mass[base + i] = 10;
            v.nodes.posX[base + 1] = 0.2f;
            for (int i = 2; i < 6; i++) v.nodes.posX[base + i] = 0.1f;
            v.nodes.posY[base + 2] = 0.35f; v.nodes.posY[base + 3] = -0.35f;
            v.nodes.posZ[base + 4] = 0.35f; v.nodes.posZ[base + 5] = -0.35f;
            v.wheels.name[wheel] = "W" + wheel;
            v.wheels.nameToIndex.put("W" + wheel, wheel);
            v.wheels.node1[wheel] = base; v.wheels.node2[wheel] = base + 1;
            v.wheels.wheelDir[wheel] = 1; v.wheels.numRays[wheel] = 1;
            v.wheels.tireRadius[wheel] = 0.35f;
            int ring = wheel * me.mzy.tawami.simulation.physics.WheelContainer.MAX_RAYS;
            v.wheels.hubInnerNodes[ring] = base + 2; v.wheels.hubOuterNodes[ring] = base + 3;
        }

        List<Object> powertrain = List.of(
                List.of("type", "name", "inputName", "inputIndex"),
                List.of("electricMotor", "motor", "dummy", 0),
                List.of("differential", "diff", "motor", 1, Map.of("diffType", "open")),
                List.of("shaft", "axleL", "diff", 1),
                List.of("shaft", "axleR", "diff", 2),
                List.of("shaft", "spindleL", "axleL", 1, Map.of("connectedWheel", "W2")),
                List.of("shaft", "spindleR", "axleR", 1, Map.of("connectedWheel", "W3")));
        Map<String, Object> motor = Map.of(
                "torque", List.of(
                        List.of("rpm", "torque"),
                        List.of(0, 400), List.of(8000, 400), List.of(20000, 100)),
                "maxRPM", 20000,
                "inertia", 0.05,
                "friction", 1.0,
                "dynamicFriction", 0.0002,
                "maxRegenTorque", 100,
                "maxRegenPower", 150,
                "energyStorage", "pack",
                "electricalEfficiency", 2.35);
        Map<String, Object> motorPart = Map.of(
                "powertrain", powertrain,
                "motor", motor,
                "diff", Map.of("gearRatio", 7.6));

        List<Object> storage = List.of(
                List.of("type", "name"),
                List.of("electricBattery", "pack"));
        Map<String, Object> batteryPart = Map.of(
                "energyStorage", storage,
                "pack", Map.of(
                        "energyType", "electricEnergy",
                        "batteryCapacity", CAPACITY_KWH,
                        "startingCapacity", CAPACITY_KWH));

        List<BaselinePowertrainConfig.Device> devices =
                PowertrainInputAssembler.assemble(List.of(motorPart, batteryPart), Map.of());
        v.powertrain.addSetup(devices, Map.of(), Map.of());
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount(), v.powertrain.diagnostic());
        assertTrue(v.powertrain.isElectricDrive());
        return v;
    }

    private static double wheelMoment(SoftBodyVehicle v, int wheel) {
        double moment = 0;
        int base = wheel * 6;
        for (int i = base + 2; i < base + 6; i++) {
            moment += v.nodes.posY[i] * v.nodes.forceZ[i] - v.nodes.posZ[i] * v.nodes.forceY[i];
        }
        return moment;
    }

    private static void integrateWheelForces(SoftBodyVehicle v, float dt) {
        for (int i = 0; i < v.nodes.count; i++) {
            float mass = v.nodes.mass[i];
            if (mass > 0) {
                v.nodes.velX[i] += dt * v.nodes.forceX[i] / mass;
                v.nodes.velY[i] += dt * v.nodes.forceY[i] / mass;
                v.nodes.velZ[i] += dt * v.nodes.forceZ[i] / mass;
            }
            v.nodes.forceX[i] = v.nodes.forceY[i] = v.nodes.forceZ[i] = 0f;
        }
    }

    private static void step(SoftBodyVehicle v, int steps, double throttle, double brake) {
        v.electrics.set(ElectricSignals.THROTTLE_INPUT, throttle);
        v.electrics.set(ElectricSignals.BRAKE_INPUT, brake);
        v.electrics.set(ElectricSignals.CLUTCH_INPUT, 0);
        for (int i = 0; i < steps; i++) {
            var snapshot = v.electrics.snapshot();
            v.powertrain.solve(DT, snapshot);
            if (i < steps - 1) {
                integrateWheelForces(v, DT);
            }
        }
    }

    @Test
    void compilesMotorAndBatteryIntoDriveStartingInD() {
        SoftBodyVehicle v = electricRig();
        assertEquals("D", v.powertrain.debugCurrentGearName());
        assertTrue(v.powertrain.debugRunning());
        assertEquals(CAPACITY_KWH, v.powertrain.debugBatteryCapacityKWh(), 1e-3);
        assertEquals(CAPACITY_KWH, v.powertrain.debugBatteryChargeKWh(), 1e-3);
        assertTrue(v.powertrain.configurationDiagnostics().stream()
                .anyMatch(line -> line.contains("electricalEfficiency")));
    }

    @Test
    void throttleDrivesWheelsAndDischargesBattery() {
        SoftBodyVehicle v = electricRig();
        step(v, 40, 1.0, 0.0);
        assertTrue(v.powertrain.debugElectricMotorTorque() > 0, v.powertrain.configurationDiagnostics().toString());
        assertTrue(wheelMoment(v, 2) > 0);
        assertTrue(wheelMoment(v, 3) > 0);
        assertTrue(v.powertrain.debugBatterySOC() < 1.0f);
        assertTrue(v.powertrain.debugBatteryChargeKWh() < CAPACITY_KWH);
    }

    @Test
    void liftOffAndBrakeRegenerateEnergyWithinPowerLimit() {
        SoftBodyVehicle v = electricRig();
        step(v, 120, 1.0, 0.0);
        float drained = v.powertrain.debugBatteryChargeKWh();
        step(v, 40, 0.0, 0.0);
        assertTrue(v.powertrain.debugElectricMotorTorque() < 0, "coast regen should produce negative motor torque");
        assertTrue(v.powertrain.debugBatteryChargeKWh() > drained, "coast regen should refill battery");
        float coasted = v.powertrain.debugBatteryChargeKWh();
        step(v, 60, 0.0, 1.0);
        assertTrue(v.powertrain.debugElectricMotorTorque() < 0);
        assertTrue(v.powertrain.debugBatteryChargeKWh() > coasted, "brake regen should refill battery");
        assertTrue(v.powertrain.debugElectricMotorTorque() >= -100.01f);
    }

    @Test
    void shiftDownCyclesThroughNeutralIntoReverse() {
        SoftBodyVehicle v = electricRig();
        v.electrics.set(ElectricSignals.SHIFT_DOWN_EVENT, 1);
        v.powertrain.solve(DT, v.electrics.snapshot());
        assertEquals("N", v.powertrain.debugCurrentGearName());
        v.electrics.set(ElectricSignals.SHIFT_DOWN_EVENT, 2);
        v.powertrain.solve(DT, v.electrics.snapshot());
        assertEquals("R", v.powertrain.debugCurrentGearName());
        step(v, 40, 1.0, 0.0);
        assertTrue(wheelMoment(v, 2) < 0, "reverse gear should drive the wheel in the opposite direction");
        assertFalse(v.powertrain.debugCurrentGearName().isEmpty());
    }
}
