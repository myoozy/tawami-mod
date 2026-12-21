/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.assets.jbeam.powertrain.BaselinePowertrainParser;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import org.junit.jupiter.api.Test;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

/** Synthetic drive tests assert mechanics and event behavior, with no upstream fixtures. */
class BaselinePowertrainRuntimeTest {
    private static final float DT = .0005f;
    private static SoftBodyVehicle rig() {
        return rig(null);
    }
    private static SoftBodyVehicle rig(Double starterTorque) {
        SoftBodyVehicle v = wheelRig();
        return combustionRig(v, starterTorque);
    }

    private static SoftBodyVehicle wheelRig() {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        v.nodes.count = 12;
        v.wheels.count = 2;
        for (int wheel = 0; wheel < 2; wheel++) {
            int base = wheel * 6;
            for (int i = 0; i < 6; i++) v.nodes.mass[base + i] = 1;
            v.nodes.posX[base + 1] = 1;
            for (int i = 2; i < 6; i++) v.nodes.posX[base + i] = .5f;
            v.nodes.posY[base + 2] = 1; v.nodes.posY[base + 3] = -1;
            v.nodes.posZ[base + 4] = 1; v.nodes.posZ[base + 5] = -1;
            v.wheels.name[wheel] = "W" + wheel;
            v.wheels.nameToIndex.put("W" + wheel, wheel);
            v.wheels.node1[wheel] = base; v.wheels.node2[wheel] = base + 1;
            v.wheels.wheelDir[wheel] = 1; v.wheels.numRays[wheel] = 2;
            int ring = wheel * me.mzy.tawami.simulation.physics.WheelContainer.MAX_RAYS;
            v.wheels.hubInnerNodes[ring] = base + 2; v.wheels.hubOuterNodes[ring] = base + 3;
            v.wheels.hubInnerNodes[ring + 1] = base + 4; v.wheels.hubOuterNodes[ring + 1] = base + 5;
        }
        return v;
    }

    private static SoftBodyVehicle motorRig(Map<String,Object> controller) {
        SoftBodyVehicle v = wheelRig();
        var system = v.powertrain;
        Map<String,Object> part = Map.of("powertrain", List.of(
                List.of("type","name","inputName","inputIndex"),
                List.of("electricMotor","motor","dummy",0),
                List.of("differential","diff","motor",1),
                List.of("shaft","left","diff",1,Map.of("connectedWheel","W0")),
                List.of("shaft","right","diff",2,Map.of("connectedWheel","W1"))),
                "motor",Map.of("inertia",1,"maxRPM",6000,"torque",List.of(List.of(0,100),List.of(6000,40))),
                "diff",Map.of("gearRatio",3,"differentialType","open"));
        system.addSpecs(BaselinePowertrainParser.parsePart(part,Map.of()));
        system.setVehicleController(controller);
        system.finalizeSetup();
        assertEquals(1,system.driveCount(),system.diagnostic());
        return v;
    }

    @Test void regenOpposesRotationAndBrakeAddsToLiftOff() {
        for (int sign : new int[]{1, -1}) {
            var v = motorRig(Map.of());
            var system = v.powertrain;
            var rotor = system.engineState(0);
            rotor.angularVelocity = sign * 100 * Math.PI;
            system.solve(DT);
            assertEquals(0, rotor.combustionTorque);
            system.requestShiftUp();
            system.solve(DT);
            assertEquals(-sign * 14, rotor.combustionTorque, 1e-5);
            v.electrics.set(ElectricSignals.BRAKE_INPUT, 1);
            rotor.angularVelocity = sign * 100 * Math.PI;
            system.solve(DT, v.electrics.snapshot());
            assertEquals(-sign * 35, rotor.combustionTorque, 1e-5);
        }
    }

    @Test void regenCanBeDisabledAndDoesNotReverseSlowRotor() {
        var v = motorRig(Map.of("defaultRegen", 0, "brakeRegenCoef", 0));
        v.powertrain.requestShiftUp();
        v.electrics.set(ElectricSignals.BRAKE_INPUT, 1);
        v.powertrain.engineState(0).angularVelocity = 100;
        v.powertrain.solve(DT, v.electrics.snapshot());
        assertEquals(0, v.powertrain.engineState(0).combustionTorque);

        var p = NaturallyAspiratedEngineSolver.Parameters.motor(.001, 6000, 0, 0,
                new double[]{0,6000}, new double[]{100,100});
        var state = new NaturallyAspiratedEngineSolver.State();
        state.angularVelocity = .01;
        NaturallyAspiratedEngineSolver.advanceMotor(
                NaturallyAspiratedEngineSolver.prepare(state,p,DT,0,false,0), 1);
        assertEquals(0, state.angularVelocity, 1e-12);
    }

    @Test void electricDriveStartsFromRestAndReversesWithoutStarterOrClutchPedal() {
        for (int direction : new int[]{1, -1}) {
            SoftBodyVehicle v = motorRig(Map.of());
            var system = v.powertrain;
            system.setControls(1,1,true);
            system.solve(DT);
            assertEquals(0,system.debugEngineRPM());
            if (direction > 0) system.requestShiftUp();
            else system.requestShiftDown();
            system.setControls(1,1,false);
            system.solve(DT);
            assertEquals(100 * DT,system.engineState(0).angularVelocity,1e-7);
            system.solve(DT);
            assertTrue(direction * wheelMoment(v,0) > 0);
            assertEquals(wheelMoment(v,0),wheelMoment(v,1),1e-5);
            system.engineState(0).angularVelocity = 100 * Math.PI;
            system.solve(DT);
            assertEquals(70,system.engineState(0).combustionTorque,1e-6);
            system.engineState(0).angularVelocity = 201 * Math.PI;
            system.solve(DT);
            assertEquals(0,system.engineState(0).combustionTorque);
            system.reset();
            assertEquals(0,system.engineState(0).angularVelocity);
        }
    }

    private static SoftBodyVehicle combustionRig(SoftBodyVehicle v, Double starterTorque) {
        Map<String,Object> engineParameters = new java.util.LinkedHashMap<>(Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100));
        if (starterTorque != null) engineParameters.put("starterTorque",starterTorque);
        Map<String,Object> part = Map.of("powertrain", List.of(
                List.of("type","name","inputName","inputIndex"),
                List.of("combustionEngine","engine","dummy",0),
                List.of("frictionClutch","clutch","engine",1),
                List.of("manualGearbox","box","clutch",1),
                List.of("differential","diff","box",1),
                List.of("shaft","left","diff",1,Map.of("connectedWheel","W0")),
                List.of("shaft","right","diff",2,Map.of("connectedWheel","W1"))),
                "engine",engineParameters,
                "clutch",Map.of("clutchTorque",200),
                "box",Map.of("gearRatios",List.of(-2,0,2,1)),
                "diff",Map.of("gearRatio",3,"differentialType","open"));
        v.powertrain.addSpecs(BaselinePowertrainParser.parsePart(part,Map.of()));
        v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.diagnostic());
        return v;
    }
    private static double wheelMoment(SoftBodyVehicle v,int wheel) {
        double moment = 0;
        for (int i = wheel * 6 + 2; i < wheel * 6 + 6; i++)
            moment += v.nodes.posY[i] * v.nodes.forceZ[i] - v.nodes.posZ[i] * v.nodes.forceY[i];
        return moment;
    }
    @Test void openDifferentialDeliversEqualTorqueAndRatioMultipliesIt() {
        SoftBodyVehicle v = rig(); v.powertrain.requestShiftUp();
        assertEquals(3,v.powertrain.debugFinalDriveRatio());
        v.powertrain.engineState(0).angularVelocity = 100;
        v.powertrain.solve(DT);
        double expected = v.powertrain.debugClutchTorque() * 2 * 3 / 2;
        assertTrue(expected > 0);
        assertEquals(expected,wheelMoment(v,0),1e-3);
        assertEquals(expected,wheelMoment(v,1),1e-3);
    }
    @Test void omittedStarterSizingRestartsTheEngine() {
        SoftBodyVehicle v = rig();
        v.powertrain.engineState(0).angularVelocity = 0;
        v.powertrain.engineState(0).running = false;
        v.powertrain.setControls(0,1,true);
        for (int i = 0; i < 4000; i++) v.powertrain.solve(DT);
        assertTrue(v.powertrain.engineState(0).running);
        assertTrue(v.powertrain.debugEngineRPM() > 700);
    }
    @Test void explicitZeroStarterTorqueRemainsAnIntentionalDisabledMotor() {
        SoftBodyVehicle v = rig(0.0);
        v.powertrain.engineState(0).angularVelocity = 0;
        v.powertrain.engineState(0).running = false;
        v.powertrain.setControls(0,1,true);
        for (int i = 0; i < 4000; i++) v.powertrain.solve(DT);
        assertFalse(v.powertrain.engineState(0).running);
        assertEquals(0,v.powertrain.debugEngineRPM());
    }
    @Test void neutralAndDisengagedClutchApplyNoWheelTorque() {
        SoftBodyVehicle v = rig(); v.powertrain.setControls(1,0); v.powertrain.solve(DT);
        assertEquals(0,wheelMoment(v,0)); assertEquals(0,v.powertrain.debugClutchTorque());
        v.powertrain.requestShiftUp(); v.powertrain.setControls(1,1); v.powertrain.solve(DT);
        assertEquals(0,wheelMoment(v,1)); assertEquals(0,v.powertrain.debugClutchTorque());
        assertTrue(v.powertrain.debugEngineRPM() > 800);
    }
    @Test void reverseUsesSignedRatioWithoutReversingCombustion() {
        SoftBodyVehicle v = rig(); v.powertrain.requestShiftDown(); v.powertrain.solve(DT);
        assertTrue(v.powertrain.debugClutchTorque() > 0);
        assertTrue(wheelMoment(v,0) < 0); assertTrue(v.powertrain.debugEngineRPM() > 0);
        assertEquals("R",v.powertrain.debugCurrentGearName());
    }
    @Test void accumulatedShiftEventsAreConsumedOnceAndResetDoesNotReplayThem() {
        SoftBodyVehicle v = rig(); v.electrics.set(ElectricSignals.SHIFT_UP_EVENT,1);
        var snapshot = v.electrics.snapshot();
        v.powertrain.solve(DT,snapshot); assertEquals(2,v.powertrain.debugActiveRatio());
        v.powertrain.solve(DT,snapshot); assertEquals(2,v.powertrain.debugActiveRatio());
        v.electrics.set(ElectricSignals.SHIFT_UP_EVENT,2); v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals(1,v.powertrain.debugActiveRatio());
        v.powertrain.reset(); v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals(0,v.powertrain.debugActiveRatio());
    }
    @Test void driverSportHoldsABurnoutWithoutRefNodesAndResumesOnGrip() {
        SoftBodyVehicle v = rig();
        v.powertrain.requestShiftUp();
        v.electrics.set(ElectricSignals.DRIVER_SHIFT_CONTROL, 1);
        v.electrics.set(ElectricSignals.SHIFT_MODE, 1);
        for (int wheel = 0; wheel < v.wheels.count; wheel++) v.wheels.tireRadius[wheel] = 1;
        setRollingMotion(v, 100, 0);
        v.powertrain.solve(DT, v.electrics.snapshot());
        assertEquals("S · Hold", v.powertrain.drivingShiftDisplay());
        assertEquals("1", v.powertrain.debugCurrentGearName());

        setRollingMotion(v, 100, 100);
        v.electrics.set(ElectricSignals.THROTTLE_INPUT, .2);
        var inputs = v.electrics.snapshot();
        for (int i = 0; i < 1600; i++) {
            java.util.Arrays.fill(v.nodes.forceX, 0);
            java.util.Arrays.fill(v.nodes.forceY, 0);
            java.util.Arrays.fill(v.nodes.forceZ, 0);
            v.powertrain.solve(DT, inputs);
        }
        assertEquals("S", v.powertrain.drivingShiftDisplay());
        assertEquals("2", v.powertrain.debugCurrentGearName());
    }

    private static void setRollingMotion(SoftBodyVehicle v, float wheelOmega, float groundSpeed) {
        for (int i = 0; i < v.nodes.count; i++) {
            v.nodes.velY[i] = -wheelOmega * v.nodes.posZ[i];
            v.nodes.velZ[i] = groundSpeed + wheelOmega * v.nodes.posY[i];
        }
        v.sampleMotion(DT);
    }

    @Test void wheelBackdriveTransfersPowerIntoEngine() {
        SoftBodyVehicle v = rig(); v.powertrain.requestShiftUp();
        for (int wheel = 0; wheel < 2; wheel++) for (int i = wheel * 6 + 2; i < wheel * 6 + 6; i++) {
            v.nodes.velY[i] = -v.nodes.posZ[i] * 100;
            v.nodes.velZ[i] = v.nodes.posY[i] * 100;
        }
        double before = v.powertrain.engineState(0).angularVelocity;
        v.powertrain.solve(DT);
        assertTrue(v.powertrain.debugClutchTorque() < 0);
        assertTrue(v.powertrain.engineState(0).angularVelocity > before);
        assertTrue(wheelMoment(v,0) < 0);
    }
    @Test void invalidTimeDoesNotConsumeInputsOrMutateShaft() {
        SoftBodyVehicle v = rig(); double before = v.powertrain.engineState(0).angularVelocity;
        v.electrics.set(ElectricSignals.SHIFT_UP_EVENT,1);
        v.powertrain.solve(Float.NaN,v.electrics.snapshot());
        assertEquals(before,v.powertrain.engineState(0).angularVelocity);
        v.powertrain.solve(DT,v.electrics.snapshot()); assertEquals(2,v.powertrain.debugActiveRatio());
    }
    @Test void manualSelectionIsBoundedAndResetReturnsNeutral() {
        ManualGearboxSolver box = new ManualGearboxSolver(new double[]{-3,0,3,2});
        box.shift(Long.MAX_VALUE); assertEquals(2,box.ratio());
        box.shift(Long.MIN_VALUE); assertEquals(-3,box.ratio());
        box.reset(); assertEquals(0,box.ratio());
    }
}
