// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainCompiler.CompilePolicy;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Verifies explicit, non-silent diagnosed fallbacks vs strict rejection rules. */
class PowertrainFallbackTest {
    private static List<Device> basicManual() {
        return new ArrayList<>(List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 150, "numberOfOutputPorts", 2)),
                new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 250)),
                new Device("manualGearbox", "gearbox", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("differential", "diff", "gearbox", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "left", "diff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "right", "diff", 2, Map.of("wheelName", "W1"))));
    }

    @Test void electricMotorOmittedInertiaFallsBackWithDiagnosticWhileStrictAndInvalidReject() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        List<Device> devices = List.of(
                new Device("electricMotor", "hubMotor", "dummy", 0, Map.of("maxRPM", 10000, "torque", 200)),
                new Device("differential", "diff", "hubMotor", 1, Map.of("gearRatio", 1)),
                new Device("shaft", "l", "diff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "r", "diff", 2, Map.of("wheelName", "W1")));

        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertEquals(1, build.fallbacks().size());
        assertTrue(build.fallbacks().getFirst().contains("omitted electricMotor inertia"));
        assertTrue(build.diagnostics().stream().anyMatch(d -> d.startsWith("[fallback]")));

        // Explicitly invalid inertia (<= 0 or NaN) must still hard-reject even in DIAGNOSED_FALLBACK.
        List<Device> invalid = List.of(
                new Device("electricMotor", "hubMotor", "dummy", 0, Map.of("inertia", -1, "maxRPM", 10000, "torque", 200)),
                new Device("differential", "diff", "hubMotor", 1, Map.of("gearRatio", 1)),
                new Device("shaft", "l", "diff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "r", "diff", 2, Map.of("wheelName", "W1")));
        assertTrue(BaselinePowertrainCompiler.compile(invalid, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());
    }

    @Test void unknownDiffModeAndTerminalAccessoryProduceExplicitFallbacks() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        List<Device> devices = basicManual();
        devices.set(3, new Device("differential", "diff", "gearbox", 1,
                Map.of("gearRatio", 3, "diffType", "futureMode")));
        devices.add(new Device("alternatorAccessory", "alt", "engine", 2, Map.of()));

        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertEquals(2, build.fallbacks().size(), build.fallbacks().toString());
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("futureMode")));
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("alternatorAccessory")));

        // Runtime PowertrainSystem surfaces fallback count and diagnostic clearly.
        SoftBodyVehicle v = SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(devices);
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount());
        assertTrue(v.powertrain.hasFallbacks());
        assertEquals(2, v.powertrain.fallbackCount());
        assertTrue(v.powertrain.diagnostic().contains("2 fallback(s)"));
        v.powertrain.clear();
        assertFalse(v.powertrain.hasFallbacks());
        assertEquals(0, v.powertrain.fallbackCount());
    }

    @Test void hydraulicCentralLsdAndNonlinearMultiCouplingDowngradeInsteadOfBrickingDrive() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        List<Device> hydraulicCenterLsd = List.of(
                new Device("combustionEngine", "engine", "dummy", 0, Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 150)),
                new Device("torqueConverter", "conv", "engine", 1, Map.of()),
                new Device("automaticGearbox", "box", "conv", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("differential", "center", "box", 1, Map.of("diffType", "lsd", "lsdPreload", 20, "lsdLockCoef", 0.2)),
                new Device("differential", "front", "center", 1, Map.of("diffType", "open")),
                new Device("differential", "rear", "center", 2, Map.of("diffType", "open")),
                new Device("shaft", "w0", "front", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "w1", "front", 2, Map.of("wheelName", "W1")),
                new Device("shaft", "w2", "rear", 1, Map.of("wheelName", "W2")),
                new Device("shaft", "w3", "rear", 2, Map.of("wheelName", "W3")));

        assertTrue(BaselinePowertrainCompiler.compile(hydraulicCenterLsd, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(hydraulicCenterLsd, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertEquals(1, build.fallbacks().size());
        assertTrue(build.fallbacks().getFirst().contains("torqueConverter downstream lsd differential downgraded to open"));

        List<Device> nonlinearMulti = new ArrayList<>(hydraulicCenterLsd);
        nonlinearMulti.set(1, new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 250)));
        nonlinearMulti.set(2, new Device("manualGearbox", "box", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))));
        nonlinearMulti.set(3, new Device("differential", "center", "box", 1,
                Map.of("diffType", "viscous", "viscousCoef", 10, "viscousTorque", 50, "viscousExponent", 1.8)));
        nonlinearMulti.set(4, new Device("differential", "front", "center", 1,
                Map.of("diffType", "lsd", "lsdPreload", 10, "lsdLockCoef", 0.2)));

        assertTrue(BaselinePowertrainCompiler.compile(nonlinearMulti, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var linearFallback = BaselinePowertrainCompiler.compile(nonlinearMulti, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, linearFallback.drives().size(), linearFallback.diagnostics().toString());
        assertTrue(linearFallback.fallbacks().stream().anyMatch(s -> s.contains("downgraded to linear (1.0)")));
    }

    @Test void hydrodynamicRetarderAndNonStandardTerminalAccessoriesFallBackWithDiagnostics() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        List<Device> devices = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 150)),
                new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 250)),
                new Device("manualGearbox", "gearbox", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("hydrodynamicRetarder", "retarder", "gearbox", 1, Map.of("maxTorque", 1500)),
                new Device("differential", "diff", "retarder", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "left", "diff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "right", "diff", 2, Map.of("wheelName", "W1")),
                new Device("compressor", "airComp", "engine", 2, Map.of("pumpDisplacement", 0.001)),
                new Device("hydraulicPump", "ptoPump", "gearbox", 2, Map.of()));

        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertEquals(3, build.fallbacks().size(), build.fallbacks().toString());
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("hydrodynamicRetarder downgraded to pass-through shaft")));
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("airComp: terminal compressor accessory")));
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("ptoPump: terminal hydraulicPump accessory")));

        // A non-terminal compressor (on the power path) must still reject even in DIAGNOSED_FALLBACK.
        List<Device> inlineComp = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 150)),
                new Device("compressor", "inlineComp", "engine", 1, Map.of("pumpDisplacement", 0.001)),
                new Device("differential", "diff", "inlineComp", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "left", "diff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "right", "diff", 2, Map.of("wheelName", "W1")));
        assertTrue(BaselinePowertrainCompiler.compile(inlineComp, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());
    }

    @Test void sharedPortDualOutputsCoupleViaSyntheticLockedDifferentialAndStepCleanly() {
        var vehicle = SplitPowertrainRuntimeTest.body();
        List<Device> devices = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 200)),
                new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 300)),
                new Device("manualGearbox", "gearbox", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("differential", "diffR", "gearbox", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "wheelaxle_1RL", "diffR", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "axle_1RL", "diffR", 1, Map.of("wheelName", "W1")),
                new Device("shaft", "wheelaxle_1RR", "diffR", 2, Map.of("wheelName", "W2")),
                new Device("shaft", "axle_1RR", "diffR", 2, Map.of("wheelName", "W3")));

        assertTrue(BaselinePowertrainCompiler.compile(devices, vehicle.wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(devices, vehicle.wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertEquals(4, build.drives().getFirst().wheels().size());
        assertEquals(2, build.fallbacks().size(), build.fallbacks().toString());
        assertTrue(build.fallbacks().stream().allMatch(s -> s.contains("shared-port outputs")));
    }

    @Test void unloadedDeadEndBranchPrunedAndSingleOutputDifferentialDowngraded() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        List<Device> devices = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 200)),
                new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 300)),
                new Device("manualGearbox", "gearbox", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("differential", "transOutput", "gearbox", 1, Map.of("gearRatio", 1, "diffType", "locked")),
                new Device("shaft", "ptoStub", "transOutput", 2, Map.of("gearRatio", 1)),
                new Device("differential", "rearDiff", "transOutput", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "left", "rearDiff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "right", "rearDiff", 2, Map.of("wheelName", "W1")));

        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("unloaded dead-end branch")));
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("single-output differential")));
    }

    @Test void duplicateVariantRowWithAbsentInputDisambiguatesWhileAmbiguousDuplicateStillRejects() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        List<Device> devices = new ArrayList<>(basicManual());
        devices.add(new Device("differential", "diff", "absentPassThrough", 1,
                Map.of("gearRatio", 3, "diffType", "open")));

        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertTrue(build.fallbacks().stream().anyMatch(s -> s.contains("referencing unreachable/absent input(s) [absentPassThrough]")));

        // Chained duplicates where disconnected variant rows target declared-but-unreachable upstream devices
        // (e.g. an optional pass-through shaft whose own parent is absent) still disambiguate cleanly.
        List<Device> chained = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 200)),
                new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 300)),
                new Device("manualGearbox", "gearbox", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("shaft", "driveshaft_RM", "absentCenterDiff", 1, Map.of("gearRatio", 1)),
                new Device("shaft", "driveshaft_R", "gearbox", 1, Map.of("gearRatio", 1)),
                new Device("shaft", "driveshaft_R", "driveshaft_RM", 1, Map.of("gearRatio", 1)),
                new Device("differential", "diff", "driveshaft_R", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("differential", "diff", "absentPassThrough", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "left", "diff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "right", "diff", 2, Map.of("wheelName", "W1")));
        assertTrue(BaselinePowertrainCompiler.compile(chained, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var chainedBuild = BaselinePowertrainCompiler.compile(chained, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, chainedBuild.drives().size(), chainedBuild.diagnostics().toString());
        assertTrue(chainedBuild.fallbacks().stream().anyMatch(s -> s.contains("driveshaft_R") && s.contains("driveshaft_RM")));
        assertTrue(chainedBuild.fallbacks().stream().anyMatch(s -> s.contains("diff") && s.contains("absentPassThrough")));

        // Two duplicates that both reference reachable inputs are genuinely ambiguous and must reject.
        List<Device> ambiguous = new ArrayList<>(basicManual());
        ambiguous.add(new Device("differential", "diff", "gearbox", 1,
                Map.of("gearRatio", 4, "diffType", "open")));
        assertTrue(BaselinePowertrainCompiler.compile(ambiguous, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());
    }

    @Test void redundantSharedPortSingleBranchCoveredByDuallySiblingIsPruned() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        List<Device> devices = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 200)),
                new Device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 300)),
                new Device("manualGearbox", "gearbox", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("differential", "diffR", "gearbox", 1, Map.of("gearRatio", 3, "diffType", "open")),
                // Redundant single-tire shafts sharing ports 1 and 2 with dually sub-diffs covering the same inner wheels.
                new Device("shaft", "wheelaxle_1RL", "diffR", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "wheelaxle_1RR", "diffR", 2, Map.of("wheelName", "W2")),
                new Device("shaft", "axle_1RL", "diffR", 1, Map.of("gearRatio", 1)),
                new Device("differential", "diff_1RL", "axle_1RL", 1, Map.of("diffType", "dually", "lockTorque", 5000)),
                new Device("shaft", "wheelaxle_1RL1", "diff_1RL", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "wheelaxle_1RL2", "diff_1RL", 2, Map.of("wheelName", "W1")),
                new Device("shaft", "axle_1RR", "diffR", 2, Map.of("gearRatio", 1)),
                new Device("differential", "diff_1RR", "axle_1RR", 1, Map.of("diffType", "dually", "lockTorque", 5000)),
                new Device("shaft", "wheelaxle_1RR1", "diff_1RR", 1, Map.of("wheelName", "W2")),
                new Device("shaft", "wheelaxle_1RR2", "diff_1RR", 2, Map.of("wheelName", "W3")));

        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var build = BaselinePowertrainCompiler.compile(devices, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertEquals(4, build.drives().getFirst().wheels().size());
        assertEquals(2, build.fallbacks().size(), build.fallbacks().toString());
        assertTrue(build.fallbacks().stream().allMatch(s -> s.contains("redundant shared-port branch")));
    }

    @Test void unconnectedOffPortBranchOnSingleOutputShaftIsPrunedWhileMiswiredShaftRejects() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        // FWD-style single-output shaft with outputPortOverride=[2] driving front axle (W0, W1),
        // while an unconnected rear driveline remains mounted on port 1 (W2, W3).
        List<Device> fwdWithRearMounted = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 200)),
                new Device("dctGearbox", "gearbox", "engine", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("shaft", "tcase", "gearbox", 1, Map.of("outputPortOverride", List.of(2))),
                new Device("shaft", "frontShaft", "tcase", 2, Map.of("gearRatio", 1)),
                new Device("differential", "frontDiff", "frontShaft", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "axleFL", "frontDiff", 1, Map.of("wheelName", "W0")),
                new Device("shaft", "axleFR", "frontDiff", 2, Map.of("wheelName", "W1")),
                new Device("torsionReactor", "rearReactor", "tcase", 1, Map.of()),
                new Device("shaft", "rearShaft", "rearReactor", 1, Map.of("gearRatio", 1)),
                new Device("differential", "rearDiff", "rearShaft", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "axleRL", "rearDiff", 1, Map.of("wheelName", "W2")),
                new Device("shaft", "axleRR", "rearDiff", 2, Map.of("wheelName", "W3")));

        assertTrue(BaselinePowertrainCompiler.compile(fwdWithRearMounted, wheels, CompilePolicy.STRICT).drives().isEmpty());
        var fwdBuild = BaselinePowertrainCompiler.compile(fwdWithRearMounted, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, fwdBuild.drives().size(), fwdBuild.diagnostics().toString());
        assertEquals(2, fwdBuild.drives().getFirst().wheels().size());
        assertEquals(List.of(0, 1), fwdBuild.drives().getFirst().wheels().stream().map(w -> w.wheelIndex()).sorted().toList());
        assertEquals(1, fwdBuild.fallbacks().size(), fwdBuild.fallbacks().toString());
        assertTrue(fwdBuild.fallbacks().getFirst().contains("unconnected off-port branch"));
        assertTrue(fwdBuild.fallbacks().getFirst().contains("active output port is 2"));

        // Symmetric case: default port-1 shaft driving W2/W3 while an unconnected front branch sits on port 2.
        List<Device> rwdWithFrontMounted = new ArrayList<>(fwdWithRearMounted);
        rwdWithFrontMounted.set(2, new Device("shaft", "tcase", "gearbox", 1, Map.of()));
        var rwdBuild = BaselinePowertrainCompiler.compile(rwdWithFrontMounted, wheels, CompilePolicy.DIAGNOSED_FALLBACK);
        assertEquals(1, rwdBuild.drives().size(), rwdBuild.diagnostics().toString());
        assertEquals(List.of(2, 3), rwdBuild.drives().getFirst().wheels().stream().map(w -> w.wheelIndex()).sorted().toList());
        assertTrue(rwdBuild.fallbacks().stream().anyMatch(s -> s.contains("frontShaft") && s.contains("active output port is 1")));

        // Miswired shaft with NO active-port wheel branch must still reject.
        List<Device> noActiveWheel = List.of(
                new Device("combustionEngine", "engine", "dummy", 0,
                        Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 200)),
                new Device("dctGearbox", "gearbox", "engine", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                new Device("shaft", "tcase", "gearbox", 1, Map.of("outputPortOverride", List.of(2))),
                new Device("shaft", "stub", "tcase", 2, Map.of("gearRatio", 1)),
                new Device("differential", "rearDiff", "tcase", 1, Map.of("gearRatio", 3, "diffType", "open")),
                new Device("shaft", "axleRL", "rearDiff", 1, Map.of("wheelName", "W2")),
                new Device("shaft", "axleRR", "rearDiff", 2, Map.of("wheelName", "W3")));
        assertTrue(BaselinePowertrainCompiler.compile(noActiveWheel, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());

        // Off-port branch containing a parser/validation error must NOT be silently pruned.
        List<Device> corruptedOffPort = new ArrayList<>(fwdWithRearMounted);
        corruptedOffPort.set(8, new Device("shaft", "rearShaft", "rearReactor", 1, Map.of("!parseError", "bad value")));
        assertTrue(BaselinePowertrainCompiler.compile(corruptedOffPort, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());
    }

    @Test void structuralAndNumericalCorruptionStillRejectsEvenInFallbackMode() {
        var wheels = SplitPowertrainRuntimeTest.body().wheels;
        // Missing wheel
        var missingWheel = basicManual();
        missingWheel.set(5, new Device("shaft", "right", "diff", 2, Map.of("wheelName", "NO_SUCH_WHEEL")));
        assertTrue(BaselinePowertrainCompiler.compile(missingWheel, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());

        // Cycle
        var cyclic = basicManual();
        cyclic.set(0, new Device("combustionEngine", "engine", "left", 1, cyclic.getFirst().parameters()));
        assertTrue(BaselinePowertrainCompiler.compile(cyclic, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());

        // Inline unknown device on wheel power path must NOT be bypassed
        var inlineUnknown = basicManual();
        inlineUnknown.set(3, new Device("unknownGearboxLike", "mystery", "gearbox", 1, Map.of()));
        assertTrue(BaselinePowertrainCompiler.compile(inlineUnknown, wheels, CompilePolicy.DIAGNOSED_FALLBACK).drives().isEmpty());
    }
}
