/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Independent replacement using rotational mechanics and the user-owned KinetiForge
 * clutch kernel. Earlier source adaptations at this path were deleted, not relicensed.
 * See docs/powertrain/powertrain-baseline-rebuild.md for scope and remaining provenance boundaries.
 */
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.electrics.ElectricValues;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Build;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Drive;

/** Coordinates independent device solvers; build-time graph work never runs in a substep. */
public final class PowertrainSystem implements PowertrainControlPort {
    private final SoftBodyVehicle vehicle;
    private final List<Device> pending = new ArrayList<>();
    private final Map<String, ProjectTurboInputMapper.ScheduledAdmission> pendingTurbo = new LinkedHashMap<>();
    private final Map<String, ProjectSuperchargerInputMapper.Admission> pendingSupercharger = new LinkedHashMap<>();
    private List<Device> inputDevices = List.of();
    private PowertrainDriveUnit[] units = new PowertrainDriveUnit[0];
    private final int throttleId, clutchId, starterId, upId, downId, brakeId, parkingBrakeId;
    private final int driverShiftId, shiftModeId, autoClutchId, revMatchId, liftId;
    private final int rpmOutId, wheelSpeedOutId, airSpeedOutId, throttleOutId, brakeOutId, clutchOutId;
    private final int boostOutId, turboOutId, parkingBrakeOutId;
    private Map<String, Object> vehicleController = Map.of();
    private boolean turboTorqueEnabled = true;
    private ProjectTurboPreparedDriver.SupplyMode turboSupplyMode = ProjectTurboPreparedDriver.SupplyMode.REQUEST;
    private long consumedUp, consumedDown;
    private float throttle, pedal;
    private boolean starter;
    private volatile String diagnostic = "no powertrain data";
    private List<String> configurationDiagnostics = List.of();
    private volatile List<String> fallbackDiagnostics = List.of();
    private BaselinePowertrainCompiler.CompilePolicy compilePolicy = BaselinePowertrainCompiler.CompilePolicy.DIAGNOSED_FALLBACK;
    private final PowertrainTelemetry telemetry = new PowertrainTelemetry();

    public PowertrainSystem(SoftBodyVehicle vehicle) {
        this.vehicle = vehicle;
        throttleId = vehicle.electrics.register(ElectricSignals.THROTTLE_INPUT);
        clutchId = vehicle.electrics.register(ElectricSignals.CLUTCH_INPUT);
        starterId = vehicle.electrics.register(ElectricSignals.STARTER_INPUT);
        upId = vehicle.electrics.register(ElectricSignals.SHIFT_UP_EVENT);
        downId = vehicle.electrics.register(ElectricSignals.SHIFT_DOWN_EVENT);
        brakeId = vehicle.electrics.register(ElectricSignals.BRAKE_INPUT);
        parkingBrakeId = vehicle.electrics.register(ElectricSignals.PARKING_BRAKE_INPUT);
        driverShiftId = vehicle.electrics.register(ElectricSignals.DRIVER_SHIFT_CONTROL);
        shiftModeId = vehicle.electrics.register(ElectricSignals.SHIFT_MODE);
        autoClutchId = vehicle.electrics.register(ElectricSignals.AUTO_CLUTCH);
        revMatchId = vehicle.electrics.register(ElectricSignals.AUTO_REV_MATCH);
        liftId = vehicle.electrics.register(ElectricSignals.AUTO_UPSHIFT_LIFT);
        rpmOutId = vehicle.electrics.register(ElectricSignals.RPM);
        wheelSpeedOutId = vehicle.electrics.register(ElectricSignals.WHEEL_SPEED);
        airSpeedOutId = vehicle.electrics.register(ElectricSignals.AIR_SPEED);
        throttleOutId = vehicle.electrics.register(ElectricSignals.THROTTLE);
        brakeOutId = vehicle.electrics.register(ElectricSignals.BRAKE);
        clutchOutId = vehicle.electrics.register(ElectricSignals.CLUTCH);
        boostOutId = vehicle.electrics.register(ElectricSignals.BOOST);
        turboOutId = vehicle.electrics.register(ElectricSignals.TURBO);
        parkingBrakeOutId = vehicle.electrics.register(ElectricSignals.PARKING_BRAKE);
    }

    public void addSpecs(List<Device> specs) { pending.addAll(specs); }

    /** Receives setup products assembled from vehicle data outside the simulation coordinator. */
    public void addSetup(List<Device> specs,
                         Map<String, ProjectTurboInputMapper.ScheduledAdmission> turboAdmissions,
                         Map<String, ProjectSuperchargerInputMapper.Admission> superchargerAdmissions) {
        addSpecs(specs);
        pendingTurbo.putAll(turboAdmissions);
        pendingSupercharger.putAll(superchargerAdmissions);
    }

    public void setVehicleController(Map<String, Object> values) {
        vehicleController = new LinkedHashMap<>(values);
    }

    public void setCompilePolicy(BaselinePowertrainCompiler.CompilePolicy policy) {
        compilePolicy = Objects.requireNonNull(policy);
    }

    public void finalizeSetup() {
        inputDevices = List.copyOf(pending);
        Build build = BaselinePowertrainCompiler.compile(inputDevices, vehicle.wheels, compilePolicy);
        pending.clear();
        List<PowertrainDriveUnit> ready = new ArrayList<>();
        List<String> issues = new ArrayList<>(build.diagnostics());
        for (Drive drive : build.drives()) {
            try {
                PowertrainDriveUnit unit = new PowertrainDriveUnit(drive, vehicle, issues, vehicleController);
                unit.attachInduction(pendingTurbo.get(unit.name), pendingSupercharger.get(unit.name), issues);
                ready.add(unit);
            } catch (IllegalArgumentException error) {
                issues.add(drive.engine().name() + ": " + error.getMessage());
            }
        }
        releaseObservers();
        units = ready.toArray(PowertrainDriveUnit[]::new);
        pendingTurbo.clear();
        pendingSupercharger.clear();
        for (Drive drive : build.drives()) if (!drive.engine().parameters().containsKey("starterTorque"))
            issues.add("Drive '" + drive.engine().name() + "': starter sized from inertia, losses and starterSpinupTime (Tawami policy)");
        configurationDiagnostics = List.copyOf(issues);
        fallbackDiagnostics = build.fallbacks();
        diagnostic = units.length + " mechanical drive(s)"
                + (fallbackDiagnostics.isEmpty() ? "" : "; " + fallbackDiagnostics.size() + " fallback(s)")
                + (issues.isEmpty() ? "" : "; " + issues.size() + " configuration notices (see log)");
        System.out.println("[powertrain] " + units.length + " mechanical drive(s)");
        for (String fb : fallbackDiagnostics) System.err.println("[powertrain][FALLBACK] " + fb);
        for (String issue : issues) System.out.println("[powertrain] " + issue);
        reset();
    }

    public void setControls(float throttle, float clutchPedal) { setControls(throttle, clutchPedal, false); }

    public void setControls(float throttle, float clutchPedal, boolean starter) {
        this.throttle = PowertrainDriveUnit.axis(throttle);
        pedal = PowertrainDriveUnit.axis(clutchPedal);
        this.starter = starter;
    }

    public PowertrainControlPort controlPort() { return this; }
    @Override public String driveName(int drive) { return units[drive].name; }
    @Override public int gearCount(int drive) { return units[drive].gearbox.gearCount(); }
    @Override public int selectedGear(int drive) { return units[drive].gearbox.index(); }
    @Override public double authoredGearRatio(int drive, int gear) { return units[drive].gearbox.ratioAt(gear); }

    @Override
    public void selectGear(int drive, int gear) {
        requireGearOwnership(units[drive]);
        units[drive].gearbox.select(gear);
        units[drive].externalGear = true;
    }

    @Override
    public void shiftGear(int drive, long steps) {
        requireGearOwnership(units[drive]);
        units[drive].gearbox.shift(steps);
        units[drive].externalGear = true;
    }

    @Override
    public void releaseGearControl(int drive) {
        requireGearOwnership(units[drive]);
        units[drive].externalGear = false;
    }

    private static void requireGearOwnership(PowertrainDriveUnit u) {
        if (u.dct != null && u.dct.externalControl())
            throw new IllegalStateException("Release dual-clutch control before requesting single-gear control");
    }

    @Override
    public void setDriveControls(int drive, float throttle, float clutchPedal, boolean starter) {
        commandAxis(throttle);
        commandAxis(clutchPedal);
        PowertrainDriveUnit u = units[drive];
        u.commandThrottle = throttle;
        u.commandPedal = clutchPedal;
        u.commandStarter = starter;
        u.externalControls = true;
    }

    @Override public void releaseDriveControls(int drive) { units[drive].externalControls = false; }

    @Override
    public void setEngineTorqueFactor(int drive, double factor) {
        commandAxis(factor);
        units[drive].torqueFactor = factor;
    }

    private static void commandAxis(double value) {
        if (!Double.isFinite(value) || value < 0 || value > 1)
            throw new IllegalArgumentException("Control command must be finite and in [0,1]");
    }

    @Override public double engineAngularVelocity(int drive) { return units[drive].engine.angularVelocity; }

    @Override
    public boolean dualClutchExternallyControlled(int drive) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        return units[drive].dct.externalControl();
    }

    @Override
    public int dualClutchGear(int drive, int channel) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        return units[drive].dct.channelIndex(channel);
    }

    @Override public double engineCombustionTorque(int drive) { return units[drive].engine.combustionTorque; }

    /** Physics-owner inspection; render callers use the published debug accessors below. */
    public boolean turboObservationActive(int drive) { return units[drive].turboObserver != null && units[drive].turboObserver.active(); }
    public double turboObservedAngularVelocity(int drive) { return units[drive].turboObserver == null ? 0 : units[drive].turboObserver.omega(); }
    /** Completed NA owner advances since observer construction, including disabled fallback; reset retains this work counter. */
    public long turboObservedSteps(int drive) { return units[drive].turboObserver == null ? 0 : units[drive].turboObserver.advancedSteps(); }
    public double turboObservedPower(int drive) { return units[drive].turboObserver == null ? 0 : units[drive].turboObserver.lastPower(); }
    /** Static nonnegative Q target only; 0 when absent or inactive (check turboObservationActive). */
    public double turboObservedPressureTargetPSI(int drive) { return units[drive].turboObserver == null ? 0 : units[drive].turboObserver.pressureTargetPSI(); }
    /** Output-history proxy, not physical MAP; 0 when absent or inactive (check turboObservationActive). */
    public double turboObservedPressurePSI(int drive) { return units[drive].turboObserver == null ? 0 : units[drive].turboObserver.pressurePSI(); }
    /** Raw signed Q curve projection; 0 when absent, invalid index, or inactive (check turboObservationActive). */
    public double turboObservedSignedCurvePSI(int drive) {
        return drive < 0 || drive >= units.length || units[drive].turboObserver == null
                ? 0 : units[drive].turboObserver.signedCurvePSI();
    }
    public String turboObservationDiagnostic(int drive) { return units[drive].turboObservationDiagnostic(); }
    public double turboAppliedCombustionGain(int drive) { return units[drive].turboObserver == null ? 1 : units[drive].turboObserver.lastCombustionGain(); }

    public boolean superchargerActive(int drive) { return units[drive].superchargerActive(); }
    public double superchargerPressurePSI(int drive) { return units[drive].superchargerPressurePSI(); }
    public double superchargerAppliedCombustionGain(int drive) { return units[drive].superchargerAppliedCombustionGain(); }
    public String superchargerDiagnostic(int drive) { return units[drive].superchargerDiagnostic(); }

    @Override public double transmittedTorque(int drive) { return units[drive].transmittedTorque; }
    @Override public boolean hasDualClutch(int drive) { return units[drive].dct != null; }
    @Override public boolean hasConverter(int drive) { return units[drive].hydraulic != null; }
    @Override public boolean hasCvt(int drive) { return units[drive].cvt != null; }
    @Override public boolean hasDifferentialLock(int drive) { return differentialLockCount(drive) > 0; }
    @Override public int differentialLockCount(int drive) { return units[drive].lockCount(); }
    @Override public String differentialLockName(int drive, int lock) { return units[drive].lockName(lock); }
    @Override public void setDifferentialLockRatio(int drive, String deviceName, double command) { units[drive].setLock(deviceName, command); }
    @Override public double differentialLockCapacity(int drive, String deviceName) { return units[drive].lockCapacity(deviceName); }
    @Override public boolean hasSplitClutch(int drive) { return units[drive].hasSplit; }
    @Override public int rangeCount(int drive) { return units[drive].ranges.length; }

    @Override
    public void setCvtAutomatic(int drive, boolean automatic) {
        if (units[drive].cvt == null) throw new IllegalArgumentException("Drive has no CVT");
        units[drive].cvtAutomatic = automatic;
    }

    @Override
    public void setDualClutchChannel(int drive, int channel, int gear, double engagement) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        units[drive].dct.setChannel(channel, gear, engagement);
        units[drive].gearbox.reset();
        units[drive].externalGear = true;
    }

    @Override
    public void releaseDualClutchControl(int drive) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        units[drive].dct.releaseExternalControl();
        units[drive].gearbox.reset();
        units[drive].externalGear = false;
    }

    public void requestShiftUp() { for (PowertrainDriveUnit unit : units) if (!unit.externalGear) unit.gearbox.shift(1); }
    public void requestShiftDown() { for (PowertrainDriveUnit unit : units) if (!unit.externalGear) unit.gearbox.shift(-1); }

    /** Physics-thread command; range 0 is authored high, range 1 authored low. */
    @Override
    public void setRange(int driveIndex, int rangeIndex, int selection) {
        units[driveIndex].ranges[rangeIndex].select(selection);
    }

    @Override
    public void setDifferentialLockRatio(int driveIndex, double command) {
        if (differentialLockCount(driveIndex) != 1)
            throw new IllegalArgumentException("Select a differential lock by device name when drive does not have exactly one lock");
        setDifferentialLockRatio(driveIndex, differentialLockName(driveIndex, 0), command);
    }

    public double differentialLockCapacity(int driveIndex) {
        if (differentialLockCount(driveIndex) != 1) throw new IllegalArgumentException("Select a differential lock by device name");
        return differentialLockCapacity(driveIndex, differentialLockName(driveIndex, 0));
    }

    @Override
    public void setConverterLockup(int driveIndex, double command) {
        if (units[driveIndex].hydraulic == null) throw new IllegalArgumentException("Drive has no torque converter");
        units[driveIndex].hydraulic.setLockupOverride(command);
    }

    @Override
    public void setCvtRatio(int driveIndex, double ratio) {
        if (units[driveIndex].cvt == null) throw new IllegalArgumentException("Drive has no CVT");
        if (units[driveIndex].cvtAutomatic) throw new IllegalArgumentException("Set tawamiCvtAutomatic=false before explicit ratio control");
        units[driveIndex].cvt.setRatio(ratio);
    }

    public double converterTurbineTorque(int drive) {
        HydraulicDriveline h = units[drive].hydraulic;
        return h == null ? 0 : h.result.turbineDriveTorque;
    }

    public double converterHousingTorque(int drive) {
        HydraulicDriveline h = units[drive].hydraulic;
        return h == null ? 0 : h.result.housingTorque;
    }

    HydrodynamicCouplingSolver.Parameters hydraulicParameters(int drive) {
        HydraulicDriveline h = units[drive].hydraulic;
        return h == null ? null : h.active;
    }

    double converterLockupTorque(int drive) {
        HydraulicDriveline h = units[drive].hydraulic;
        return h == null ? 0 : h.result.lockupTorque;
    }

    @Override public double rangeRatio(int driveIndex, int rangeIndex) { return units[driveIndex].ranges[rangeIndex].ratio(); }

    /** Physics-thread command API for an explicitly controlled splitshaft. No controller is inferred.
     * Keep a nonfinite command invalid until replaced: silently turning NaN into zero hides faults. */
    @Override
    public void setSplitClutchRatio(int driveIndex, double command) {
        PowertrainDriveUnit unit = units[driveIndex];
        if (!unit.hasSplit) throw new IllegalArgumentException("Drive has no splitshaft");
        unit.splitCommand = Double.isFinite(command) ? Math.clamp(command, 0, 1) : Double.NaN;
    }

    public void solve(float dt, ElectricValues inputs) {
        if (!Float.isFinite(dt) || dt <= 0) return;
        setControls(PowertrainDriveUnit.axis(inputs.get(throttleId)),
                PowertrainDriveUnit.axis(inputs.get(clutchId)),
                inputs.get(starterId) > 0.5);
        long up = event(inputs.get(upId)), down = event(inputs.get(downId));
        long upSteps = up >= consumedUp ? up - consumedUp : 0;
        long downSteps = down >= consumedDown ? down - consumedDown : 0;
        consumedUp = up;
        consumedDown = down;
        boolean driving = inputs.get(driverShiftId) > 0;
        float brake = PowertrainDriveUnit.axis(inputs.get(brakeId));
        for (PowertrainDriveUnit unit : units) {
            if (unit.externalGear || unit.externalControls || unit.shiftController == null || !driving) {
                if (!unit.externalGear) {
                    unit.gearbox.shift(upSteps);
                    unit.gearbox.shift(-downSteps);
                }
                if (unit.shiftControllerActive) unit.shiftController.reset();
                unit.shiftControllerActive = false;
                continue;
            }
            unit.stepDrivingShift(vehicle, dt, inputs.get(shiftModeId), inputs.get(autoClutchId) >= 0,
                    inputs.get(revMatchId) >= 0, inputs.get(liftId) > 0, upSteps, downSteps,
                    throttle, pedal, brake);
        }
        solveDevices(dt, driving, brake);
    }

    /** Package-local numerical reference only; no client command or electric input controls this. */
    void setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode supply, boolean torqueEnabled) {
        turboSupplyMode = Objects.requireNonNull(supply);
        turboTorqueEnabled = torqueEnabled;
    }

    private static long event(double value) { return Double.isFinite(value) && value > 0 ? (long) value : 0; }

    public void solve(float dt) {
        if (!Float.isFinite(dt) || dt <= 0) return;
        solveDevices(dt, false, 0);
    }

    private void solveDevices(float dt, boolean driving, float brake) {
        for (PowertrainDriveUnit unit : units) {
            unit.solve(vehicle, dt, driving, throttle, pedal, starter, brake, turboSupplyMode, turboTorqueEnabled);
        }
        telemetry.publish(vehicle, units, turboSupplyMode, turboTorqueEnabled);
    }

    private void releaseObservers() {
        for (PowertrainDriveUnit unit : units) unit.releaseObservers();
    }

    public void reset() {
        turboTorqueEnabled = true;
        turboSupplyMode = ProjectTurboPreparedDriver.SupplyMode.REQUEST;
        for (PowertrainDriveUnit unit : units) unit.reset(turboSupplyMode);
        throttle = pedal = 0;
        starter = false;
        consumedUp = event(vehicle.electrics.get(upId));
        consumedDown = event(vehicle.electrics.get(downId));
        telemetry.publish(vehicle, units, turboSupplyMode, turboTorqueEnabled);
    }

    public void clear() {
        vehicleController = Map.of();
        telemetry.clearDrivingShiftDisplay();
        releaseObservers();
        pending.clear();
        pendingTurbo.clear();
        pendingSupercharger.clear();
        inputDevices = List.of();
        units = new PowertrainDriveUnit[0];
        configurationDiagnostics = List.of();
        fallbackDiagnostics = List.of();
        diagnostic = "no powertrain data";
        reset();
    }

    public String diagnostic() { return diagnostic; }
    public List<String> configurationDiagnostics() { return configurationDiagnostics; }
    public List<String> fallbackDiagnostics() { return fallbackDiagnostics; }
    public boolean hasFallbacks() { return !fallbackDiagnostics.isEmpty(); }
    public int fallbackCount() { return fallbackDiagnostics.size(); }
    /** Resolved setup declarations for local configuration inspection; never live mechanical state. */
    public List<Device> inputDevices() { return inputDevices; }
    @Override public int driveCount() { return units.length; }

    public int mountedReactionCount() {
        int count = 0;
        for (PowertrainDriveUnit unit : units) count += unit.reactions.length;
        return count;
    }

    public NaturallyAspiratedEngineSolver.State engineState(int index) { return units[index].engine; }
    @Override public double dualClutchTorque(int drive, int channel) { return units[drive].committedDctTorque[channel]; }
    @Override public double dualClutchRatio(int drive, int channel) { return units[drive].dct.ratio(channel); }
    @Override public double dualClutchEngagement(int drive, int channel) { return units[drive].dct.engagement(channel); }
    public double dualClutchElasticEnergy(int drive) { return units[drive].dualClutchElasticEnergy(); }

    public float debugEngineRPM() { return telemetry.rpm; }
    public float debugMaxRPM() { return telemetry.maxRpm; }
    public float debugWheelSpeedMps() { return telemetry.wheelSpeedMps; }
    public float debugAirSpeedMps() { return telemetry.airSpeedMps; }

    /**
     * Publishes standard telemetry signals to {@code vehicle.electrics} for mechanical
     * interior prop gauges. Call at the tick barrier after the physics worker has joined.
     */
    public void publishGaugeElectrics() {
        double boost = 0.0;
        if (telemetry.turboActive && Double.isFinite(telemetry.turboPressurePSI)) {
            boost = telemetry.turboPressurePSI;
        } else if (telemetry.scActive && Double.isFinite(telemetry.scPressure)) {
            boost = telemetry.scPressure;
        }
        vehicle.electrics.set(rpmOutId, finiteOrZero(telemetry.rpm));
        vehicle.electrics.set(wheelSpeedOutId, finiteOrZero(telemetry.wheelSpeedMps));
        vehicle.electrics.set(airSpeedOutId, finiteOrZero(telemetry.airSpeedMps));
        vehicle.electrics.set(throttleOutId, finiteOrZero(telemetry.actualThrottle));
        vehicle.electrics.set(brakeOutId, finiteOrZero(vehicle.electrics.get(brakeId)));
        vehicle.electrics.set(clutchOutId, finiteOrZero(1.0 - debugClutchEngagement()));
        vehicle.electrics.set(boostOutId, boost);
        vehicle.electrics.set(turboOutId, telemetry.turboActive ? finiteOrZero(telemetry.turboPressurePSI) : 0.0);
        vehicle.electrics.set(parkingBrakeOutId, finiteOrZero(vehicle.electrics.get(parkingBrakeId)));
    }

    private static double finiteOrZero(double value) {
        return Double.isFinite(value) ? value : 0.0;
    }
    public boolean debugTurboActive() { return telemetry.turboActive; }
    public float debugTurboAngularVelocity() { return telemetry.turboAngularVelocity; }
    public float debugTurboPressureTargetPSI() { return telemetry.turboPressureTargetPSI; }
    public float debugTurboPressurePSI() { return telemetry.turboPressurePSI; }
    public float debugTurboSignedCurvePSI() { return telemetry.turboSignedCurvePSI; }
    /** Chosen project observation control, not a physical exhaust channel. */
    public String debugTurboSupplyMode() { return telemetry.turboSupplyType; }
    public String debugTurboTorqueMode() { return telemetry.turboTorqueType; }
    public float debugTurboTorqueGain() { return telemetry.turboCombustionGain; }
    public String debugTurboObservation() { return telemetry.turboObservation; }
    public boolean debugSuperchargerActive() { return telemetry.scActive; }
    public float debugSuperchargerPressurePSI() { return telemetry.scPressure; }
    public float debugSuperchargerGain() { return telemetry.scGain; }
    public String debugSuperchargerObservation() { return telemetry.scObservation; }
    public float debugTargetInputRPM() { return telemetry.targetInputRPM; }
    public float debugSelectedSlipRPM() { return telemetry.selectedSlipRPM; }
    public float debugClutchNominalCapacity() { return telemetry.clutchNominalCapacity; }
    public String debugClutchCapacitySource() { return telemetry.clutchCapacitySource; }
    public float debugMaxTreadSpeedMps() { return telemetry.maxTreadSpeed; }
    public float debugThrottle() { return throttle; }
    public float debugActualThrottle() { return telemetry.actualThrottle; }
    public boolean debugEngineLimiting() { return telemetry.limiting; }
    public float debugEngineLimiterCutFraction() { return telemetry.limiterCutFraction; }
    public String debugEngineLimiterType() { return telemetry.limiterType; }
    public float debugClutchTorque() { return telemetry.clutchTorque; }
    public float debugCombustionTorque() { return telemetry.combustionTorque; }

    public float debugClutchEngagement() {
        if (units.length == 0) return 0;
        PowertrainDriveUnit u = units[0];
        if (u.dct != null) return (float) ((u.dct.engagement(0) + u.dct.engagement(1)) * (1 - u.effectivePedal));
        if (telemetry.activeRatio == 0) return 0;
        if (u.hydraulic != null) return (float) u.hydraulic.lockupCommand;
        return 1 - u.effectivePedal;
    }

    public boolean engineRunning() { return telemetry.running; }
    public String debugCurrentGearName() { return telemetry.gearName; }
    public String drivingShiftDisplay() { return telemetry.drivingShiftDisplay; }

    public boolean defaultSportMode() {
        return units.length > 0 && units[0].shiftController != null
                && units[0].shiftController.defaultsToSport();
    }

    public float debugActiveRatio() { return telemetry.activeRatio; }
    /** Downstream gearing on the first driven wheel path, excluding differential torque share. */
    public float debugFinalDriveRatio() { return units.length == 0 ? 0 : (float) units[0].wheels[0].ratio(); }
}
