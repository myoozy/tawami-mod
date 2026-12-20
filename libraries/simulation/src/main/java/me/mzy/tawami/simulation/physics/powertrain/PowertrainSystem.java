/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Independent replacement using rotational mechanics and the user-owned KinetiForge
 * clutch kernel. Earlier source adaptations at this path were deleted, not relicensed.
 * See docs/powertrain/powertrain-baseline-rebuild.md for scope and remaining provenance boundaries.
 */
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.electrics.ElectricValues;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;

/** Coordinates independent device solvers; build-time graph work never runs in a substep. */
public final class PowertrainSystem implements PowertrainControlPort {
    private final SoftBodyVehicle vehicle;
    private final List<Device> pending = new ArrayList<>();
    private final Map<String,ProjectTurboInputMapper.ScheduledAdmission> pendingTurbo = new java.util.LinkedHashMap<>();
    private final Map<String,ProjectSuperchargerInputMapper.Admission> pendingSupercharger = new java.util.LinkedHashMap<>();
    private List<Device> inputDevices = List.of();
    private Unit[] units = new Unit[0];
    private final int throttleId, clutchId, starterId, upId, downId, brakeId;
    private final int driverShiftId, shiftModeId, autoClutchId, revMatchId, liftId;
    private Map<String, Object> vehicleController = Map.of();
    private volatile String drivingShiftDisplay = "";
    private boolean turboTorqueEnabled=true;
    private ProjectTurboPreparedDriver.SupplyMode turboSupplyMode=ProjectTurboPreparedDriver.SupplyMode.REQUEST;
    private long consumedUp, consumedDown;
    private float throttle, pedal, brake;
    private boolean starter;
    private Map<String, ElectricMotorSolver.Battery> batteries = Map.of();
    private volatile boolean electricDrive;
    private volatile float electricMotorTorque;
    private volatile float batterySoc = Float.NaN, batteryChargeKWh = Float.NaN, batteryCapacityKWh = Float.NaN;
    private volatile String diagnostic = "no powertrain data";
    private List<String> configurationDiagnostics = List.of();
    private volatile float rpm, actualThrottle, clutchTorque, combustionTorque, activeRatio;
    private volatile boolean running, limiting;
    private volatile float limiterCutFraction;
    private volatile String limiterType="HARD";
    private volatile String gearName = "N";
    private volatile float turboAngularVelocity;
    private volatile float turboPressureTargetPSI=Float.NaN;
    private volatile float turboPressurePSI=Float.NaN;
    private volatile float turboSignedCurvePSI=Float.NaN;
    private volatile String turboObservation = "no turbo observer";
    private volatile String turboSupplyType="REQUEST";
    private volatile String turboTorqueType="NA FALLBACK";
    private volatile float turboCombustionGain=1;
    private volatile float scPressure,scGain=1;
    private volatile String scObservation="not equipped";
    private volatile float targetInputRPM=Float.NaN,selectedSlipRPM=Float.NaN,clutchNominalCapacity=Float.NaN,maxTreadSpeed=Float.NaN;
    private volatile String clutchCapacitySource="n/a";

    public PowertrainSystem(SoftBodyVehicle vehicle) {
        this.vehicle = vehicle;
        throttleId = vehicle.electrics.register(ElectricSignals.THROTTLE_INPUT);
        clutchId = vehicle.electrics.register(ElectricSignals.CLUTCH_INPUT);
        starterId = vehicle.electrics.register(ElectricSignals.STARTER_INPUT);
        upId = vehicle.electrics.register(ElectricSignals.SHIFT_UP_EVENT);
        downId = vehicle.electrics.register(ElectricSignals.SHIFT_DOWN_EVENT);
        brakeId = vehicle.electrics.register(ElectricSignals.BRAKE_INPUT);
        driverShiftId = vehicle.electrics.register(ElectricSignals.DRIVER_SHIFT_CONTROL);
        shiftModeId = vehicle.electrics.register(ElectricSignals.SHIFT_MODE);
        autoClutchId = vehicle.electrics.register(ElectricSignals.AUTO_CLUTCH);
        revMatchId = vehicle.electrics.register(ElectricSignals.AUTO_REV_MATCH);
        liftId = vehicle.electrics.register(ElectricSignals.AUTO_UPSHIFT_LIFT);
    }
    public void addSpecs(List<Device> specs) { pending.addAll(specs); }
    /** Receives setup products assembled from vehicle data outside the simulation coordinator. */
    public void addSetup(List<Device> specs,
                         Map<String,ProjectTurboInputMapper.ScheduledAdmission> turboAdmissions,
                         Map<String,ProjectSuperchargerInputMapper.Admission> superchargerAdmissions) {
        addSpecs(specs);
        pendingTurbo.putAll(turboAdmissions);
        pendingSupercharger.putAll(superchargerAdmissions);
    }
    public void setVehicleController(Map<String, Object> values) {
        vehicleController = new java.util.LinkedHashMap<>(values);
    }

    public void finalizeSetup() {
        inputDevices = List.copyOf(pending);
        Build build = BaselinePowertrainCompiler.compile(inputDevices, vehicle.wheels);
        pending.clear();
        List<Unit> ready = new ArrayList<>();
        List<String> issues = new ArrayList<>(build.diagnostics());
        Map<String, ElectricMotorSolver.Battery> batteryStates = new java.util.LinkedHashMap<>();
        for (Device batteryDevice : build.batteries()) {
            try {
                batteryStates.put(batteryDevice.name(), ElectricMotorSolver.Battery.fromDevice(batteryDevice, issues));
            } catch (IllegalArgumentException failure) {
                issues.add("Battery '" + batteryDevice.name() + "' disabled: " + failure.getMessage());
            }
        }
        batteries = Map.copyOf(batteryStates);
        for (Drive drive : build.drives()) {
            try {
                Unit unit = new Unit(drive, vehicle, issues, vehicleController, batteryStates);
                var scAdmission=pendingSupercharger.get(unit.name);
                boolean combined=scAdmission!=null && pendingTurbo.containsKey(unit.name);
                if(scAdmission!=null) {
                    unit.scDiagnostic=scAdmission.status()+": "+String.join("; ",scAdmission.diagnostics());
                    if(!combined && scAdmission.status()==ProjectSuperchargerInputMapper.Status.ADMITTED) {
                        try {
                            var sc=new ProjectSuperchargerPreparedDriver(unit.engine,unit.parameters,scAdmission.inputs());
                            unit.configureSuperchargerCapacity(sc);
                            unit.supercharger=sc;unit.scActive=true;
                            unit.scDiagnostic="project SC enabled automatically";
                        } catch(IllegalArgumentException failure) { unit.scDiagnostic="SC setup rejected: "+failure.getMessage(); }
                    }
                    if(combined)unit.scDiagnostic="combined turbocharger and supercharger unsupported: NA fallback";
                    issues.add("Engine '"+unit.name+"': "+unit.scDiagnostic);
                }
                var admission = pendingTurbo.get(unit.name);
                if(combined)unit.turboDiagnostic="combined induction unsupported: NA fallback";
                if (admission != null && !combined) {
                    unit.turboDiagnostic = admission.status()+": "+String.join("; ",admission.diagnostics());
                    if (admission.status()==ProjectTurboInputMapper.Status.ADMITTED) {
                        try {
                            var observer = new ProjectTurboPreparedDriver(unit.engine,unit.parameters,
                                    admission.inputs(),unit.gearbox,0);
                            unit.configureTurboCapacity(admission.inputs());
                            unit.turboObserver=observer;
                            unit.turboDiagnostic = "project turbo enabled automatically";
                        } catch (IllegalArgumentException failure) {
                            unit.turboDiagnostic = "turbo observer construction rejected: "+failure.getMessage();
                        }
                    }
                    issues.add("Engine '"+unit.name+"': "+unit.turboDiagnostic);
                    if (unit.turboObserver!=null && unit.dct!=null)
                        issues.add("Engine '"+unit.name+"': observer uses ordinary DCT target gear; external two-channel control disables observation");
                }
                ready.add(unit);
            }
            catch (IllegalArgumentException error) { issues.add(drive.engine().name() + ": " + error.getMessage()); }
        }
        releaseTurboObservers();
        units = ready.toArray(Unit[]::new);
        pendingTurbo.clear();pendingSupercharger.clear();
        for (Drive drive : build.drives()) {
            if ("electricMotor".equals(drive.engine().type())) continue;
            if (!drive.engine().parameters().containsKey("starterTorque"))
                issues.add("Drive '" + drive.engine().name() + "': starter sized from inertia, losses and starterSpinupTime (Tawami policy)");
        }
        configurationDiagnostics = List.copyOf(issues);
        diagnostic = units.length + " mechanical drive(s)" + (issues.isEmpty() ? "" : "; " + issues.size() + " configuration notices (see log)");
        System.out.println("[powertrain] " + units.length + " mechanical drive(s)");
        for (String issue : issues) System.out.println("[powertrain] " + issue);
        reset();
    }
    public void setControls(float throttle, float clutchPedal) { setControls(throttle, clutchPedal, false); }
    public void setControls(float throttle, float clutchPedal, boolean starter) {
        this.throttle = axis(throttle);
        pedal = axis(clutchPedal);
        this.starter = starter;
    }
    private static float axis(double value) { return Double.isFinite(value) ? (float) Math.clamp(value, 0, 1) : 0; }
    public PowertrainControlPort controlPort() { return this; }
    public String driveName(int drive) { return units[drive].name; }
    public int gearCount(int drive) { return units[drive].gearbox.gearCount(); }
    public int selectedGear(int drive) { return units[drive].gearbox.index(); }
    public double authoredGearRatio(int drive, int gear) { return units[drive].gearbox.ratioAt(gear); }
    public void selectGear(int drive, int gear) {
        requireGearOwnership(units[drive]);
        units[drive].gearbox.select(gear);
        units[drive].externalGear = true;
    }
    public void shiftGear(int drive, long steps) {
        requireGearOwnership(units[drive]);
        units[drive].gearbox.shift(steps);
        units[drive].externalGear = true;
    }
    public void releaseGearControl(int drive) {
        requireGearOwnership(units[drive]); units[drive].externalGear = false;
    }
    private static void requireGearOwnership(Unit u) {
        if (u.dct != null && u.dct.externalControl())
            throw new IllegalStateException("Release dual-clutch control before requesting single-gear control");
    }
    public void setDriveControls(int drive, float throttle, float clutchPedal, boolean starter) {
        commandAxis(throttle); commandAxis(clutchPedal);
        Unit u = units[drive];
        u.commandThrottle = throttle; u.commandPedal = clutchPedal; u.commandStarter = starter;
        u.externalControls = true;
    }
    public void releaseDriveControls(int drive) { units[drive].externalControls = false; }
    public void setEngineTorqueFactor(int drive, double factor) {
        commandAxis(factor); units[drive].torqueFactor = factor;
    }
    private static void commandAxis(double value) {
        if (!Double.isFinite(value) || value < 0 || value > 1)
            throw new IllegalArgumentException("Control command must be finite and in [0,1]");
    }
    public double engineAngularVelocity(int drive) { return units[drive].engine.angularVelocity; }
    public boolean dualClutchExternallyControlled(int drive) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        return units[drive].dct.externalControl();
    }
    public int dualClutchGear(int drive, int channel) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        return units[drive].dct.channelIndex(channel);
    }
    public double engineCombustionTorque(int drive) { return units[drive].engine.combustionTorque; }
    /** Physics-owner inspection; render callers use the published debug accessors below. */
    public boolean turboObservationActive(int drive) { return units[drive].turboObserver!=null && units[drive].turboObserver.active(); }
    public double turboObservedAngularVelocity(int drive) { return units[drive].turboObserver==null ? 0 : units[drive].turboObserver.omega(); }
    /** Completed NA owner advances since observer construction, including disabled fallback; reset retains this work counter. */
    public long turboObservedSteps(int drive) { return units[drive].turboObserver==null ? 0 : units[drive].turboObserver.advancedSteps(); }
    public double turboObservedPower(int drive) { return units[drive].turboObserver==null ? 0 : units[drive].turboObserver.lastPower(); }
    /** Static nonnegative Q target only; NaN means absent or disabled observation. */
    public double turboObservedPressureTargetPSI(int drive) { return units[drive].turboObserver==null ? Double.NaN : units[drive].turboObserver.pressureTargetPSI(); }
    /** Output-history proxy, not physical MAP. Static Q target remains separately observable. */
    public double turboObservedPressurePSI(int drive) { return units[drive].turboObserver==null ? Double.NaN : units[drive].turboObserver.pressurePSI(); }
    /** Raw signed Q curve projection; NaN means absent, invalid index, or disabled observation. */
    public double turboObservedSignedCurvePSI(int drive) {
        return drive<0 || drive>=units.length || units[drive].turboObserver==null
                ? Double.NaN : units[drive].turboObserver.signedCurvePSI();
    }
    public String turboObservationDiagnostic(int drive) { return observationDiagnostic(units[drive]); }
    private static String observationDiagnostic(Unit unit) {
        if(unit.turboObserver==null)return unit.turboDiagnostic;
        String current=unit.turboObserver.diagnostic();
        return !unit.turboObserver.active() || !current.isEmpty()?current:unit.turboDiagnostic;
    }
    public boolean superchargerActive(int drive) { return units[drive].supercharger!=null && units[drive].scActive; }
    public double superchargerPressurePSI(int drive) { return superchargerActive(drive)?units[drive].supercharger.pressurePSI():0; }
    public double superchargerAppliedCombustionGain(int drive) { return superchargerActive(drive)?units[drive].supercharger.lastCombustionGain():1; }
    public String superchargerDiagnostic(int drive) {
        Unit unit=units[drive];
        return superchargerActive(drive) && !unit.supercharger.diagnostic().isEmpty()?unit.supercharger.diagnostic():unit.scDiagnostic;
    }
    public float debugSuperchargerPressurePSI() { return scPressure; }
    public float debugSuperchargerGain() { return scGain; }
    public String debugSuperchargerObservation() { return scObservation; }
    public double transmittedTorque(int drive) { return units[drive].transmittedTorque; }
    public boolean hasDualClutch(int drive) { return units[drive].dct != null; }
    public boolean hasConverter(int drive) { return units[drive].hydraulic != null; }
    public boolean hasCvt(int drive) { return units[drive].cvt != null; }
    public boolean hasDifferentialLock(int drive) { return differentialLockCount(drive)>0; }
    public int differentialLockCount(int drive) {
        Unit u=units[drive]; return u.driveline!=null?u.driveline.lockCount()
                :u.usesHydraulicDryNetwork()?u.hydraulicLockCount():u.differentialLock!=null?1:0;
    }
    public String differentialLockName(int drive,int lock) {
        Unit u=units[drive];
        if(u.driveline!=null)return u.driveline.lockName(lock);
        if(u.usesHydraulicDryNetwork())return u.hydraulicLock(lock).coordinate.device().name();
        if(lock!=0 || u.differentialLock==null)throw new IndexOutOfBoundsException("Differential lock index");
        return u.lsd!=null?u.lsd.device().name():u.center.device().name();
    }
    public void setDifferentialLockRatio(int drive,String deviceName,double command) {
        Unit u=units[drive];
        if(u.driveline!=null) { u.driveline.setLock(deviceName,command); return; }
        if(u.usesHydraulicDryNetwork()) {
            for(var channel:u.hydraulicDryChannels)if(channel.lock!=null && channel.coordinate.device().name().equals(deviceName)) {
                channel.lock.capacity(command); channel.lockCommand=command; return;
            }
            throw new IllegalArgumentException("Unknown differential lock");
        }
        if(!differentialLockName(drive,0).equals(deviceName))throw new IllegalArgumentException("Unknown differential lock");
        u.differentialLock.capacity(command); u.differentialLockCommand=command;
    }
    public double differentialLockCapacity(int drive,String deviceName) {
        Unit u=units[drive];
        if(u.driveline!=null)return u.driveline.lockCapacity(deviceName);
        if(u.usesHydraulicDryNetwork()) {
            for(var channel:u.hydraulicDryChannels)
                if(channel.lock!=null && channel.coordinate.device().name().equals(deviceName))return channel.capacity(u.splitCommand);
            throw new IllegalArgumentException("Unknown differential lock");
        }
        if(!differentialLockName(drive,0).equals(deviceName))throw new IllegalArgumentException("Unknown differential lock");
        return u.differentialLock.capacity(u.differentialLockCommand);
    }
    public boolean hasSplitClutch(int drive) { return units[drive].split != null; }
    public int rangeCount(int drive) { return units[drive].ranges.length; }
    public void setCvtAutomatic(int drive, boolean automatic) {
        if (units[drive].cvt == null) throw new IllegalArgumentException("Drive has no CVT");
        units[drive].cvtAutomatic = automatic;
    }
    public void setDualClutchChannel(int drive, int channel, int gear, double engagement) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        units[drive].dct.setChannel(channel, gear, engagement);
        units[drive].gearbox.reset();
        units[drive].externalGear = true;
    }
    public void releaseDualClutchControl(int drive) {
        if (units[drive].dct == null) throw new IllegalArgumentException("Drive has no dual clutch");
        units[drive].dct.releaseExternalControl();
        units[drive].gearbox.reset(); units[drive].externalGear = false;
    }
    public void requestShiftUp() { for (Unit unit : units) if (!unit.externalGear) unit.gearbox.shift(1); }
    public void requestShiftDown() { for (Unit unit : units) if (!unit.externalGear) unit.gearbox.shift(-1); }
    /** Physics-thread command; range 0 is authored high, range 1 authored low. */
    public void setRange(int driveIndex, int rangeIndex, int selection) {
        units[driveIndex].ranges[rangeIndex].select(selection);
    }
    public void setDifferentialLockRatio(int driveIndex,double command) {
        if(differentialLockCount(driveIndex)!=1)
            throw new IllegalArgumentException("Select a differential lock by device name when drive does not have exactly one lock");
        setDifferentialLockRatio(driveIndex,differentialLockName(driveIndex,0),command);
    }
    public double differentialLockCapacity(int driveIndex) {
        if(differentialLockCount(driveIndex)!=1)throw new IllegalArgumentException("Select a differential lock by device name");
        return differentialLockCapacity(driveIndex,differentialLockName(driveIndex,0));
    }
    public void setConverterLockup(int driveIndex, double command) {
        if (units[driveIndex].hydraulic == null) throw new IllegalArgumentException("Drive has no torque converter");
        if (!Double.isFinite(command) || command<0 || command>1) throw new IllegalArgumentException("Lockup command must be in [0,1]");
        units[driveIndex].lockupOverride = units[driveIndex].lockupCommand = command;
    }
    public void setCvtRatio(int driveIndex, double ratio) {
        if (units[driveIndex].cvt == null) throw new IllegalArgumentException("Drive has no CVT");
        if (units[driveIndex].cvtAutomatic) throw new IllegalArgumentException("Set tawamiCvtAutomatic=false before explicit ratio control");
        units[driveIndex].cvt.setRatio(ratio);
    }
    public double converterTurbineTorque(int drive) { return units[drive].hydraulicResult.turbineDriveTorque; }
    public double converterHousingTorque(int drive) { return units[drive].hydraulicResult.housingTorque; }
    HydrodynamicCouplingSolver.Parameters hydraulicParameters(int drive) { return units[drive].hydraulic; }
    double converterLockupTorque(int drive) { return units[drive].hydraulicResult.lockupTorque; }
    public double rangeRatio(int driveIndex, int rangeIndex) { return units[driveIndex].ranges[rangeIndex].ratio(); }
    /** Physics-thread command API for an explicitly controlled splitshaft. No controller is inferred.
     * Keep a nonfinite command invalid until replaced: silently turning NaN into zero hides faults. */
    public void setSplitClutchRatio(int driveIndex, double command) {
        Unit unit = units[driveIndex];
        if (unit.split == null) throw new IllegalArgumentException("Drive has no splitshaft");
        unit.splitCommand = Double.isFinite(command) ? Math.clamp(command, 0, 1) : Double.NaN;
    }
    public void solve(float dt, ElectricValues inputs) {
        if (!Float.isFinite(dt) || dt <= 0) return;
        setControls(axis(inputs.get(throttleId)), axis(inputs.get(clutchId)), inputs.get(starterId) > 0.5);
        brake = axis(inputs.get(brakeId));
        long up = event(inputs.get(upId)), down = event(inputs.get(downId));
        long upSteps = up >= consumedUp ? up - consumedUp : 0;
        long downSteps = down >= consumedDown ? down - consumedDown : 0;
        consumedUp = up;
        consumedDown = down;
        boolean driving = inputs.get(driverShiftId) > 0;
        for (Unit unit : units) {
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
                    throttle, pedal, axis(inputs.get(brakeId)));
        }
        solveDevices(dt, driving);
    }
    /** Package-local numerical reference only; no client command or electric input controls this. */
    void setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode supply,boolean torqueEnabled) {
        turboSupplyMode=java.util.Objects.requireNonNull(supply);
        turboTorqueEnabled=torqueEnabled;
    }
    private static long event(double value) { return Double.isFinite(value) && value > 0 ? (long) value : 0; }
    public void solve(float dt) {
        if (!Float.isFinite(dt) || dt <= 0) return;
        solveDevices(dt, false);
    }

    private void solveDevices(float dt, boolean driving) {
        for (Unit unit : units) {
            unit.effectiveSupplyMode=turboSupplyMode;
            boolean policy = driving && unit.shiftControllerActive;
            unit.shiftPolicyApplied = policy;
            unit.lockupCommand = Double.isNaN(unit.lockupOverride)
                    ? (policy ? unit.shiftController.lockup() : 0) : unit.lockupOverride;

            unit.effectiveThrottle = unit.externalControls ? unit.commandThrottle : policy ? unit.shiftController.throttle : throttle;
            unit.effectiveStarter = unit.externalControls ? unit.commandStarter : starter;
            float clutchPedal = unit.externalControls ? unit.commandPedal : policy ? unit.shiftController.pedal : pedal;
            unit.updateCvt(dt,unit.effectiveThrottle,vehicle);
            unit.prepareRatio();
            unit.effectivePedal = unit.electric != null ? 0
                    : unit.centrifugal == null ? clutchPedal : Math.max(clutchPedal,
                    unit.centrifugal.releasePedal(unit.engine.angularVelocity*30/Math.PI));
            unit.selectDryCapacity(turboTorqueEnabled);
            if (unit.driveline != null) { solveCoupledDriveline(unit,dt); continue; }
            if (unit.hydraulic != null) { solveHydraulic(unit,dt); continue; }
            if (unit.dct != null) { solveNonlinearDualClutch(unit, dt); continue; }
            if (unit.split != null || unit.center != null) { solveAxleCoupling(unit, dt); continue; }
            if (unit.lsd != null && unit.lsdEnabled) {
                solveLsd(unit, dt);
                continue;
            }
            double gear = unit.totalRatio();
            double outputSpeed = 0, inverseInertia = 0;
            boolean valid = true;
            for (int j = 0; j < unit.wheels.length; j++) {
                WheelLink wheel = unit.wheels[j];
                double jacobian = gear * wheel.ratio() * wheel.share();
                double inertia = vehicle.wheels.getRotationalInertia(wheel.wheelIndex());
                if (!(inertia > 0) || !Double.isFinite(inertia)) { valid = false; break; }
                outputSpeed += jacobian * vehicle.wheels.getAngularVelocity(wheel.wheelIndex());
                inverseInertia += jacobian * jacobian / inertia;
            }
            boolean connected = valid && gear != 0 && inverseInertia > 0 && Double.isFinite(inverseInertia);
            unit.electricCoupled = connected;
            float transfer = unit.clutch.solve(dt, unit.engine.angularVelocity, outputSpeed,
                    unit.parameters.inertia(), connected ? 1 / inverseInertia : 1, unit.effectivePedal, connected);
            advanceEngine(unit,dt,transfer);
            for (int j = 0; connected && j < unit.wheels.length; j++) {
                WheelLink wheel = unit.wheels[j];
                float torque = (float) (gear * wheel.ratio() * wheel.share() * transfer);
                vehicle.wheels.applyDriveTorque(wheel.wheelIndex(), torque);
                vehicle.wheels.applyDriveReaction(wheel.wheelIndex(), torque);
            }
            if (connected) for (TorsionMountReactionSolver reaction : unit.reactions)
                reaction.apply(vehicle.nodes, unit.reactionRatio(reaction), transfer);
            unit.transmittedTorque = transfer;
        }
        publish();
    }
    /** Fluid, parallel lockup and axle coupling share actual engine/hub inertias. */
    private void solveHydraulic(Unit u, float dt) {
        if(u.usesHydraulicDryNetwork()) { solveHydraulicDryNetwork(u,dt); return; }
        if (!Double.isFinite(u.splitCommand)) { couplingFailure(u); return; }
        boolean extra = u.lsdEnabled || u.axleViscous || u.split != null || u.center != null;
        double gear = u.totalRatio(), speed = 0, compliance = 0, cross = 0, axle = 0, axleResponse = 0;
        for (int i = 0; i < u.wheels.length; i++) {
            int w = u.wheels[i].wheelIndex();
            double inertia = vehicle.wheels.getDriveRotationalInertia(w);
            double velocity = vehicle.wheels.predictDriveAngularVelocity(w, dt);
            if (!(inertia > 1e-9) || !Double.isFinite(inertia) || !Double.isFinite(velocity)) { couplingFailure(u); return; }
            double a = gear * hydraulicOutputMap(u, i), b = extra ? u.splitMap[i] : 0;
            speed += a * velocity; compliance += a*a/inertia;
            axle += b*velocity; cross += a*b/inertia; axleResponse += b*b/inertia;
        }
        double m = HydrodynamicCouplingSolver.multiplier(u.engine.angularVelocity, speed, u.hydraulic);
        double inverseEngine = 1/u.parameters.inertia();
        double[] a = u.response, v = u.jointSlip;
        a[0] = inverseEngine + m*m*compliance; a[1] = a[3] = inverseEngine + m*compliance;
        a[4] = inverseEngine + compliance; a[2] = a[6] = -m*cross;
        a[5] = a[7] = -cross; a[8] = axleResponse;
        v[0] = u.engine.angularVelocity-m*speed; v[1] = u.engine.angularVelocity-speed; v[2] = axle;
        double capacity = 0, coefficient = 0, exponent = 1;
        boolean dry = true;
        if (extra) {
            dry = u.lsdEnabled || !u.splitViscous;
            capacity = u.differentialLock != null ? u.differentialLock.capacity(u.differentialLockCommand)
                    : u.splitCommand*u.splitCapacity;
            coefficient = u.splitCommand*u.splitViscosity; exponent = u.couplingExponent;
            if (u.lsdEnabled && u.differentialLock == null) {
                // Freeze LSD capacity from an open-path preview; never commit preview forces.
                double predicted = 0;
                if (gear != 0) {
                    try { HydrodynamicCouplingSolver.solve(dt, u.engine.angularVelocity, speed,
                            u.parameters.inertia(), compliance, u.lockupCommand, u.hydraulic, u.hydraulicResult); }
                    catch (IllegalArgumentException | ArithmeticException error) { couplingFailure(u); return; }
                    predicted = gear*u.lsd.carrierRatio()*u.hydraulicResult.turbineDriveTorque;
                }
                double carrierSpeed = 0;
                for (int i = 0; i < u.wheels.length; i++) carrierSpeed += u.wheels[i].ratio()*u.wheels[i].share()
                        *vehicle.wheels.predictDriveAngularVelocity(u.wheels[i].wheelIndex(),dt)/u.lsd.carrierRatio();
                capacity = LsdCouplingSolver.capacity(u.preload,u.driveCoef,u.coastCoef,predicted,carrierSpeed);
            }
        }
        try { MixedPassiveCouplingSolver.solve(dt, a, v, gear == 0 ? 0 : u.hydraulic.coefficient(),
                gear == 0 ? 0 : u.hydraulic.fluidTorqueCapacity(),
                gear == 0 ? 0 : u.hydraulic.lockupTorqueCapacity()*u.lockupCommand,
                dry, coefficient, exponent, capacity, u.hydraulicJoint); }
        catch (IllegalArgumentException | ArithmeticException error) { couplingFailure(u); return; }
        double fluid = u.hydraulicJoint.torque[0], lock = u.hydraulicJoint.torque[1], lambda = u.hydraulicJoint.torque[2];
        double input = fluid+lock, output = m*fluid+lock;
        if (!Float.isFinite((float)input) || !Double.isFinite(output)) { couplingFailure(u); return; }
        for (int i = 0; i < u.wheels.length; i++) {
            double torque = gear*hydraulicOutputMap(u,i)*output - (extra ? u.splitMap[i]*lambda : 0);
            if (!Float.isFinite((float)torque)) { couplingFailure(u); return; }
            u.splitWheelTorques[i] = (float)torque;
        }
        u.hydraulicResult.nextPumpAV = u.engine.angularVelocity-dt*inverseEngine*input;
        u.hydraulicResult.nextTurbineAV = speed+dt*(compliance*output-cross*lambda);
        advanceEngine(u,dt,input);
        for (int i = 0; i < u.wheels.length; i++)
            vehicle.wheels.applyDriveTorqueAndReaction(u.wheels[i].wheelIndex(),u.splitWheelTorques[i]);
        for (TorsionMountReactionSolver reaction : u.reactions)
            reaction.apply(vehicle.nodes,u.reactionRatio(reaction),output,lambda);
        u.hydraulicResult.fluidTorque = fluid; u.hydraulicResult.lockupTorque = lock;
        u.hydraulicResult.multiplier = m; u.hydraulicResult.pumpLoadTorque = input;
        u.hydraulicResult.turbineDriveTorque = output; u.hydraulicResult.housingTorque = (1-m)*fluid;
        u.hydraulicResult.fluidDissipationPower = u.hydraulicJoint.dissipationPower[0];
        u.hydraulicResult.lockupDissipationPower = u.hydraulicJoint.dissipationPower[1];
        u.transmittedTorque = (float)input;
    }

    /** One fluid channel shares the same implicit response matrix with the lockup and all dry branch locks. */
    private void solveHydraulicDryNetwork(Unit u,float dt) {
        if(!Double.isFinite(u.splitCommand)) { couplingFailure(u); return; }
        int count=2+u.hydraulicDryChannels.length;
        double gear=u.totalRatio(),speed=0,compliance=0;
        java.util.Arrays.fill(u.response,0); java.util.Arrays.fill(u.jointSlip,0);
        java.util.Arrays.fill(u.hydraulicCross,0);
        for(double[] row:u.hydraulicDryResponse)java.util.Arrays.fill(row,0);
        for(int i=0;i<u.wheels.length;i++) {
            int wheel=u.wheels[i].wheelIndex();
            double inertia=vehicle.wheels.getDriveRotationalInertia(wheel);
            double velocity=vehicle.wheels.predictDriveAngularVelocity(wheel,dt);
            if(!(inertia>1e-9)||!Double.isFinite(inertia)||!Double.isFinite(velocity)) { couplingFailure(u); return; }
            double output=gear*hydraulicOutputMap(u,i);
            speed+=output*velocity; compliance+=output*output/inertia;
            for(int channel=0;channel<u.hydraulicDryChannels.length;channel++) {
                double local=u.hydraulicDryChannels[channel].coordinate.wheels()[i];
                u.jointSlip[channel+2]+=local*velocity;
                u.hydraulicCross[channel]+=output*local/inertia;
                for(int other=0;other<u.hydraulicDryChannels.length;other++)
                    u.hydraulicDryResponse[channel][other]+=local*u.hydraulicDryChannels[other].coordinate.wheels()[i]/inertia;
            }
        }
        double multiplier=HydrodynamicCouplingSolver.multiplier(u.engine.angularVelocity,speed,u.hydraulic);
        double inverseEngine=1/u.parameters.inertia();
        u.jointSlip[0]=u.engine.angularVelocity-multiplier*speed;
        u.jointSlip[1]=u.engine.angularVelocity-speed;
        u.response[0]=inverseEngine+multiplier*multiplier*compliance;
        u.response[1]=u.response[count]=inverseEngine+multiplier*compliance;
        u.response[count+1]=inverseEngine+compliance;
        for(int channel=0;channel<u.hydraulicDryChannels.length;channel++) {
            int row=channel+2;
            double cross=u.hydraulicCross[channel];
            u.response[row]=-multiplier*cross; u.response[row*count]=-multiplier*cross;
            u.response[count+row]=-cross; u.response[row*count+1]=-cross;
            for(int other=0;other<u.hydraulicDryChannels.length;other++)
                u.response[row*count+other+2]=u.hydraulicDryResponse[channel][other];
        }
        u.hydraulicDryCapacities[0]=gear==0?0:u.hydraulic.lockupTorqueCapacity()*u.lockupCommand;
        for(int channel=0;channel<u.hydraulicDryChannels.length;channel++)
            u.hydraulicDryCapacities[channel+1]=u.hydraulicDryChannels[channel].capacity(u.splitCommand);
        try {
            MixedPassiveCouplingSolver.solveFluidWithDryChannels(dt,count,u.response,u.jointSlip,
                    gear==0?0:u.hydraulic.coefficient(),gear==0?0:u.hydraulic.fluidTorqueCapacity(),
                    u.hydraulicDryCapacities,u.hydraulicJoint);
        } catch(IllegalArgumentException|ArithmeticException error) { couplingFailure(u); return; }
        double fluid=u.hydraulicJoint.torque[0],lock=u.hydraulicJoint.torque[1],output=multiplier*fluid+lock;
        double input=fluid+lock;
        if(!Float.isFinite((float)input)||!Double.isFinite(output)) { couplingFailure(u); return; }
        for(int i=0;i<u.wheels.length;i++) {
            double torque=gear*hydraulicOutputMap(u,i)*output;
            for(int channel=0;channel<u.hydraulicDryChannels.length;channel++)
                torque-=u.hydraulicDryChannels[channel].coordinate.wheels()[i]*u.hydraulicJoint.torque[channel+2];
            if(!Float.isFinite((float)torque)) { couplingFailure(u); return; }
            u.splitWheelTorques[i]=(float)torque;
        }
        double turbineAcceleration=compliance*output;
        for(int channel=0;channel<u.hydraulicDryChannels.length;channel++)
            turbineAcceleration-=u.hydraulicCross[channel]*u.hydraulicJoint.torque[channel+2];
        u.hydraulicResult.nextPumpAV=u.engine.angularVelocity-dt*inverseEngine*input;
        u.hydraulicResult.nextTurbineAV=speed+dt*turbineAcceleration;
        advanceEngine(u,dt,input);
        for(int i=0;i<u.wheels.length;i++)vehicle.wheels.applyDriveTorqueAndReaction(u.wheels[i].wheelIndex(),u.splitWheelTorques[i]);
        for(int r=0;r<u.reactions.length;r++) {
            TorsionMountReactionSolver reaction=u.reactions[r];
            double moment=u.reactionRatio(reaction)*u.hydraulicReactionMainFactors[r]*output;
            for(int channel=0;channel<u.hydraulicDryChannels.length;channel++)
                moment+=u.hydraulicReactionFactors[r][channel]*u.hydraulicJoint.torque[channel+2];
            reaction.applyInputTorque(vehicle.nodes,moment);
        }
        u.hydraulicResult.fluidTorque=fluid; u.hydraulicResult.lockupTorque=lock;
        u.hydraulicResult.multiplier=multiplier; u.hydraulicResult.pumpLoadTorque=input;
        u.hydraulicResult.turbineDriveTorque=output; u.hydraulicResult.housingTorque=(1-multiplier)*fluid;
        u.hydraulicResult.fluidDissipationPower=u.hydraulicJoint.dissipationPower[0];
        u.hydraulicResult.lockupDissipationPower=u.hydraulicJoint.dissipationPower[1];
        u.transmittedTorque=(float)input;
    }
    private static double hydraulicOutputMap(Unit u, int i) {
        return u.split != null || u.center != null ? u.couplingRatio*u.primaryMap[i]
                : u.wheels[i].ratio()*u.wheels[i].share();
    }
    /** All linear DCT graphs and composed dry graphs use the same compiled channel map. */
    private void solveCoupledDriveline(Unit u,float dt) {
        CoupledDriveline network=u.driveline;
        double range=u.rangePrefix[u.ranges.length];
        double g0=u.totalRatio(),g1=0,e0=g0==0?0:1-u.effectivePedal,e1=0;
        if(u.dct!=null) {
            u.dct.select(u.gearbox.index()); u.dct.step(dt);
            if(range!=u.dctRangeProduct)network.clearMainMemory();
            u.dctRangeProduct=range;
            for(int i=0;i<2;i++)if(u.dctGeneration[i]!=u.dct.generation(i)) {
                network.clearMainMemory(i); u.dctGeneration[i]=u.dct.generation(i);
            }
            g0=u.dct.ratio(0)*range; g1=u.dct.ratio(1)*range;
            e0=u.dct.engagement(0)*(1-u.effectivePedal); e1=u.dct.engagement(1)*(1-u.effectivePedal);
        }
        try {
            network.solve(vehicle,dt,u.engine.angularVelocity,u.parameters.inertia(),g0,g1,e0,e1,u.effectiveDryCapacity,u.splitCommand);
        } catch(IllegalArgumentException | ArithmeticException failure) { couplingFailure(u); return; }
        double load=network.preparedLoad();
        if(!Float.isFinite((float)load)) { couplingFailure(u); return; }
        network.commit();
        u.committedDctTorque[0]=network.torque[0];
        u.committedDctTorque[1]=u.dct==null?0:network.torque[1];
        advanceEngine(u,dt,load);
        for(int i=0;i<u.wheels.length;i++)vehicle.wheels.applyDriveTorqueAndReaction(u.wheels[i].wheelIndex(),network.wheelTorque[i]);
        for(int i=0;i<u.reactions.length;i++) {
            var reaction=u.reactions[i];
            double main=u.dct==null?u.reactionRatio(reaction)*load:
                    (u.dct.ratio(0)*network.torque[0]+u.dct.ratio(1)*network.torque[1])*u.rangePrefix[reaction.rangeDepth()];
            reaction.applyInputTorque(vehicle.nodes,network.reactionTorque(i,main));
        }
        u.transmittedTorque=(float)load;
    }
    /** Specialized nonlinear central damper: two elastic channels and one power-law channel. */
    private void solveNonlinearDualClutch(Unit u, float dt) {
        if (!Double.isFinite(u.splitCommand)) { couplingFailure(u); return; }
        u.dct.select(u.gearbox.index()); u.dct.step(dt);
        double range = u.rangePrefix[u.ranges.length];
        if (range != u.dctRangeProduct) java.util.Arrays.fill(u.jointAngle,0);
        u.dctRangeProduct = range;
        for (int i = 0; i < 2; i++) if (u.dctGeneration[i] != u.dct.generation(i)) {
            u.jointAngle[i] = 0; u.dctGeneration[i] = u.dct.generation(i);
        }
        double g0 = u.dct.ratio(0)*range, g1 = u.dct.ratio(1)*range;
        final int n = 3;
        java.util.Arrays.fill(u.response,0); java.util.Arrays.fill(u.jointSlip,0);
        u.response[0] = u.response[n+1] = u.response[1] = u.response[n] = 1/u.parameters.inertia();
        u.jointSlip[0] = u.jointSlip[1] = u.engine.angularVelocity;
        for (int i = 0; i < u.wheels.length; i++) {
            int w = u.wheels[i].wheelIndex();
            double inertia = vehicle.wheels.getDriveRotationalInertia(w);
            double speed = vehicle.wheels.predictDriveAngularVelocity(w,dt);
            if (!(inertia > 1e-9) || !Double.isFinite(inertia) || !Double.isFinite(speed)) { couplingFailure(u); return; }
            double map = u.split != null ? u.couplingRatio*u.primaryMap[i] : u.wheels[i].ratio()*u.wheels[i].share();
            double a0 = g0*map, a1 = g1*map, b = u.splitMap[i];
            u.jointSlip[0] -= a0*speed; u.jointSlip[1] -= a1*speed;
            u.response[0] += a0*a0/inertia; u.response[1] += a0*a1/inertia;
            u.response[n] += a1*a0/inertia; u.response[n+1] += a1*a1/inertia;
            u.jointSlip[2] += b*speed;
            u.response[2] -= a0*b/inertia; u.response[6] -= a0*b/inertia;
            u.response[5] -= a1*b/inertia; u.response[7] -= a1*b/inertia;
            u.response[8] += b*b/inertia;
        }
        for (int i = 0; i < 2; i++) {
            double e = u.dct.engagement(i)*(1-u.effectivePedal);
            u.jointCapacity[i] = e*u.effectiveDryCapacity;
            double nextStiffness = e*u.dctStiffness;
            u.jointAngle[i] = JointCouplingSolver.rebaseAngleForStiffness(u.jointAngle[i],u.jointStiffness[i],nextStiffness);
            u.jointStiffness[i] = nextStiffness;
            u.jointDamping[i] = e*2*u.dctDamping*Math.sqrt(u.dctStiffness/u.response[i*n+i]);
            u.jointDry[i] = false;
        }
        try {
            u.jointCapacity[2] = u.splitCommand*u.splitCapacity;
            u.jointDamping[2] = u.splitCommand*u.splitViscosity;
            NonlinearJointCouplingSolver.solve(dt,u.response,u.jointSlip,u.jointStiffness,u.jointDamping,
                    u.jointCapacity,u.jointAngle,u.jointDamping[2],u.couplingExponent,u.nonlinearJoint);
            for (int i=0;i<3;i++) {
                u.joint.torque[i]=u.nonlinearJoint.torque[i];
                u.joint.nextAngle[i]=u.nonlinearJoint.nextAngle[i];
            }
        } catch (IllegalArgumentException | ArithmeticException failure) { couplingFailure(u); return; }
        double weighted = g0*u.joint.torque[0]+g1*u.joint.torque[1], lambda = u.joint.torque[2];
        double load = u.joint.torque[0]+u.joint.torque[1];
        if (!Float.isFinite((float)load)) { couplingFailure(u); return; }
        for (int i = 0; i < u.wheels.length; i++) {
            double map = u.split != null ? u.couplingRatio*u.primaryMap[i] : u.wheels[i].ratio()*u.wheels[i].share();
            double torque = map*weighted-u.splitMap[i]*lambda;
            if (!Float.isFinite((float)torque)) { couplingFailure(u); return; }
            u.splitWheelTorques[i] = (float)torque;
        }
        for (int i = 0; i < n; i++) u.jointAngle[i] = u.joint.nextAngle[i];
        u.committedDctTorque[0]=u.joint.torque[0]; u.committedDctTorque[1]=u.joint.torque[1];
        advanceEngine(u,dt,load);
        for (int i = 0; i < u.wheels.length; i++) vehicle.wheels.applyDriveTorqueAndReaction(u.wheels[i].wheelIndex(),u.splitWheelTorques[i]);
        for (TorsionMountReactionSolver reaction:u.reactions) {
            double local = (u.dct.ratio(0)*u.joint.torque[0]+u.dct.ratio(1)*u.joint.torque[1])*u.rangePrefix[reaction.rangeDepth()];
            reaction.apply(vehicle.nodes,1,local,lambda);
        }
        u.transmittedTorque = (float)load;
    }
    private void solveLsd(Unit unit, float dt) {
        LsdLink lsd = unit.lsd;
        WheelLink left = unit.wheels[lsd.leftLink()], right = unit.wheels[lsd.rightLink()];
        double jl = vehicle.wheels.getDriveRotationalInertia(left.wheelIndex());
        double jr = vehicle.wheels.getDriveRotationalInertia(right.wheelIndex());
        if (!(jl > 1e-9) || !(jr > 1e-9) || !Double.isFinite(jl) || !Double.isFinite(jr)) { lsdFailure(unit); return; }
        double wl = vehicle.wheels.predictDriveAngularVelocity(left.wheelIndex(), dt);
        double wr = vehicle.wheels.predictDriveAngularVelocity(right.wheelIndex(), dt);
        double dl = lsd.leftRatio(), dr = lsd.rightRatio();
        double gear = unit.totalRatio(), carrierRatio = gear * lsd.carrierRatio();
        double al = carrierRatio * dl * .5, ar = carrierRatio * dr * .5;
        double drivenSpeed = al * wl + ar * wr;
        double invOutput = al*al/jl + ar*ar/jr;
        double gcc = 1 / unit.parameters.inertia() + invOutput;
        double gcd = -al*dl/jl + ar*dr/jr;
        double gdd = dl*dl/jl + dr*dr/jr;
        boolean connected = gear != 0;
        double prediction = unit.clutch.predict(dt, unit.engine.angularVelocity, drivenSpeed,
                unit.parameters.inertia(), connected ? 1/invOutput : 1, unit.effectivePedal, connected);
        double c = unit.differentialLock != null ? unit.differentialLock.capacity(unit.differentialLockCommand) : LsdCouplingSolver.capacity(unit.preload, unit.driveCoef, unit.coastCoef,
                carrierRatio * prediction, .5 * (dl * vehicle.wheels.getAngularVelocity(left.wheelIndex())
                + dr * vehicle.wheels.getAngularVelocity(right.wheelIndex())));
        double slip = unit.engine.angularVelocity - drivenSpeed;
        if (!unit.clutch.solveWithDifferential(dt, slip, dl*wl-dr*wr, gcc, gcd, gdd, unit.effectivePedal, connected, c)) {
            lsdFailure(unit);
            return;
        }
        float transfer = unit.clutch.coupledClutchTorque();
        double lambda = unit.clutch.couplingTorque();
        double tl = al * transfer - dl * lambda, tr = ar * transfer + dr * lambda;
        if (!Float.isFinite((float) tl) || !Float.isFinite((float) tr)) { lsdFailure(unit); return; }
        unit.clutch.commitCoupled();
        advanceEngine(unit,dt,transfer);
        vehicle.wheels.applyDriveTorqueAndReaction(left.wheelIndex(), (float) tl);
        vehicle.wheels.applyDriveTorqueAndReaction(right.wheelIndex(), (float) tr);
        for (TorsionMountReactionSolver reaction : unit.reactions) reaction.apply(vehicle.nodes, unit.reactionRatio(reaction), transfer, lambda);
        unit.transmittedTorque = transfer;
    }
    private void solveAxleCoupling(Unit unit, float dt) {
        if (!Double.isFinite(unit.splitCommand)) { couplingFailure(unit); return; }
        double gear = unit.totalRatio(), r = gear * unit.couplingRatio;
        double primarySpeed = 0, secondarySlip = 0;
        double gcc = 1 / unit.parameters.inertia(), gcd = 0, gdd = 0;
        for (int i = 0; i < unit.wheels.length; i++) {
            int w = unit.wheels[i].wheelIndex();
            double j = vehicle.wheels.getDriveRotationalInertia(w);
            if (!(j > 1e-9) || !Double.isFinite(j)) { couplingFailure(unit); return; }
            double speed = vehicle.wheels.predictDriveAngularVelocity(w, dt);
            // B_c=[1,-R*a], B_s=[0,p-s]. a=p for splitshaft, or f*p+(1-f)*s for center.
            // There is no intermediate rotor:
            // these Jacobians map the two slips directly onto engine and actual hub DOFs.
            double a = r * unit.primaryMap[i], b = unit.splitMap[i];
            primarySpeed += a * speed;
            secondarySlip += b * speed;
            gcc += a*a/j;
            gcd -= a*b/j;
            gdd += b*b/j;
        }
        double capacity = unit.differentialLock==null ? unit.splitCommand * unit.splitCapacity : unit.differentialLock.capacity(unit.differentialLockCommand);
        double coefficient = unit.splitCommand * unit.splitViscosity;
        boolean solved = unit.center != null && unit.splitViscous ? unit.clutch.solveWithCenter(dt,
                unit.engine.angularVelocity - primarySpeed, secondarySlip, gcc, gcd, gdd,
                unit.effectivePedal, gear != 0, capacity, coefficient, unit.couplingExponent)
                : unit.clutch.solveWithSplit(dt, unit.engine.angularVelocity - primarySpeed, secondarySlip,
                gcc, gcd, gdd, unit.effectivePedal, gear != 0, capacity, unit.splitViscous, coefficient);
        if (!solved) {
            couplingFailure(unit); return;
        }
        float tau = unit.clutch.coupledClutchTorque();
        double lambda = unit.clutch.couplingTorque();
        // Validate every mapped torque before committing either elastic memory or forces.
        // Wheels receive forces once; their velocities are integrated later by the soft body.
        for (int i = 0; i < unit.wheels.length; i++) {
            double torque = r * unit.primaryMap[i] * tau - unit.splitMap[i] * lambda;
            if (!Float.isFinite((float) torque)) { couplingFailure(unit); return; }
            unit.splitWheelTorques[i] = (float) torque;
        }
        unit.clutch.commitCoupled();
        advanceEngine(unit,dt,tau);
        for (int i = 0; i < unit.wheels.length; i++)
            vehicle.wheels.applyDriveTorqueAndReaction(unit.wheels[i].wheelIndex(), unit.splitWheelTorques[i]);
        for (TorsionMountReactionSolver reaction : unit.reactions) reaction.apply(vehicle.nodes, unit.reactionRatio(reaction), tau, lambda);
        unit.transmittedTorque = tau;
    }
    private void lsdFailure(Unit unit) { couplingFailure(unit); }
    private void couplingFailure(Unit unit) {
        unit.transmittedTorque = 0;
        if (unit.hydraulic != null) unit.hydraulicResult.clear();
        java.util.Arrays.fill(unit.committedDctTorque,0);
        // No hot-loop allocation; report an invalid response once per drive until reset.
        if (!unit.failed) System.err.println("[powertrain] Coupled drive stopped for this substep: invalid command, inertia or nonfinite response");
        unit.failed = true;
    }
    /** Shared post-transfer combustion step; current gain influences the next coupling solve.
     * Transfer solvers use beginning engine omega, not a second combustion prediction. */
    private void advanceEngine(Unit unit,double dt,double load) {
        if (unit.electric != null) {
            unit.electric.step(unit.engine, dt, unit.effectiveThrottle, brake, load, unit.torqueFactor,
                    unit.electricCoupled && unit.selectedRatio() != 0);
            return;
        }
        if(unit.supercharger!=null && unit.scActive) {
            try {
                unit.supercharger.step(dt,unit.effectiveThrottle,unit.effectiveStarter,load,unit.torqueFactor);
                return;
            } catch(RuntimeException failure) {
                unit.scActive=false;unit.scDiagnostic="SC disabled until reset: "+failure.getMessage();
            }
        }
        if (unit.turboObserver==null) {
            NaturallyAspiratedEngineSolver.advance(NaturallyAspiratedEngineSolver.prepare(unit.engine,unit.parameters,dt,unit.effectiveThrottle,
                    unit.effectiveStarter,load,unit.torqueFactor));
        } else {
            unit.turboObserver.step(dt,unit.effectiveThrottle,unit.effectiveStarter,load,unit.torqueFactor,
                    unit.gearbox.index(),unit.dct!=null && unit.dct.externalControl(),unit.parameters.limiterMode(),unit.effectiveSupplyMode,turboTorqueEnabled);
        }
    }
    private void releaseTurboObservers() {
        for (Unit unit : units) {
            if(unit.turboObserver!=null)unit.turboObserver.clear();
            if(unit.supercharger!=null)unit.supercharger.clear();
        }
    }
    private void publish() {
        targetInputRPM=selectedSlipRPM=clutchNominalCapacity=maxTreadSpeed=Float.NaN;clutchCapacitySource="n/a";
        turboSupplyType=turboSupplyMode.name();
        turboTorqueType=turboTorqueEnabled?"NA FALLBACK":"OFF";
        turboCombustionGain=1;scPressure=0;scGain=1;scObservation="not equipped";
        electricDrive=false;electricMotorTorque=0;
        batterySoc=batteryChargeKWh=batteryCapacityKWh=Float.NaN;
        if (units.length == 0) { rpm = actualThrottle = clutchTorque = combustionTorque = activeRatio = turboAngularVelocity = limiterCutFraction = 0; limiterType="HARD"; turboPressurePSI=turboPressureTargetPSI=turboSignedCurvePSI=Float.NaN; running = limiting = false; gearName = "N"; turboObservation = "no turbo observer"; return; }
        Unit first = units[0];
        drivingShiftDisplay = first.shiftController == null ? "" : first.shiftController.sport()
                ? (first.shiftController.atShifting() ? "S · Shifting" : first.shiftController.holding() ? "S · Hold" : "S")
                : (first.shiftController.atShifting() ? "M · Shifting" : first.shiftController.clutchAssist() ? "M · Auto clutch" : "M");
        scPressure=(float)superchargerPressurePSI(0);scGain=(float)superchargerAppliedCombustionGain(0);scObservation=superchargerDiagnostic(0);
        clutchNominalCapacity=(float)first.effectiveDryCapacity;
        clutchCapacitySource=first.hydraulic!=null?"fluid":first.centrifugal!=null?"centrifugal":first.authoredDryCapacity?"authored":first.effectiveDryCapacity>first.nominalDryCapacity?"boost reserve default":"NA reserve default";
        double output=0,tread=0;
        for(int i=0;i<first.wheels.length;i++) {
            WheelLink w=first.wheels[i];double omega=vehicle.wheels.getAngularVelocity(w.wheelIndex());
            double map=first.outputMap(i);
            output+=map*omega;
            tread=Math.max(tread,Math.abs(omega)*vehicle.wheels.tireRadius[w.wheelIndex()]);
        }
        maxTreadSpeed=(float)tread;
        // Reuse complete labels: publish runs every physics substep.
        if(first.hydraulic!=null)
            clutchCapacitySource=first.authoredDryCapacity?"lockup authored":first.effectiveDryCapacity>first.nominalDryCapacity?"lockup boost reserve default":"lockup NA reserve default";
        else if(first.centrifugal!=null)
            clutchCapacitySource=first.authoredDryCapacity?"centrifugal authored":first.effectiveDryCapacity>first.nominalDryCapacity?"centrifugal boost reserve default":"centrifugal NA reserve default";
        if(first.hydraulic==null&&first.totalRatio()!=0&&!(first.dct!=null&&first.dct.externalControl())) {
            double target=first.totalRatio()*output*30/Math.PI;
            targetInputRPM=(float)target;
            selectedSlipRPM=(float)(first.engine.angularVelocity*30/Math.PI-target);
        }
        if(first.turboObserver!=null) {
            turboCombustionGain=(float)first.turboObserver.lastCombustionGain();
            if(turboTorqueEnabled&&first.turboObserver.active())turboTorqueType="ON";
        }
        rpm = (float) (first.engine.angularVelocity * 30 / Math.PI);
        actualThrottle = (float) first.engine.actualThrottle;
        combustionTorque = (float) first.engine.combustionTorque;
        clutchTorque = first.transmittedTorque;
        activeRatio = (float) first.totalRatio();
        running = first.engine.running;
        limiting = first.engine.limiterActive;
        limiterCutFraction=(float)first.engine.limiterCutFraction;
        limiterType=first.parameters.limiterMode().name();
        if (first.electric != null) {
            electricDrive=true;
            electricMotorTorque=(float)first.engine.combustionTorque;
            batterySoc=(float)first.electric.stateOfCharge();
            batteryChargeKWh=(float)first.electric.chargeKWh();
            batteryCapacityKWh=(float)first.electric.capacityKWh();
            String label=first.gearbox.label();
            gearName="1".equals(label)?"D":label;
        } else {
            gearName = first.dct != null && first.dct.externalControl() ? "EXT"
                    : first.shiftPolicyApplied ? first.shiftController.displayedGear() : first.gearbox.label();
        }
        turboAngularVelocity = (float)turboObservedAngularVelocity(0);
        turboPressureTargetPSI = (float)turboObservedPressureTargetPSI(0);
        turboPressurePSI = (float)turboObservedPressurePSI(0);
        turboSignedCurvePSI = (float)turboObservedSignedCurvePSI(0);
        turboObservation = observationDiagnostic(first);
    }
    public void reset() {
        turboTorqueEnabled=true;
        turboSupplyMode=ProjectTurboPreparedDriver.SupplyMode.REQUEST;
        for (ElectricMotorSolver.Battery battery : batteries.values()) battery.reset();
        for (Unit unit : units) {
            unit.effectiveSupplyMode=turboSupplyMode;
            unit.effectiveDryCapacity=unit.nominalDryCapacity;
            unit.hydraulic=unit.nominalHydraulic;
            unit.electricCoupled=true;
            if(unit.electric!=null) unit.electric.reset(unit.engine);
            else if(unit.supercharger!=null) {
                unit.supercharger.reset();unit.scActive=true;unit.scDiagnostic="project SC enabled automatically";
            }
            else if (unit.turboObserver==null) NaturallyAspiratedEngineSolver.reset(unit.engine, unit.parameters);
            else unit.turboObserver.reset(0);
            if (unit.shiftController != null) unit.shiftController.reset();
            unit.shiftControllerActive = unit.shiftPolicyApplied = false;
            unit.lockupOverride = Double.NaN;
            unit.gearbox.reset(); if(unit.electric!=null) unit.gearbox.select(2);
            unit.resetRanges(); unit.clutch.reset(); unit.resetDualClutch(); unit.transmittedTorque = 0; unit.failed = false;
            unit.externalControls = unit.externalGear = false;
            unit.commandThrottle = unit.commandPedal = unit.effectiveThrottle = 0;
            unit.commandStarter = unit.effectiveStarter = false; unit.torqueFactor = 1;
            unit.cvtAutomatic = unit.initialCvtAutomatic;
            unit.splitCommand = unit.initialSplitCommand;
            if(unit.driveline!=null)unit.driveline.reset();
            if (unit.differentialLock!=null) unit.differentialLockCommand=unit.differentialLock.initialCommand();
            for(var channel:unit.hydraulicDryChannels)channel.reset();
        }
        throttle = pedal = 0; starter = false;
        consumedUp = event(vehicle.electrics.get(upId)); consumedDown = event(vehicle.electrics.get(downId));
        publish();
    }
    public void clear() { vehicleController = Map.of(); drivingShiftDisplay = ""; releaseTurboObservers(); pending.clear(); pendingTurbo.clear(); pendingSupercharger.clear(); inputDevices = List.of(); units = new Unit[0]; batteries = Map.of(); configurationDiagnostics = List.of(); diagnostic = "no powertrain data"; reset(); }
    public String diagnostic() { return diagnostic; }
    public List<String> configurationDiagnostics() { return configurationDiagnostics; }
    public boolean isElectricDrive() { return electricDrive; }
    public float debugElectricMotorTorque() { return electricMotorTorque; }
    public float debugBatterySOC() { return batterySoc; }
    public float debugBatteryChargeKWh() { return batteryChargeKWh; }
    public float debugBatteryCapacityKWh() { return batteryCapacityKWh; }
    public boolean debugRunning() { return running; }
    /** Resolved setup declarations for local configuration inspection; never live mechanical state. */
    public List<Device> inputDevices() { return inputDevices; }
    public int driveCount() { return units.length; }
    public int mountedReactionCount() {
        int count = 0;
        for (Unit unit : units) count += unit.reactions.length;
        return count;
    }
    public NaturallyAspiratedEngineSolver.State engineState(int index) { return units[index].engine; }
    public double dualClutchTorque(int drive, int channel) { return units[drive].committedDctTorque[channel]; }
    public double dualClutchRatio(int drive, int channel) { return units[drive].dct.ratio(channel); }
    public double dualClutchEngagement(int drive, int channel) { return units[drive].dct.engagement(channel); }
    public double dualClutchElasticEnergy(int drive) {
        var unit=units[drive];
        if(unit.driveline!=null)return unit.driveline.elasticEnergy();
        return .5*(unit.jointStiffness[0]*unit.jointAngle[0]*unit.jointAngle[0]
                +unit.jointStiffness[1]*unit.jointAngle[1]*unit.jointAngle[1]);
    }
    public float debugEngineRPM() { return rpm; }
    public float debugTurboAngularVelocity() { return turboAngularVelocity; }
    public float debugTurboPressureTargetPSI() { return turboPressureTargetPSI; }
    public float debugTurboPressurePSI() { return turboPressurePSI; }
    public float debugTurboSignedCurvePSI() { return turboSignedCurvePSI; }
    /** Chosen project observation control, not a physical exhaust channel. */
    public String debugTurboSupplyMode() { return turboSupplyType; }
    public String debugTurboTorqueMode() { return turboTorqueType; }
    public float debugTurboTorqueGain() { return turboCombustionGain; }
    public float debugTargetInputRPM() { return targetInputRPM; }
    public float debugSelectedSlipRPM() { return selectedSlipRPM; }
    public float debugClutchNominalCapacity() { return clutchNominalCapacity; }
    public String debugClutchCapacitySource() { return clutchCapacitySource; }
    public float debugMaxTreadSpeedMps() { return maxTreadSpeed; }
    public double turboAppliedCombustionGain(int drive) { return units[drive].turboObserver==null?1:units[drive].turboObserver.lastCombustionGain(); }
    public String debugTurboObservation() { return turboObservation; }
    public float debugThrottle() { return throttle; }
    public float debugActualThrottle() { return actualThrottle; }
    public boolean debugEngineLimiting() { return limiting; }
    public float debugEngineLimiterCutFraction() { return limiterCutFraction; }
    public String debugEngineLimiterType() { return limiterType; }
    public float debugClutchTorque() { return clutchTorque; }
    public float debugCombustionTorque() { return combustionTorque; }
    public float debugClutchEngagement() {
        if (units.length == 0) return 0;
        Unit u=units[0];
        if (u.dct != null) return (float)((u.dct.engagement(0)+u.dct.engagement(1))*(1-u.effectivePedal));
        if (activeRatio == 0) return 0;
        if (u.hydraulic != null) return (float)u.lockupCommand;
        return 1-u.effectivePedal;
    }
    public String debugCurrentGearName() { return gearName; }
    public String drivingShiftDisplay() { return drivingShiftDisplay; }
    public boolean defaultSportMode() {
        return units.length > 0 && units[0].shiftController != null
                && units[0].shiftController.defaultsToSport();
    }
    public float debugActiveRatio() { return activeRatio; }
    /** Downstream gearing on the first driven wheel path, excluding differential torque share. */
    public float debugFinalDriveRatio() { return units.length == 0 ? 0 : (float) units[0].wheels[0].ratio(); }

    private static double number(Map<String,Object> parameters, String name, double fallback) {
        Object value = parameters.get(name);
        if (value == null) return fallback;
        if (!(value instanceof Number n) || !Double.isFinite(n.doubleValue())) throw new IllegalArgumentException("Invalid " + name);
        return n.doubleValue();
    }
    private static double[] curve(Object value, double maxRPM, int column) {
        if (value instanceof Number n) return column == 0 ? new double[]{0, maxRPM} : new double[]{n.doubleValue(), n.doubleValue()};
        if (!(value instanceof List<?> rows)) throw new IllegalArgumentException("Missing torque curve");
        int offset = !rows.isEmpty() && rows.getFirst() instanceof List<?> first && !first.isEmpty() && first.getFirst() instanceof String ? 1 : 0;
        double[] result = new double[rows.size() - offset];
        for (int i = offset; i < rows.size(); i++) result[i - offset] = ((Number) ((List<?>) rows.get(i)).get(column)).doubleValue();
        return result;
    }
    private static final java.util.Set<String> INERTIAL_COUPLINGS = java.util.Set.of("dctGearbox","centrifugalClutch","torqueConverter");
    private static final class Unit {
        final String name;
        ProjectTurboPreparedDriver turboObserver;
        ProjectSuperchargerPreparedDriver supercharger;
        boolean scActive;
        String scDiagnostic="not equipped";
        String turboDiagnostic = "no turbo observer";
        boolean externalControls, externalGear;
        float commandThrottle, commandPedal, effectiveThrottle;
        boolean commandStarter, effectiveStarter;
        double torqueFactor = 1;
        final NaturallyAspiratedEngineSolver.State engine = new NaturallyAspiratedEngineSolver.State();
        final NaturallyAspiratedEngineSolver.Parameters parameters;
        final ElectricMotorSolver electric;
        boolean electricCoupled = true;
        ProjectTurboPreparedDriver.SupplyMode effectiveSupplyMode=ProjectTurboPreparedDriver.SupplyMode.REQUEST;
        final ManualGearboxSolver gearbox;
        final DrivingShiftController shiftController;
        boolean shiftControllerActive, shiftPolicyApplied;
        final double[] rollingSpeed = new double[1];
        final CentrifugalClutchPolicy centrifugal;
        float effectivePedal;
        final CvtRatioSelector cvt;
        boolean cvtAutomatic;
        final boolean initialCvtAutomatic;
        final double cvtLowRpm, cvtHighRpm;
        HydrodynamicCouplingSolver.Parameters hydraulic;
        final HydrodynamicCouplingSolver.Parameters nominalHydraulic;
        HydrodynamicCouplingSolver.Parameters boostedHydraulic;
        final MixedPassiveCouplingSolver.Workspace hydraulicJoint = new MixedPassiveCouplingSolver.Workspace();
        final HydrodynamicCouplingSolver.Result hydraulicResult = new HydrodynamicCouplingSolver.Result();
        double lockupCommand, lockupOverride = Double.NaN;
        final DualClutchSelector dct;
        final double dctCapacity, dctStiffness, dctDamping;
        final JointCouplingSolver.Workspace joint = new JointCouplingSolver.Workspace();
        final NonlinearJointCouplingSolver.Workspace nonlinearJoint = new NonlinearJointCouplingSolver.Workspace();
        final double[] response = new double[JointCouplingSolver.MAX_CHANNELS*JointCouplingSolver.MAX_CHANNELS],
                jointSlip = new double[JointCouplingSolver.MAX_CHANNELS],
                jointStiffness = new double[3], jointDamping = new double[3], jointCapacity = new double[3],
                jointAngle = new double[3];
        final boolean[] jointDry = new boolean[3];
        final long[] dctGeneration = new long[2];
        final double[] committedDctTorque = new double[2];
        double dctRangeProduct = Double.NaN;
        final RangeBoxSolver[] ranges;
        final double[] rangePrefix;
        double previousRatio = Double.NaN;
        final FrictionClutchSolver clutch;
        final WheelLink[] wheels;
        final TorsionMountReactionSolver[] reactions;
        final HydraulicDryChannel[] hydraulicDryChannels;
        final double[] hydraulicDryCapacities, hydraulicCross;
        final double[][] hydraulicReactionFactors, hydraulicDryResponse;
        final double[] hydraulicReactionMainFactors;
        final LsdLink lsd;
        final DifferentialLockPolicy differentialLock;
        double differentialLockCommand;
        final double preload, driveCoef, coastCoef;
        final boolean lsdEnabled, axleViscous;
        final SplitLink split;
        final CenterLink center;
        final BranchCarrierLink branchCarrier;
        final CoupledDriveline driveline;
        final double couplingRatio, couplingExponent;
        // Dry transfer capacity, or the parallel dry lockup capacity for a converter; never its fluid bound.
        final double nominalDryCapacity;
        final boolean authoredDryCapacity;
        double boostedDryCapacity,effectiveDryCapacity;
        void configureTurboCapacity(ProjectTurboInputMapper.ScheduledInputs inputs) {
            if(authoredDryCapacity)return;
            double[] q=inputs.base().qPSI();
            configureCapacityEnvelope(ProjectTurboClutchCapacity.derive(parameters.peakTorque(),q[q.length-1],inputs.gates().maximumLimit()));
        }
        void configureSuperchargerCapacity(ProjectSuperchargerPreparedDriver sc) {
            if(authoredDryCapacity)return;
            double capacity=ProjectTurboClutchCapacity.baseDefault(parameters.peakTorque())*sc.maximumCombustionGain();
            if(!Double.isFinite(capacity)||capacity>Float.MAX_VALUE)throw new IllegalArgumentException("SC capacity envelope overflow");
            configureCapacityEnvelope(capacity);
        }
        void configureCapacityEnvelope(double capacity) {
            double selected=authoredDryCapacity?nominalDryCapacity:capacity;
            HydrodynamicCouplingSolver.Parameters candidate=nominalHydraulic;
            if(nominalHydraulic!=null) {
                candidate=new HydrodynamicCouplingSolver.Parameters(
                        nominalHydraulic.coefficient(),
                        nominalHydraulic.stallTorqueRatio(),nominalHydraulic.couplingAVRatio(),
                        nominalHydraulic.fluidTorqueCapacity(),selected);
            }
            boostedDryCapacity=selected;
            boostedHydraulic=candidate;
        }
        void selectDryCapacity(boolean enabled) {
            effectiveDryCapacity=(scActive && supercharger!=null || enabled&&turboObserver!=null&&turboObserver.active())?boostedDryCapacity:nominalDryCapacity;
            if(hydraulic==null)clutch.capacityForStep(effectiveDryCapacity);
            else hydraulic=(scActive && supercharger!=null || enabled&&turboObserver!=null&&turboObserver.active())?boostedHydraulic:nominalHydraulic;
        }
        final double[] primaryMap, splitMap;
        final float[] splitWheelTorques;
        final double splitCapacity, splitViscosity, initialSplitCommand;
        final boolean splitViscous;
        double splitCommand;
        boolean failed;
        float transmittedTorque;
        double selectedRatio() {
            if (cvt != null) return gearbox.ratio() * cvt.ratio();
            return shiftPolicyApplied ? shiftController.ratio() : gearbox.ratio();
        }
        boolean usesHydraulicDryNetwork() { return hydraulic!=null && hydraulicDryChannels.length>0
                && (hydraulicDryChannels.length>1 || branchCarrier!=null); }
        int hydraulicLockCount() {
            int count=0;
            for(var channel:hydraulicDryChannels)if(channel.lock!=null)count++;
            return count;
        }
        HydraulicDryChannel hydraulicLock(int index) {
            for(var channel:hydraulicDryChannels)if(channel.lock!=null && index--==0)return channel;
            throw new IndexOutOfBoundsException("Differential lock index");
        }
        double totalRatio() { return selectedRatio() * rangePrefix[ranges.length]; }
        double reactionRatio(TorsionMountReactionSolver reaction) { return selectedRatio() * rangePrefix[reaction.rangeDepth()]; }
        void updateRangePrefix() {
            rangePrefix[0] = 1;
            for (int i = 0; i < ranges.length; i++) rangePrefix[i + 1] = rangePrefix[i] * ranges[i].ratio();
        }
        double outputMap(int index) {
            WheelLink wheel = wheels[index];
            return split == null ? wheel.ratio() * wheel.share() : couplingRatio * primaryMap[index];
        }

        void stepDrivingShift(SoftBodyVehicle vehicle, float dt, double mode, boolean autoClutch,
                              boolean revMatch, boolean lift, long up, long down, float throttle, float pedal, float brake) {
            double output = 0, outputPerMps = 0, wheelSpin = 0;
            for (int i = 0; i < wheels.length; i++) {
                int wheel = wheels[i].wheelIndex();
                double omega = vehicle.wheels.sampleAngularVelocity(wheel, rollingSpeed);
                double map = hydraulic == null ? outputMap(i) : hydraulicOutputMap(this, i);
                output += map * omega;
                double radius = vehicle.wheels.tireRadius[wheel];
                double ground = Double.isFinite(rollingSpeed[0]) ? rollingSpeed[0] : vehicle.horizontalSpeedMps();
                if (map != 0) {
                    // With no usable driven tire radius there is no reliable speed band.
                    outputPerMps += radius > 0 ? Math.abs(map) / radius : Double.NaN;
                }
                wheelSpin = Math.max(wheelSpin, Math.abs(omega) * radius - ground);
            }
            updateRangePrefix();
            double outputScale = rangePrefix[ranges.length] * 30 / Math.PI;
            shiftControllerActive = true;
            shiftController.step(dt, mode, autoClutch, revMatch, lift, up, down, throttle, pedal, brake,
                    engine.running, engine.angularVelocity * 30 / Math.PI, output * outputScale,
                    vehicle.horizontalSpeedMps(), outputPerMps * Math.abs(outputScale), vehicle.sideslipRadians(), wheelSpin);
        }

        void updateCvt(float dt, double throttle, SoftBodyVehicle vehicle) {
            if (cvt == null || !cvtAutomatic) return;
            updateRangePrefix();
            double outputSpeed = 0;
            for (int i = 0; i < wheels.length; i++) {
                double map = outputMap(i);
                outputSpeed += map*vehicle.wheels.predictDriveAngularVelocity(wheels[i].wheelIndex(),dt);
            }
            if (Double.isFinite(outputSpeed)) cvt.targetRpm(outputSpeed*rangePrefix[ranges.length],throttle,cvtLowRpm,cvtHighRpm,dt);
        }
        void prepareRatio() {
            updateRangePrefix();
            double next = totalRatio();
            if (next != previousRatio) {
                clutch.reset();
                if(driveline!=null && dct==null)driveline.clearMainMemory();
            }
            previousRatio = next;
        }
        void resetRanges() { if (cvt != null) cvt.reset(); lockupCommand = 0; hydraulicResult.clear(); for (RangeBoxSolver range : ranges) range.reset(); updateRangePrefix(); previousRatio = Double.NaN; }
        void resetDualClutch() {
            if (dct != null) dct.reset();
            java.util.Arrays.fill(jointAngle,0); java.util.Arrays.fill(committedDctTorque,0);
            java.util.Arrays.fill(joint.torque,0); java.util.Arrays.fill(jointStiffness,0);
            java.util.Arrays.fill(dctGeneration,-1); dctRangeProduct = Double.NaN;
        }
        Unit(Drive drive, SoftBodyVehicle vehicle, List<String> diagnostics, Map<String, Object> controller,
             Map<String, ElectricMotorSolver.Battery> batteryStates) {
            name = drive.engine().name();
            Map<String,Object> p = drive.engine().parameters();
            double idle, max;
            if ("electricMotor".equals(drive.engine().type())) {
                ElectricMotorSolver solver = new ElectricMotorSolver(drive.engine(), batteryStates, diagnostics);
                electric = solver;
                idle = solver.compatibilityIdleRPM();
                max = solver.maxRPM();
                parameters = new NaturallyAspiratedEngineSolver.Parameters(
                        solver.inertia(), idle, max, solver.friction(), solver.dynamicFriction(),
                        0, idle, idle * 0.5,
                        curve(p.get("torque"), max, 0), curve(p.get("torque"), max, 1),
                        NaturallyAspiratedEngineSolver.LimiterMode.HARD);
            } else {
                electric = null;
                idle = number(p, "idleRPM", 0); max = number(p, "maxRPM", 0);
                double inertia = number(p,"inertia",0) + (INERTIAL_COUPLINGS.contains(drive.clutch().type())
                        ? number(drive.clutch().parameters(),"additionalEngineInertia",0) : 0), friction = number(p,"friction",0), viscous = number(p,"dynamicFriction",0);
                double starterMaxRPM = number(p,"starterMaxRPM",idle);
                double starterTargetSpeed = starterMaxRPM * Math.PI / 30;
                // Size a constant starter to overcome modeled losses at target speed and
                // accelerate a stopped crank over the explicitly chosen spin-up duration.
                double inferredStarterTorque = friction + viscous * starterTargetSpeed
                        + inertia * starterTargetSpeed / number(p,"starterSpinupTime",1);
                parameters = new NaturallyAspiratedEngineSolver.Parameters(inertia, idle,max,
                        friction,viscous,number(p,"starterTorque",inferredStarterTorque),
                        starterMaxRPM,number(p,"crankingRPM",idle * 0.25),
                        curve(p.get("torque"),max,0),curve(p.get("torque"),max,1),NaturallyAspiratedEngineSolver.limiterMode(p.get("revLimiterType")));
            }
            Map<String,Object> gearboxParameters = drive.gearbox().parameters();
            List<?> ratios = (List<?>) gearboxParameters.getOrDefault("gearRatios",List.of(0,1));
            if ("cvtGearbox".equals(drive.gearbox().type())) {
                double min = number(gearboxParameters,"minGearRatio",0), maximum = number(gearboxParameters,"maxGearRatio",0);
                cvt = new CvtRatioSelector(min,maximum,number(gearboxParameters,"tawamiRatioIncreaseRate",maximum-min),number(gearboxParameters,"tawamiRatioDecreaseRate",maximum-min));
                cvtAutomatic = !Boolean.FALSE.equals(gearboxParameters.get("tawamiCvtAutomatic"));
                cvtLowRpm = number(gearboxParameters,"tawamiCvtLowRPM",idle); cvtHighRpm = number(gearboxParameters,"tawamiCvtHighRPM",max);
                if (cvtHighRpm<cvtLowRpm) throw new IllegalArgumentException("CVT high RPM below low RPM");
            } else { cvt = null; cvtAutomatic = false; cvtLowRpm = cvtHighRpm = 0; }
            initialCvtAutomatic = cvtAutomatic;
            double[] values = new double[ratios.size()];
            for (int i = 0; i < values.length; i++) values[i] = ((Number) ratios.get(i)).doubleValue();
            gearbox = new ManualGearboxSolver(values);
            DrivingShiftController.Kind kind = switch (drive.gearbox().type()) {
                case "manualGearbox", "sequentialGearbox" -> "frictionClutch".equals(drive.clutch().type())
                        ? DrivingShiftController.Kind.MANUAL : null;
                case "automaticGearbox" -> DrivingShiftController.Kind.AT;
                case "dctGearbox" -> DrivingShiftController.Kind.DCT;
                default -> null;
            };
            shiftController = kind == null ? null : new DrivingShiftController(kind, gearbox, idle, max, controller, gearboxParameters);
            dct = kind == DrivingShiftController.Kind.DCT ? new DualClutchSelector(values, shiftController.dctTime()) : null;
            ranges = new RangeBoxSolver[drive.ranges().size()];
            rangePrefix = new double[ranges.length + 1];
            for (int i = 0; i < ranges.length; i++) {
                List<?> rangeValues = (List<?>) drive.ranges().get(i).parameters().get("gearRatios");
                ranges[i] = new RangeBoxSolver(((Number)rangeValues.get(0)).doubleValue(), ((Number)rangeValues.get(1)).doubleValue());
            }
            updateRangePrefix();
            p = drive.clutch().parameters();
            double nominalCapacity = parameters.peakTorque();
            boolean fluid="torqueConverter".equals(drive.clutch().type());
            boolean centrifugalType="centrifugalClutch".equals(drive.clutch().type());
            authoredDryCapacity=p.containsKey(fluid?"lockupClutchTorque":centrifugalType?"lockTorque":"clutchTorque");
            double dryDefault=authoredDryCapacity?nominalCapacity:ProjectTurboClutchCapacity.baseDefault(nominalCapacity);

            centrifugal = centrifugalType ? CentrifugalClutchPolicy.from(p,authoredDryCapacity?nominalCapacity:dryDefault) : null;
            hydraulic = fluid ? HydrodynamicCouplingSolver.Parameters.calibrated(
                    number(p,"converterDiameter",.30),number(p,"converterStiffness",10),number(p,"stallTorqueRatio",1.8),number(p,"couplingAVRatio",.9),
                    number(p,"converterTorque",Double.POSITIVE_INFINITY),number(p,"lockupClutchTorque",dryDefault)) : null;
            nominalHydraulic=boostedHydraulic=hydraulic;
            nominalDryCapacity=hydraulic!=null?hydraulic.lockupTorqueCapacity():centrifugal!=null?centrifugal.capacity():number(p,"clutchTorque",dryDefault);
            boostedDryCapacity=effectiveDryCapacity=nominalDryCapacity;
            dctCapacity = dct == null ? 1 : number(p,"clutchTorque",dryDefault);
            dctStiffness = dct == null ? 0 : number(p,"clutchStiffness",10000);
            dctDamping = dct == null ? 0 : number(p,"clutchDampingRatio",1);
            clutch = hydraulic != null ? new FrictionClutchSolver(1,0,0)
                    : centrifugal != null ? new FrictionClutchSolver(centrifugal.capacity(),centrifugal.stiffness(),centrifugal.dampingRatio())
                    : new FrictionClutchSolver(number(p,"clutchTorque",dryDefault),number(p,"clutchStiffness",10000),number(p,"clutchDampingRatio",1));
            wheels = drive.wheels().toArray(WheelLink[]::new);
            lsd = drive.lsd();
            p = lsd == null ? Map.of() : lsd.device().parameters();
            String axleMode=lsd==null?"open":DifferentialLockPolicy.initialMode(p);
            axleViscous=lsd!=null && "viscous".equals(axleMode);
            boolean usesLsd = "lsd".equals(axleMode);
            preload = usesLsd ? number(p, "lsdPreload", 0) : 0;
            driveCoef = usesLsd ? number(p, "lsdLockCoef", 0) : 0;
            coastCoef = usesLsd ? number(p, "lsdRevLockCoef", driveCoef) : 0;
            Device lockDevice = lsd != null ? lsd.device() : drive.center()!=null ? drive.center().device() : null;
            double rated = nominalCapacity;
            double maxGear = 0;
            for (double value:values) maxGear=Math.max(maxGear,Math.abs(value));
            rated *= maxGear * (cvt==null?1:cvt.maximum());
            for (Device range:drive.ranges()) {
                List<?> rv=(List<?>)range.parameters().get("gearRatios");
                rated*=Math.max(((Number)rv.get(0)).doubleValue(),((Number)rv.get(1)).doubleValue());
            }
            double ratedCrankTorque=rated;
            rated *= Math.abs(lsd != null ? lsd.carrierRatio() : drive.center()!=null ? drive.center().carrierRatio() : 1);
            differentialLock = lockDevice!=null && DifferentialLockPolicy.applies(lockDevice.parameters()) ? DifferentialLockPolicy.from(lockDevice.parameters(),rated) : null;
            lsdEnabled = lsd != null && (differentialLock!=null || usesLsd && (preload != 0 || driveCoef != 0 || coastCoef != 0));
            split = drive.split();
            center = drive.center();
            branchCarrier = drive.branchCarrier();
            p = center != null ? center.device().parameters() : split != null ? split.device().parameters()
                    : axleViscous ? lsd.device().parameters() : Map.of();
            couplingRatio = center != null ? center.carrierRatio() : split == null ? 1 : split.inputRatio();
            boolean centerViscous=center!=null && "viscous".equals(DifferentialLockPolicy.initialMode(p));
            boolean splitIsViscous=split!=null && "viscous".equals(p.get("splitType"));
            splitViscous = centerViscous || splitIsViscous || axleViscous;
            couplingExponent = centerViscous || axleViscous ? number(p,"viscousExponent",1) : 1;
            splitCapacity = number(p, splitViscous ? "viscousTorque" : "lockTorque", 0);
            splitViscosity = splitViscous ? number(p, "viscousCoef", 0) : 0;
            initialSplitCommand = center != null || axleViscous ? 1 : number(p, "defaultClutchRatio", 1);
            primaryMap = new double[wheels.length]; splitMap = new double[wheels.length];
            splitWheelTorques = new float[wheels.length];
            if (split != null) for (int i = 0; i < wheels.length; i++) {
                boolean primary = i >= split.firstPrimary() && i < split.firstSecondary();
                double map = LocalDifferentialMap.split(wheels[i].ratio(), wheels[i].share(), split.inputRatio(), primary);
                primaryMap[i] = primary ? map : 0;
                splitMap[i] = map;
            }
            if (center != null) for (int i = 0; i < wheels.length; i++) {
                boolean left = i >= center.firstLeft() && i < center.firstRight();
                primaryMap[i] = wheels[i].ratio() * wheels[i].share() / center.carrierRatio();
                double weight = left ? center.leftShare() : 1 - center.leftShare();
                splitMap[i] = LocalDifferentialMap.branch(wheels[i].ratio(), wheels[i].share(),
                        center.carrierRatio(), weight, left);
            }
            if (lsd != null) {
                splitMap[lsd.leftLink()] = LocalDifferentialMap.axle(lsd.leftRatio(), true);
                splitMap[lsd.rightLink()] = LocalDifferentialMap.axle(lsd.rightRatio(), false);
            }
            List<TorsionMountReactionSolver> mounts = new ArrayList<>();
            for (ReactionLink link : drive.reactions()) {
                TorsionMountReactionSolver mount = TorsionMountReactionSolver.build(link, drive.reactions(), vehicle, diagnostics);
                if (mount != null) mounts.add(mount);
            }
            reactions = mounts.toArray(TorsionMountReactionSolver[]::new);
            hydraulicDryChannels=hydraulic==null?new HydraulicDryChannel[0]:HydraulicDryChannel.compile(drive,ratedCrankTorque);
            hydraulicDryCapacities=new double[hydraulicDryChannels.length+1];
            hydraulicCross=new double[hydraulicDryChannels.length];
            hydraulicDryResponse=new double[hydraulicDryChannels.length][hydraulicDryChannels.length];
            hydraulicReactionFactors=new double[reactions.length][hydraulicDryChannels.length];
            hydraulicReactionMainFactors=new double[reactions.length];
            for(int r=0;r<reactions.length;r++) {
                TorsionMountReactionSolver reaction=reactions[r];
                ReactionLink link=drive.reactions().stream().filter(candidate->candidate.device().name().equals(reaction.deviceName())).findFirst().orElseThrow();
                hydraulicReactionMainFactors[r]=link.clutchInputFactor();
                for(int c=0;c<hydraulicDryChannels.length;c++)
                    hydraulicReactionFactors[r][c]=hydraulicDryChannels[c].coordinate.reactionFactor(link,drive.wheels());
            }
            boolean linearCenter=center==null || differentialLock!=null || couplingExponent==1;
            boolean composedAxles=(split!=null || center!=null || drive.branchCarrier()!=null) && !drive.axles().isEmpty();
            boolean centralLsd=center!=null && "lsd".equals(DifferentialLockPolicy.initialMode(center.device().parameters()));
            driveline=hydraulic==null && (composedAxles || centralLsd || axleViscous || dct!=null && linearCenter)
                    ?new CoupledDriveline(drive,reactions,ratedCrankTorque):null;
        }
    }
}
