// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Set;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.BranchCarrierLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.CenterLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.CouplingLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Drive;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.LsdLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.ReactionLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.SplitLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.WheelLink;

/**
 * Runtime state and step execution for a single compiled mechanical drive.
 * Instantiates strictly one driveline backend (CoupledDriveline, HydraulicDriveline,
 * NonlinearDctDriveline, or SimpleMechanicalDriveline) to avoid cross-topology clutter.
 */
final class PowertrainDriveUnit {
    private static final Set<String> INERTIAL_COUPLINGS = Set.of("dctGearbox", "centrifugalClutch", "torqueConverter");

    /** Build-time local coupling geometry and parameters shared when constructing driveline backends. */
    record LocalCouplingConfig(
            LsdLink lsd,
            SplitLink split,
            CenterLink center,
            BranchCarrierLink branchCarrier,
            DifferentialLockPolicy differentialLock,
            double preload,
            double driveCoef,
            double coastCoef,
            boolean lsdEnabled,
            boolean axleViscous,
            boolean splitViscous,
            double couplingRatio,
            double couplingExponent,
            double splitCapacity,
            double splitViscosity,
            double initialSplitCommand,
            double[] primaryMap,
            double[] splitMap) { }

    final String name;
    ProjectTurboPreparedDriver turboObserver;
    ProjectSuperchargerPreparedDriver supercharger;
    boolean scActive;
    String scDiagnostic = "not equipped";
    String turboDiagnostic = "no turbo observer";

    boolean externalControls, externalGear;
    float commandThrottle, commandPedal, effectiveThrottle;
    boolean commandStarter, effectiveStarter;
    double torqueFactor = 1;

    final boolean electric;
    final double coastRegen, brakeRegen;
    double regen;

    final NaturallyAspiratedEngineSolver.State engine = new NaturallyAspiratedEngineSolver.State();
    final NaturallyAspiratedEngineSolver.Parameters parameters;
    ProjectTurboPreparedDriver.SupplyMode effectiveSupplyMode = ProjectTurboPreparedDriver.SupplyMode.REQUEST;
    private boolean effectiveTurboTorqueEnabled = true;

    final ManualGearboxSolver gearbox;
    final DrivingShiftController shiftController;
    boolean shiftControllerActive, shiftPolicyApplied;
    private final double[] rollingSpeed = new double[1];

    final CentrifugalClutchPolicy centrifugal;
    float effectivePedal;

    final CvtRatioSelector cvt;
    boolean cvtAutomatic;
    final boolean initialCvtAutomatic;
    final double cvtLowRpm, cvtHighRpm;

    final DualClutchSelector dct;
    final long[] dctGeneration = new long[2];
    final double[] committedDctTorque = new double[2];
    double dctRangeProduct = Double.NaN;

    final RangeBoxSolver[] ranges;
    final double[] rangePrefix;
    double previousRatio = Double.NaN;

    final FrictionClutchSolver clutch;
    final WheelLink[] wheels;
    final TorsionMountReactionSolver[] reactions;
    private final double[] wheelOutputMap;

    // Strictly one of these four driveline backends is non-null per drive.
    final CoupledDriveline driveline;
    final HydraulicDriveline hydraulic;
    final NonlinearDctDriveline nonlinearDct;
    final SimpleMechanicalDriveline simple;

    // Dry transfer capacity, or the parallel dry lockup capacity for a converter; never its fluid bound.
    final double nominalDryCapacity;
    final boolean authoredDryCapacity;
    double boostedDryCapacity, effectiveDryCapacity;

    final boolean hasSplit;
    final double initialSplitCommand;
    double splitCommand;
    boolean failed;
    float transmittedTorque;

    PowertrainDriveUnit(Drive drive, SoftBodyVehicle vehicle, List<String> diagnostics, Map<String, Object> controller) {
        name = drive.engine().name();
        Map<String, Object> p = drive.engine().parameters();
        double idle = number(p, "idleRPM", 0), max = number(p, "maxRPM", 0);
        double inertia = number(p, "inertia", 0) + (INERTIAL_COUPLINGS.contains(drive.clutch().type())
                ? number(drive.clutch().parameters(), "additionalEngineInertia", 0) : 0);
        double friction = number(p, "friction", 0), viscous = number(p, "dynamicFriction", 0);
        double starterMaxRPM = number(p, "starterMaxRPM", idle);
        double starterTargetSpeed = starterMaxRPM * Math.PI / 30;
        // Size a constant starter to overcome modeled losses at target speed and
        // accelerate a stopped crank over the explicitly chosen spin-up duration.
        double inferredStarterTorque = friction + viscous * starterTargetSpeed
                + inertia * starterTargetSpeed / number(p, "starterSpinupTime", 1);

        electric = "electricMotor".equals(drive.engine().type());
        coastRegen = electric ? axis(number(controller, "defaultRegen", .2)) : 0;
        brakeRegen = electric ? axis(number(controller, "brakeRegenCoef", .3)) : 0;
        parameters = electric
                ? NaturallyAspiratedEngineSolver.Parameters.motor(inertia, max, friction, viscous,
                        curve(p.get("torque"), max, 0), curve(p.get("torque"), max, 1))
                : new NaturallyAspiratedEngineSolver.Parameters(inertia, idle, max,
                        friction, viscous, number(p, "starterTorque", inferredStarterTorque),
                        starterMaxRPM, number(p, "crankingRPM", idle * 0.25),
                        curve(p.get("torque"), max, 0), curve(p.get("torque"), max, 1),
                        NaturallyAspiratedEngineSolver.limiterMode(p.get("revLimiterType")));

        Map<String, Object> gearboxParameters = drive.gearbox().parameters();
        List<?> ratios = (List<?>) gearboxParameters.getOrDefault("gearRatios", List.of(0, 1));
        if ("cvtGearbox".equals(drive.gearbox().type())) {
            double min = number(gearboxParameters, "minGearRatio", 0);
            double maximum = number(gearboxParameters, "maxGearRatio", 0);
            cvt = new CvtRatioSelector(min, maximum,
                    number(gearboxParameters, "tawamiRatioIncreaseRate", maximum - min),
                    number(gearboxParameters, "tawamiRatioDecreaseRate", maximum - min));
            cvtAutomatic = !Boolean.FALSE.equals(gearboxParameters.get("tawamiCvtAutomatic"));
            cvtLowRpm = number(gearboxParameters, "tawamiCvtLowRPM", idle);
            cvtHighRpm = number(gearboxParameters, "tawamiCvtHighRPM", max);
            if (cvtHighRpm < cvtLowRpm) throw new IllegalArgumentException("CVT high RPM below low RPM");
        } else {
            cvt = null;
            cvtAutomatic = false;
            cvtLowRpm = cvtHighRpm = 0;
        }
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
            ranges[i] = new RangeBoxSolver(((Number) rangeValues.get(0)).doubleValue(), ((Number) rangeValues.get(1)).doubleValue());
        }
        updateRangePrefix();

        p = drive.clutch().parameters();
        double nominalCapacity = parameters.peakTorque();
        boolean fluid = "torqueConverter".equals(drive.clutch().type());
        boolean centrifugalType = "centrifugalClutch".equals(drive.clutch().type());
        authoredDryCapacity = p.containsKey(fluid ? "lockupClutchTorque" : centrifugalType ? "lockTorque" : "clutchTorque");
        double dryDefault = authoredDryCapacity ? nominalCapacity : ProjectTurboClutchCapacity.baseDefault(nominalCapacity);

        centrifugal = centrifugalType ? CentrifugalClutchPolicy.from(p, authoredDryCapacity ? nominalCapacity : dryDefault) : null;
        HydrodynamicCouplingSolver.Parameters nominalHydraulic = fluid ? HydrodynamicCouplingSolver.Parameters.calibrated(
                number(p, "converterDiameter", .30), number(p, "converterStiffness", 10),
                number(p, "stallTorqueRatio", 1.8), number(p, "couplingAVRatio", .9),
                number(p, "converterTorque", Double.POSITIVE_INFINITY), number(p, "lockupClutchTorque", dryDefault)) : null;
        nominalDryCapacity = nominalHydraulic != null ? nominalHydraulic.lockupTorqueCapacity()
                : centrifugal != null ? centrifugal.capacity() : number(p, "clutchTorque", dryDefault);
        boostedDryCapacity = effectiveDryCapacity = nominalDryCapacity;
        double dctStiffness = dct == null ? 0 : number(p, "clutchStiffness", 10000);
        double dctDamping = dct == null ? 0 : number(p, "clutchDampingRatio", 1);
        clutch = nominalHydraulic != null ? new FrictionClutchSolver(1, 0, 0)
                : centrifugal != null ? new FrictionClutchSolver(centrifugal.capacity(), centrifugal.stiffness(), centrifugal.dampingRatio())
                : new FrictionClutchSolver(number(p, "clutchTorque", dryDefault), number(p, "clutchStiffness", 10000), number(p, "clutchDampingRatio", 1));

        wheels = drive.wheels().toArray(WheelLink[]::new);
        double ratedCrankTorque = computeRatedCrankTorque(nominalCapacity, values, cvt, drive.ranges());
        LocalCouplingConfig local = buildLocalCouplingConfig(drive, wheels, ratedCrankTorque);
        hasSplit = local.split() != null || drive.couplings().stream().anyMatch(CouplingLink::split);
        initialSplitCommand = resolveInitialSplitCommand(drive, local);
        wheelOutputMap = new double[wheels.length];
        for (int i = 0; i < wheels.length; i++) {
            wheelOutputMap[i] = local.split() != null
                    ? local.couplingRatio() * local.primaryMap()[i]
                    : (wheels[i].primaryPath() ? wheels[i].ratio() * wheels[i].share() : 0);
        }

        List<TorsionMountReactionSolver> mounts = new ArrayList<>();
        for (ReactionLink link : drive.reactions()) {
            TorsionMountReactionSolver mount = TorsionMountReactionSolver.build(link, drive.reactions(), vehicle, diagnostics);
            if (mount != null) mounts.add(mount);
        }
        reactions = mounts.toArray(TorsionMountReactionSolver[]::new);

        if (nominalHydraulic != null) {
            hydraulic = new HydraulicDriveline(drive, reactions, nominalHydraulic, ratedCrankTorque, local);
            driveline = null;
            nonlinearDct = null;
            simple = null;
        } else {
            hydraulic = null;
            boolean linearCenter = local.center() == null || local.differentialLock() != null || local.couplingExponent() == 1;
            boolean composedAxles = (local.split() != null || local.center() != null || local.branchCarrier() != null) && !drive.axles().isEmpty();
            boolean centralLsd = local.center() != null && "lsd".equals(DifferentialLockPolicy.initialMode(local.center().device().parameters()));
            boolean generalTreeCoupling = drive.couplings().size() > 1
                    || (drive.couplings().size() == 1 && local.lsd() == null && local.split() == null && local.center() == null);
            if (composedAxles || centralLsd || local.axleViscous() || generalTreeCoupling || dct != null && linearCenter) {
                driveline = new CoupledDriveline(drive, reactions, ratedCrankTorque);
                nonlinearDct = null;
                simple = null;
            } else if (dct != null) {
                driveline = null;
                nonlinearDct = new NonlinearDctDriveline(wheels.length, dctStiffness, dctDamping, local);
                simple = null;
            } else {
                driveline = null;
                nonlinearDct = null;
                simple = new SimpleMechanicalDriveline(wheels.length, local);
            }
        }
    }

    void attachInduction(ProjectTurboInputMapper.ScheduledAdmission turboAdmission,
                         ProjectSuperchargerInputMapper.Admission scAdmission,
                         List<String> issues) {
        boolean combined = scAdmission != null && turboAdmission != null;
        if (scAdmission != null) {
            scDiagnostic = scAdmission.status() + ": " + String.join("; ", scAdmission.diagnostics());
            if (!combined && scAdmission.status() == ProjectSuperchargerInputMapper.Status.ADMITTED) {
                try {
                    var sc = new ProjectSuperchargerPreparedDriver(engine, parameters, scAdmission.inputs());
                    configureSuperchargerCapacity(sc);
                    supercharger = sc;
                    scActive = true;
                    scDiagnostic = "project SC enabled automatically";
                } catch (IllegalArgumentException failure) {
                    scDiagnostic = "SC setup rejected: " + failure.getMessage();
                }
            }
            if (combined) scDiagnostic = "combined turbocharger and supercharger unsupported: NA fallback";
            issues.add("Engine '" + name + "': " + scDiagnostic);
        }
        if (combined) turboDiagnostic = "combined induction unsupported: NA fallback";
        if (turboAdmission != null && !combined) {
            turboDiagnostic = turboAdmission.status() + ": " + String.join("; ", turboAdmission.diagnostics());
            if (turboAdmission.status() == ProjectTurboInputMapper.Status.ADMITTED) {
                try {
                    var observer = new ProjectTurboPreparedDriver(engine, parameters, turboAdmission.inputs(), gearbox, 0);
                    configureTurboCapacity(turboAdmission.inputs());
                    turboObserver = observer;
                    turboDiagnostic = "project turbo enabled automatically";
                } catch (IllegalArgumentException failure) {
                    turboDiagnostic = "turbo observer construction rejected: " + failure.getMessage();
                }
            }
            issues.add("Engine '" + name + "': " + turboDiagnostic);
            if (turboObserver != null && dct != null)
                issues.add("Engine '" + name + "': observer uses ordinary DCT target gear; external two-channel control disables observation");
        }
    }

    private void configureTurboCapacity(ProjectTurboInputMapper.ScheduledInputs inputs) {
        if (authoredDryCapacity) return;
        double[] q = inputs.base().qPSI();
        configureCapacityEnvelope(ProjectTurboClutchCapacity.derive(parameters.peakTorque(), q[q.length - 1], inputs.gates().maximumLimit()));
    }

    private void configureSuperchargerCapacity(ProjectSuperchargerPreparedDriver sc) {
        if (authoredDryCapacity) return;
        double capacity = ProjectTurboClutchCapacity.baseDefault(parameters.peakTorque()) * sc.maximumCombustionGain();
        if (!Double.isFinite(capacity) || capacity > Float.MAX_VALUE)
            throw new IllegalArgumentException("SC capacity envelope overflow");
        configureCapacityEnvelope(capacity);
    }

    private void configureCapacityEnvelope(double capacity) {
        double selected = authoredDryCapacity ? nominalDryCapacity : capacity;
        if (hydraulic != null) hydraulic.configureBoostedLockup(selected);
        boostedDryCapacity = selected;
    }

    private void selectDryCapacity(boolean turboTorqueEnabled) {
        boolean boosted = scActive && supercharger != null || turboTorqueEnabled && turboObserver != null && turboObserver.active();
        effectiveDryCapacity = boosted ? boostedDryCapacity : nominalDryCapacity;
        if (hydraulic == null) clutch.capacityForStep(effectiveDryCapacity);
        else hydraulic.selectBoosted(boosted);
    }

    void solve(SoftBodyVehicle vehicle, float dt, boolean driving,
               float throttle, float pedal, boolean starter, float brake,
               ProjectTurboPreparedDriver.SupplyMode supplyMode, boolean turboTorqueEnabled) {
        effectiveSupplyMode = supplyMode;
        effectiveTurboTorqueEnabled = turboTorqueEnabled;
        boolean policy = driving && shiftControllerActive;
        shiftPolicyApplied = policy;
        if (hydraulic != null) hydraulic.updateLockupCommand(policy, shiftController);

        effectiveThrottle = externalControls ? commandThrottle : policy ? shiftController.throttle : throttle;
        effectiveStarter = externalControls ? commandStarter : starter;
        float clutchPedal = externalControls ? commandPedal : policy ? shiftController.pedal : pedal;
        updateCvt(dt, effectiveThrottle, vehicle);
        prepareRatio();
        if (electric) {
            boolean neutral = gearbox.ratio() == 0;
            if (neutral) effectiveThrottle = 0;
            double lift = Math.max(0, 1 - 10 * effectiveThrottle);
            double braking = externalControls ? 0 : brake * brakeRegen;
            regen = neutral ? 0 : Math.min(1, lift * coastRegen + braking);
        }
        effectivePedal = electric ? 0 : centrifugal == null ? clutchPedal
                : Math.max(clutchPedal, centrifugal.releasePedal(engine.angularVelocity * 30 / Math.PI));
        selectDryCapacity(turboTorqueEnabled);

        if (driveline != null) solveCoupledDriveline(vehicle, dt);
        else if (hydraulic != null) hydraulic.solve(vehicle, this, dt);
        else if (nonlinearDct != null) nonlinearDct.solve(vehicle, this, dt);
        else simple.solve(vehicle, this, dt);
    }

    /** All linear DCT graphs and composed dry graphs use the same compiled channel map. */
    private void solveCoupledDriveline(SoftBodyVehicle vehicle, float dt) {
        CoupledDriveline network = driveline;
        double range = rangePrefix[ranges.length];
        double g0 = totalRatio(), g1 = 0, e0 = g0 == 0 ? 0 : 1 - effectivePedal, e1 = 0;
        if (dct != null) {
            dct.select(gearbox.index());
            dct.step(dt);
            if (range != dctRangeProduct) network.clearMainMemory();
            dctRangeProduct = range;
            for (int i = 0; i < 2; i++) if (dctGeneration[i] != dct.generation(i)) {
                network.clearMainMemory(i);
                dctGeneration[i] = dct.generation(i);
            }
            g0 = dct.ratio(0) * range; g1 = dct.ratio(1) * range;
            e0 = dct.engagement(0) * (1 - effectivePedal); e1 = dct.engagement(1) * (1 - effectivePedal);
        }
        try {
            network.solve(vehicle, dt, engine.angularVelocity, parameters.inertia(), g0, g1, e0, e1,
                    effectiveDryCapacity, splitCommand,
                    dct == null ? selectedRatio() : dct.ratio(0),
                    dct == null ? 0 : dct.ratio(1), rangePrefix);
        } catch (IllegalArgumentException | ArithmeticException failure) { couplingFailure(); return; }
        double load = network.preparedLoad();
        if (!Float.isFinite((float) load)) { couplingFailure(); return; }
        network.commit();
        committedDctTorque[0] = network.torque[0];
        committedDctTorque[1] = dct == null ? 0 : network.torque[1];
        advanceEngine(dt, load);
        for (int i = 0; i < wheels.length; i++)
            vehicle.wheels.applyDriveTorqueAndReaction(wheels[i].wheelIndex(), network.wheelTorque[i]);
        for (int i = 0; i < reactions.length; i++) {
            var reaction = reactions[i];
            double main = dct == null ? reactionRatio(reaction) * load
                    : (dct.ratio(0) * network.torque[0] + dct.ratio(1) * network.torque[1]) * rangePrefix[reaction.rangeDepth()];
            reaction.applyInputTorque(vehicle.nodes, network.reactionTorque(i, main));
        }
        transmittedTorque = (float) load;
    }

    /** Shared post-transfer combustion step; current gain influences the next coupling solve.
     * Transfer solvers use beginning engine omega, not a second combustion prediction. */
    void advanceEngine(double dt, double load) {
        if (supercharger != null && scActive) {
            try {
                supercharger.step(dt, effectiveThrottle, effectiveStarter, load, torqueFactor);
                return;
            } catch (RuntimeException failure) {
                scActive = false;
                scDiagnostic = "SC disabled until reset: " + failure.getMessage();
            }
        }
        if (turboObserver == null) {
            var step = NaturallyAspiratedEngineSolver.prepare(engine, parameters, dt, effectiveThrottle,
                    effectiveStarter, load, torqueFactor);
            if (electric) NaturallyAspiratedEngineSolver.advanceMotor(step, regen);
            else NaturallyAspiratedEngineSolver.advance(step);
        } else {
            turboObserver.step(dt, effectiveThrottle, effectiveStarter, load, torqueFactor,
                    gearbox.index(), dct != null && dct.externalControl(),
                    parameters.limiterMode(), effectiveSupplyMode, effectiveTurboTorqueEnabled);
        }
    }

    void couplingFailure() {
        transmittedTorque = 0;
        if (hydraulic != null) hydraulic.clearOnFailure();
        Arrays.fill(committedDctTorque, 0);
        // No hot-loop allocation; report an invalid response once per drive until reset.
        if (!failed) System.err.println("[powertrain] Coupled drive stopped for this substep: invalid command, inertia or nonfinite response");
        failed = true;
    }

    void stepDrivingShift(SoftBodyVehicle vehicle, float dt, double mode, boolean autoClutch,
                          boolean revMatch, boolean lift, long up, long down, float throttle, float pedal, float brake) {
        double output = 0, outputPerMps = 0, wheelSpin = 0;
        for (int i = 0; i < wheels.length; i++) {
            int wheel = wheels[i].wheelIndex();
            double omega = vehicle.wheels.sampleAngularVelocity(wheel, rollingSpeed);
            double map = hydraulic == null ? outputMap(i) : hydraulic.outputMap(wheels, i);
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

    private void updateCvt(float dt, double throttle, SoftBodyVehicle vehicle) {
        if (cvt == null || !cvtAutomatic) return;
        updateRangePrefix();
        double outputSpeed = 0;
        for (int i = 0; i < wheels.length; i++) {
            outputSpeed += outputMap(i) * vehicle.wheels.predictDriveAngularVelocity(wheels[i].wheelIndex(), dt);
        }
        if (Double.isFinite(outputSpeed))
            cvt.targetRpm(outputSpeed * rangePrefix[ranges.length], throttle, cvtLowRpm, cvtHighRpm, dt);
    }

    private void prepareRatio() {
        updateRangePrefix();
        double next = totalRatio();
        if (next != previousRatio) {
            clutch.reset();
            if (driveline != null && dct == null) driveline.clearMainMemory();
        }
        previousRatio = next;
    }

    double selectedRatio() {
        if (cvt != null) return gearbox.ratio() * cvt.ratio();
        return shiftPolicyApplied ? shiftController.ratio() : gearbox.ratio();
    }

    double totalRatio() { return selectedRatio() * rangePrefix[ranges.length]; }
    double reactionRatio(TorsionMountReactionSolver reaction) { return selectedRatio() * rangePrefix[reaction.rangeDepth()]; }
    double outputMap(int index) { return wheelOutputMap[index]; }

    void updateRangePrefix() {
        rangePrefix[0] = 1;
        for (int i = 0; i < ranges.length; i++) rangePrefix[i + 1] = rangePrefix[i] * ranges[i].ratio();
    }

    int lockCount() {
        if (driveline != null) return driveline.lockCount();
        if (hydraulic != null) return hydraulic.lockCount();
        if (simple != null) return simple.lockCount();
        return 0;
    }

    String lockName(int index) {
        if (driveline != null) return driveline.lockName(index);
        if (hydraulic != null) return hydraulic.lockName(index);
        if (simple != null) return simple.lockName(index);
        throw new IndexOutOfBoundsException("Differential lock index");
    }

    void setLock(String deviceName, double command) {
        if (driveline != null) { driveline.setLock(deviceName, command); return; }
        if (hydraulic != null) { hydraulic.setLock(deviceName, command); return; }
        if (simple != null) { simple.setLock(deviceName, command); return; }
        throw new IndexOutOfBoundsException("Differential lock index");
    }

    double lockCapacity(String deviceName) {
        if (driveline != null) return driveline.lockCapacity(deviceName);
        if (hydraulic != null) return hydraulic.lockCapacity(deviceName, splitCommand);
        if (simple != null) return simple.lockCapacity(deviceName);
        throw new IndexOutOfBoundsException("Differential lock index");
    }

    double dualClutchElasticEnergy() {
        if (driveline != null) return driveline.elasticEnergy();
        if (nonlinearDct != null) return nonlinearDct.elasticEnergy();
        return 0;
    }

    String turboObservationDiagnostic() {
        if (turboObserver == null) return turboDiagnostic;
        String current = turboObserver.diagnostic();
        return !turboObserver.active() || !current.isEmpty() ? current : turboDiagnostic;
    }

    boolean superchargerActive() { return supercharger != null && scActive; }
    double superchargerPressurePSI() { return superchargerActive() ? supercharger.pressurePSI() : 0; }
    double superchargerAppliedCombustionGain() { return superchargerActive() ? supercharger.lastCombustionGain() : 1; }
    String superchargerDiagnostic() {
        return superchargerActive() && !supercharger.diagnostic().isEmpty() ? supercharger.diagnostic() : scDiagnostic;
    }

    void releaseObservers() {
        if (turboObserver != null) turboObserver.clear();
        if (supercharger != null) supercharger.clear();
    }

    void reset(ProjectTurboPreparedDriver.SupplyMode supplyMode) {
        effectiveSupplyMode = supplyMode;
        effectiveTurboTorqueEnabled = true;
        effectiveDryCapacity = nominalDryCapacity;
        if (supercharger != null) {
            supercharger.reset();
            scActive = true;
            scDiagnostic = "project SC enabled automatically";
        } else if (turboObserver == null) {
            NaturallyAspiratedEngineSolver.reset(engine, parameters);
        } else {
            turboObserver.reset(0);
        }
        if (shiftController != null) shiftController.reset();
        shiftControllerActive = shiftPolicyApplied = false;
        gearbox.reset();
        if (cvt != null) cvt.reset();
        for (RangeBoxSolver range : ranges) range.reset();
        updateRangePrefix();
        previousRatio = Double.NaN;
        clutch.reset();
        if (dct != null) dct.reset();
        Arrays.fill(committedDctTorque, 0);
        Arrays.fill(dctGeneration, -1);
        dctRangeProduct = Double.NaN;
        if (driveline != null) driveline.reset();
        if (hydraulic != null) hydraulic.reset();
        if (nonlinearDct != null) nonlinearDct.reset();
        if (simple != null) simple.reset();
        transmittedTorque = 0;
        failed = false;
        externalControls = externalGear = false;
        commandThrottle = commandPedal = effectiveThrottle = 0;
        commandStarter = effectiveStarter = false;
        torqueFactor = 1;
        cvtAutomatic = initialCvtAutomatic;
        splitCommand = initialSplitCommand;
    }

    private static double resolveInitialSplitCommand(Drive drive, LocalCouplingConfig local) {
        if (local.split() != null) return local.initialSplitCommand();
        for (CouplingLink c : drive.couplings()) {
            if (c.split()) return number(c.device().parameters(), "defaultClutchRatio", 1);
        }
        return local.initialSplitCommand();
    }

    private static double computeRatedCrankTorque(double nominalCapacity, double[] gearRatios,
                                                  CvtRatioSelector cvt, List<Device> rangeDevices) {
        double maxGear = 0;
        for (double value : gearRatios) maxGear = Math.max(maxGear, Math.abs(value));
        double rated = nominalCapacity * maxGear * (cvt == null ? 1 : cvt.maximum());
        for (Device range : rangeDevices) {
            List<?> rv = (List<?>) range.parameters().get("gearRatios");
            rated *= Math.max(((Number) rv.get(0)).doubleValue(), ((Number) rv.get(1)).doubleValue());
        }
        return rated;
    }

    private static LocalCouplingConfig buildLocalCouplingConfig(Drive drive, WheelLink[] wheels, double ratedCrankTorque) {
        LsdLink lsd = drive.lsd();
        SplitLink split = drive.split();
        CenterLink center = drive.center();
        BranchCarrierLink branchCarrier = drive.branchCarrier();

        Map<String, Object> lsdParams = lsd == null ? Map.of() : lsd.device().parameters();
        String axleMode = lsd == null ? "open" : DifferentialLockPolicy.initialMode(lsdParams);
        boolean axleViscous = lsd != null && "viscous".equals(axleMode);
        boolean usesLsd = "lsd".equals(axleMode);
        double preload = usesLsd ? number(lsdParams, "lsdPreload", 0) : 0;
        double driveCoef = usesLsd ? number(lsdParams, "lsdLockCoef", 0) : 0;
        double coastCoef = usesLsd ? number(lsdParams, "lsdRevLockCoef", driveCoef) : 0;

        Device lockDevice = lsd != null ? lsd.device() : center != null ? center.device() : null;
        double rated = ratedCrankTorque * Math.abs(lsd != null ? lsd.carrierRatio() : center != null ? center.carrierRatio() : 1);
        DifferentialLockPolicy differentialLock = lockDevice != null && DifferentialLockPolicy.applies(lockDevice.parameters())
                ? DifferentialLockPolicy.from(lockDevice.parameters(), rated) : null;
        boolean lsdEnabled = lsd != null && (differentialLock != null || usesLsd && (preload != 0 || driveCoef != 0 || coastCoef != 0));

        Map<String, Object> couplingParams = center != null ? center.device().parameters()
                : split != null ? split.device().parameters()
                : axleViscous ? lsd.device().parameters() : Map.of();
        double couplingRatio = center != null ? center.carrierRatio() : split == null ? 1 : split.inputRatio();
        boolean centerViscous = center != null && "viscous".equals(DifferentialLockPolicy.initialMode(couplingParams));
        boolean splitIsViscous = split != null && "viscous".equals(couplingParams.get("splitType"));
        boolean splitViscous = centerViscous || splitIsViscous || axleViscous;
        double couplingExponent = centerViscous || axleViscous ? number(couplingParams, "viscousExponent", 1) : 1;
        double splitCapacity = number(couplingParams, splitViscous ? "viscousTorque" : "lockTorque", 0);
        double splitViscosity = splitViscous ? number(couplingParams, "viscousCoef", 0) : 0;
        double initialSplitCommand = center != null || axleViscous ? 1 : number(couplingParams, "defaultClutchRatio", 1);

        double[] primaryMap = new double[wheels.length];
        double[] splitMap = new double[wheels.length];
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

        return new LocalCouplingConfig(
                lsd, split, center, branchCarrier, differentialLock,
                preload, driveCoef, coastCoef, lsdEnabled, axleViscous, splitViscous,
                couplingRatio, couplingExponent, splitCapacity, splitViscosity, initialSplitCommand,
                primaryMap, splitMap);
    }

    static float axis(double value) {
        return Double.isFinite(value) ? (float) Math.clamp(value, 0, 1) : 0;
    }

    private static double number(Map<String, Object> parameters, String name, double fallback) {
        Object value = parameters.get(name);
        if (value == null) return fallback;
        if (!(value instanceof Number n) || !Double.isFinite(n.doubleValue()))
            throw new IllegalArgumentException("Invalid " + name);
        return n.doubleValue();
    }

    private static double[] curve(Object value, double maxRPM, int column) {
        // A scalar has no authored upper curve boundary.
        if (value instanceof Number n)
            return column == 0 ? new double[]{0, Double.MAX_VALUE} : new double[]{n.doubleValue(), n.doubleValue()};
        if (!(value instanceof List<?> rows)) throw new IllegalArgumentException("Missing torque curve");
        int offset = !rows.isEmpty() && rows.getFirst() instanceof List<?> first
                && !first.isEmpty() && first.getFirst() instanceof String ? 1 : 0;
        double[] result = new double[rows.size() - offset];
        for (int i = offset; i < rows.size(); i++)
            result[i - offset] = ((Number) ((List<?>) rows.get(i)).get(column)).doubleValue();
        return result;
    }
}
