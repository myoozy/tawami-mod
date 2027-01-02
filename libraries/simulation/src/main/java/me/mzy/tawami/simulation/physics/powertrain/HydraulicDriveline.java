// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.Arrays;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Drive;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.LsdLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.ReactionLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.WheelLink;

/**
 * Torque-converter driveline solver: handles both the single local coupling path
 * (fluid + parallel lockup + optional LSD/viscous/split/center channel) and the
 * multi-channel dry-lock network sharing one implicit response matrix.
 */
final class HydraulicDriveline {
    HydrodynamicCouplingSolver.Parameters active;
    final HydrodynamicCouplingSolver.Parameters nominal;
    HydrodynamicCouplingSolver.Parameters boosted;
    final MixedPassiveCouplingSolver.Workspace joint = new MixedPassiveCouplingSolver.Workspace();
    final HydrodynamicCouplingSolver.Result result = new HydrodynamicCouplingSolver.Result();
    double lockupCommand, lockupOverride = Double.NaN;

    private final HydraulicDryChannel[] dryChannels;
    private final boolean usesDryNetwork;
    private final double[] response = new double[JointCouplingSolver.MAX_CHANNELS * JointCouplingSolver.MAX_CHANNELS];
    private final double[] slip = new double[JointCouplingSolver.MAX_CHANNELS];
    private final double[] dryCapacities, cross;
    private final double[][] reactionFactors, dryResponse;
    private final double[] reactionMainFactors;
    private final float[] wheelTorques;

    private final boolean hasExtra, hasSplitOrCenter, lsdEnabled, splitViscous;
    private final LsdLink lsd;
    private final DifferentialLockPolicy singleLock;
    private final String singleLockName;
    private double singleLockCommand;
    private final double preload, driveCoef, coastCoef;
    private final double couplingRatio, splitCapacity, splitViscosity, couplingExponent;
    private final double[] primaryMap, splitMap;

    HydraulicDriveline(Drive drive, TorsionMountReactionSolver[] reactions,
                       HydrodynamicCouplingSolver.Parameters nominal, double ratedCrankTorque,
                       PowertrainDriveUnit.LocalCouplingConfig local) {
        this.nominal = nominal;
        this.active = nominal;
        this.boosted = nominal;
        this.hasExtra = local.lsdEnabled() || local.axleViscous() || local.split() != null || local.center() != null;
        this.hasSplitOrCenter = local.split() != null || local.center() != null;
        this.lsdEnabled = local.lsdEnabled();
        this.splitViscous = local.splitViscous();
        this.lsd = local.lsd();
        this.singleLock = local.differentialLock();
        this.singleLockName = local.lsd() != null ? local.lsd().device().name()
                : local.center() != null ? local.center().device().name() : null;
        this.preload = local.preload();
        this.driveCoef = local.driveCoef();
        this.coastCoef = local.coastCoef();
        this.couplingRatio = local.couplingRatio();
        this.splitCapacity = local.splitCapacity();
        this.splitViscosity = local.splitViscosity();
        this.couplingExponent = local.couplingExponent();
        this.primaryMap = local.primaryMap();
        this.splitMap = local.splitMap();
        this.wheelTorques = new float[drive.wheels().size()];

        dryChannels = HydraulicDryChannel.compile(drive, ratedCrankTorque);
        usesDryNetwork = dryChannels.length > 0 && (dryChannels.length > 1 || local.branchCarrier() != null
                || drive.couplings().size() > 1 || drive.wheels().size() > 4);
        dryCapacities = new double[dryChannels.length + 1];
        cross = new double[dryChannels.length];
        dryResponse = new double[dryChannels.length][dryChannels.length];
        reactionFactors = new double[reactions.length][dryChannels.length];
        reactionMainFactors = new double[reactions.length];
        for (int r = 0; r < reactions.length; r++) {
            TorsionMountReactionSolver reaction = reactions[r];
            ReactionLink link = drive.reactions().stream()
                    .filter(candidate -> candidate.device().name().equals(reaction.deviceName()))
                    .findFirst().orElseThrow();
            reactionMainFactors[r] = link.clutchInputFactor();
            for (int c = 0; c < dryChannels.length; c++) {
                reactionFactors[r][c] = dryChannels[c].coordinate.reactionFactor(link, drive.wheels());
            }
        }
        reset();
    }

    void configureBoostedLockup(double lockupCapacity) {
        boosted = new HydrodynamicCouplingSolver.Parameters(
                nominal.coefficient(), nominal.stallTorqueRatio(), nominal.couplingAVRatio(),
                nominal.fluidTorqueCapacity(), lockupCapacity);
    }

    void selectBoosted(boolean boostedActive) {
        active = boostedActive ? boosted : nominal;
    }

    void setLockupOverride(double command) {
        if (!Double.isFinite(command) || command < 0 || command > 1)
            throw new IllegalArgumentException("Lockup command must be in [0,1]");
        lockupOverride = lockupCommand = command;
    }

    void updateLockupCommand(boolean policy, DrivingShiftController shiftController) {
        lockupCommand = Double.isNaN(lockupOverride) ? (policy ? shiftController.lockup() : 0) : lockupOverride;
    }

    double outputMap(WheelLink[] wheels, int index) {
        if (hasSplitOrCenter) return couplingRatio * primaryMap[index];
        WheelLink wheel = wheels[index];
        return wheel.primaryPath() ? wheel.ratio() * wheel.share() : 0;
    }

    int lockCount() {
        if (usesDryNetwork) {
            int count = 0;
            for (var channel : dryChannels) if (channel.lock != null) count++;
            return count;
        }
        return singleLock != null ? 1 : 0;
    }

    String lockName(int index) {
        if (usesDryNetwork) {
            for (var channel : dryChannels) if (channel.lock != null && index-- == 0) return channel.coordinate.device().name();
            throw new IndexOutOfBoundsException("Differential lock index");
        }
        if (index != 0 || singleLock == null) throw new IndexOutOfBoundsException("Differential lock index");
        return singleLockName;
    }

    void setLock(String deviceName, double command) {
        if (usesDryNetwork) {
            for (var channel : dryChannels) if (channel.lock != null && channel.coordinate.device().name().equals(deviceName)) {
                channel.lock.capacity(command);
                channel.lockCommand = command;
                return;
            }
            throw new IllegalArgumentException("Unknown differential lock");
        }
        if (singleLock == null) throw new IndexOutOfBoundsException("Differential lock index");
        if (!singleLockName.equals(deviceName)) throw new IllegalArgumentException("Unknown differential lock");
        singleLock.capacity(command);
        singleLockCommand = command;
    }

    double lockCapacity(String deviceName, double splitCommand) {
        if (usesDryNetwork) {
            for (var channel : dryChannels)
                if (channel.lock != null && channel.coordinate.device().name().equals(deviceName))
                    return channel.capacity(splitCommand);
            throw new IllegalArgumentException("Unknown differential lock");
        }
        if (singleLock == null) throw new IndexOutOfBoundsException("Differential lock index");
        if (!singleLockName.equals(deviceName)) throw new IllegalArgumentException("Unknown differential lock");
        return singleLock.capacity(singleLockCommand);
    }

    void clearOnFailure() { result.clear(); }

    void resetRangeState() {
        lockupCommand = 0;
        result.clear();
    }

    void reset() {
        active = nominal;
        lockupOverride = Double.NaN;
        lockupCommand = 0;
        result.clear();
        if (singleLock != null) singleLockCommand = singleLock.initialCommand();
        for (var channel : dryChannels) channel.reset();
    }

    /** Fluid, parallel lockup and axle coupling share actual engine/hub inertias. */
    void solve(SoftBodyVehicle vehicle, PowertrainDriveUnit u, float dt) {
        if (usesDryNetwork) { solveDryNetwork(vehicle, u, dt); return; }
        if (!Double.isFinite(u.splitCommand)) { u.couplingFailure(); return; }
        double gear = u.totalRatio(), speed = 0, compliance = 0, crossTerm = 0, axle = 0, axleResponse = 0;
        for (int i = 0; i < u.wheels.length; i++) {
            int w = u.wheels[i].wheelIndex();
            double inertia = vehicle.wheels.getDriveRotationalInertia(w);
            double velocity = vehicle.wheels.predictDriveAngularVelocity(w, dt);
            if (!(inertia > 1e-9) || !Double.isFinite(inertia) || !Double.isFinite(velocity)) { u.couplingFailure(); return; }
            double a = gear * outputMap(u.wheels, i), b = hasExtra ? splitMap[i] : 0;
            speed += a * velocity; compliance += a * a / inertia;
            axle += b * velocity; crossTerm += a * b / inertia; axleResponse += b * b / inertia;
        }
        double m = HydrodynamicCouplingSolver.multiplier(u.engine.angularVelocity, speed, active);
        double inverseEngine = 1 / u.parameters.inertia();
        double[] a = response, v = slip;
        a[0] = inverseEngine + m * m * compliance; a[1] = a[3] = inverseEngine + m * compliance;
        a[4] = inverseEngine + compliance; a[2] = a[6] = -m * crossTerm;
        a[5] = a[7] = -crossTerm; a[8] = axleResponse;
        v[0] = u.engine.angularVelocity - m * speed; v[1] = u.engine.angularVelocity - speed; v[2] = axle;
        double capacity = 0, coefficient = 0, exponent = 1;
        boolean dry = true;
        if (hasExtra) {
            dry = lsdEnabled || !splitViscous;
            capacity = singleLock != null ? singleLock.capacity(singleLockCommand) : u.splitCommand * splitCapacity;
            coefficient = u.splitCommand * splitViscosity; exponent = couplingExponent;
            if (lsdEnabled && singleLock == null) {
                // Freeze LSD capacity from an open-path preview; never commit preview forces.
                double predicted = 0;
                if (gear != 0) {
                    try {
                        HydrodynamicCouplingSolver.solve(dt, u.engine.angularVelocity, speed,
                                u.parameters.inertia(), compliance, lockupCommand, active, result);
                    } catch (IllegalArgumentException | ArithmeticException error) { u.couplingFailure(); return; }
                    predicted = gear * lsd.carrierRatio() * result.turbineDriveTorque;
                }
                double carrierSpeed = 0;
                for (int i = 0; i < u.wheels.length; i++)
                    carrierSpeed += u.wheels[i].ratio() * u.wheels[i].share()
                            * vehicle.wheels.predictDriveAngularVelocity(u.wheels[i].wheelIndex(), dt) / lsd.carrierRatio();
                capacity = LsdCouplingSolver.capacity(preload, driveCoef, coastCoef, predicted, carrierSpeed);
            }
        }
        double conductance = gear == 0 ? 0 : active.conductance(u.engine.angularVelocity, speed, m);
        try {
            MixedPassiveCouplingSolver.solveLinearFluid(dt, a, v, conductance,
                    gear == 0 ? 0 : active.fluidTorqueCapacity(),
                    gear == 0 ? 0 : active.lockupTorqueCapacity() * lockupCommand,
                    dry, coefficient, exponent, capacity, joint);
        } catch (IllegalArgumentException | ArithmeticException error) { u.couplingFailure(); return; }
        double fluid = joint.torque[0], lock = joint.torque[1], lambda = joint.torque[2];
        double input = fluid + lock, output = m * fluid + lock;
        if (!Float.isFinite((float) input) || !Double.isFinite(output)) { u.couplingFailure(); return; }
        for (int i = 0; i < u.wheels.length; i++) {
            double torque = gear * outputMap(u.wheels, i) * output - (hasExtra ? splitMap[i] * lambda : 0);
            if (!Float.isFinite((float) torque)) { u.couplingFailure(); return; }
            wheelTorques[i] = (float) torque;
        }
        result.nextPumpAV = u.engine.angularVelocity - dt * inverseEngine * input;
        result.nextTurbineAV = speed + dt * (compliance * output - crossTerm * lambda);
        u.advanceEngine(dt, input);
        for (int i = 0; i < u.wheels.length; i++)
            vehicle.wheels.applyDriveTorqueAndReaction(u.wheels[i].wheelIndex(), wheelTorques[i]);
        for (TorsionMountReactionSolver reaction : u.reactions)
            reaction.apply(vehicle.nodes, u.reactionRatio(reaction), output, lambda);
        recordResult(fluid, lock, m, input, output);
        u.transmittedTorque = (float) input;
    }

    /** One fluid channel shares the same implicit response matrix with the lockup and all dry branch locks. */
    private void solveDryNetwork(SoftBodyVehicle vehicle, PowertrainDriveUnit u, float dt) {
        if (!Double.isFinite(u.splitCommand)) { u.couplingFailure(); return; }
        int count = 2 + dryChannels.length;
        double gear = u.totalRatio(), speed = 0, compliance = 0;
        Arrays.fill(response, 0); Arrays.fill(slip, 0);
        Arrays.fill(cross, 0);
        for (double[] row : dryResponse) Arrays.fill(row, 0);
        for (int i = 0; i < u.wheels.length; i++) {
            int wheel = u.wheels[i].wheelIndex();
            double inertia = vehicle.wheels.getDriveRotationalInertia(wheel);
            double velocity = vehicle.wheels.predictDriveAngularVelocity(wheel, dt);
            if (!(inertia > 1e-9) || !Double.isFinite(inertia) || !Double.isFinite(velocity)) { u.couplingFailure(); return; }
            double output = gear * outputMap(u.wheels, i);
            speed += output * velocity; compliance += output * output / inertia;
            for (int channel = 0; channel < dryChannels.length; channel++) {
                double local = dryChannels[channel].coordinate.wheels()[i];
                slip[channel + 2] += local * velocity;
                cross[channel] += output * local / inertia;
                for (int other = 0; other < dryChannels.length; other++)
                    dryResponse[channel][other] += local * dryChannels[other].coordinate.wheels()[i] / inertia;
            }
        }
        double multiplier = HydrodynamicCouplingSolver.multiplier(u.engine.angularVelocity, speed, active);
        double inverseEngine = 1 / u.parameters.inertia();
        slip[0] = u.engine.angularVelocity - multiplier * speed;
        slip[1] = u.engine.angularVelocity - speed;
        response[0] = inverseEngine + multiplier * multiplier * compliance;
        response[1] = response[count] = inverseEngine + multiplier * compliance;
        response[count + 1] = inverseEngine + compliance;
        for (int channel = 0; channel < dryChannels.length; channel++) {
            int row = channel + 2;
            double c = cross[channel];
            response[row] = -multiplier * c; response[row * count] = -multiplier * c;
            response[count + row] = -c; response[row * count + 1] = -c;
            for (int other = 0; other < dryChannels.length; other++)
                response[row * count + other + 2] = dryResponse[channel][other];
        }
        dryCapacities[0] = gear == 0 ? 0 : active.lockupTorqueCapacity() * lockupCommand;
        for (int channel = 0; channel < dryChannels.length; channel++)
            dryCapacities[channel + 1] = dryChannels[channel].capacity(u.splitCommand);
        double conductance = gear == 0 ? 0 : active.conductance(u.engine.angularVelocity, speed, multiplier);
        try {
            MixedPassiveCouplingSolver.solveLinearFluidWithDryChannels(dt, count, response, slip,
                    conductance, gear == 0 ? 0 : active.fluidTorqueCapacity(),
                    dryCapacities, joint);
        } catch (IllegalArgumentException | ArithmeticException error) { u.couplingFailure(); return; }
        double fluid = joint.torque[0], lock = joint.torque[1], output = multiplier * fluid + lock;
        double input = fluid + lock;
        if (!Float.isFinite((float) input) || !Double.isFinite(output)) { u.couplingFailure(); return; }
        for (int i = 0; i < u.wheels.length; i++) {
            double torque = gear * outputMap(u.wheels, i) * output;
            for (int channel = 0; channel < dryChannels.length; channel++)
                torque -= dryChannels[channel].coordinate.wheels()[i] * joint.torque[channel + 2];
            if (!Float.isFinite((float) torque)) { u.couplingFailure(); return; }
            wheelTorques[i] = (float) torque;
        }
        double turbineAcceleration = compliance * output;
        for (int channel = 0; channel < dryChannels.length; channel++)
            turbineAcceleration -= cross[channel] * joint.torque[channel + 2];
        result.nextPumpAV = u.engine.angularVelocity - dt * inverseEngine * input;
        result.nextTurbineAV = speed + dt * turbineAcceleration;
        u.advanceEngine(dt, input);
        for (int i = 0; i < u.wheels.length; i++)
            vehicle.wheels.applyDriveTorqueAndReaction(u.wheels[i].wheelIndex(), wheelTorques[i]);
        for (int r = 0; r < u.reactions.length; r++) {
            TorsionMountReactionSolver reaction = u.reactions[r];
            double moment = u.reactionRatio(reaction) * reactionMainFactors[r] * output;
            for (int channel = 0; channel < dryChannels.length; channel++)
                moment += reactionFactors[r][channel] * joint.torque[channel + 2];
            reaction.applyInputTorque(vehicle.nodes, moment);
        }
        recordResult(fluid, lock, multiplier, input, output);
        u.transmittedTorque = (float) input;
    }

    private void recordResult(double fluid, double lock, double multiplier, double input, double output) {
        result.fluidTorque = fluid;
        result.lockupTorque = lock;
        result.multiplier = multiplier;
        result.pumpLoadTorque = input;
        result.turbineDriveTorque = output;
        result.housingTorque = (1 - multiplier) * fluid;
        result.fluidDissipationPower = joint.dissipationPower[0];
        result.lockupDissipationPower = joint.dissipationPower[1];
    }
}
