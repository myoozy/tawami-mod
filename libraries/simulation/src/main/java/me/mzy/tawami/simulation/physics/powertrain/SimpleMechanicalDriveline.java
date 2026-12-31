// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.CenterLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.LsdLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.SplitLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.WheelLink;

/**
 * Single-clutch mechanical driveline paths outside CoupledDriveline:
 * single split/center coupling, single-axle LSD/lock, and open differential.
 */
final class SimpleMechanicalDriveline {
    private final LsdLink lsd;
    private final SplitLink split;
    private final CenterLink center;
    private final DifferentialLockPolicy differentialLock;
    private final String lockName;
    private double differentialLockCommand;
    private final double preload, driveCoef, coastCoef;
    private final boolean lsdEnabled, splitViscous;
    private final double couplingRatio, splitCapacity, splitViscosity, couplingExponent;
    private final double[] primaryMap, splitMap;
    private final float[] wheelTorques;

    SimpleMechanicalDriveline(int wheelCount, PowertrainDriveUnit.LocalCouplingConfig local) {
        this.lsd = local.lsd();
        this.split = local.split();
        this.center = local.center();
        this.differentialLock = local.differentialLock();
        this.lockName = lsd != null ? lsd.device().name() : center != null ? center.device().name() : null;
        this.preload = local.preload();
        this.driveCoef = local.driveCoef();
        this.coastCoef = local.coastCoef();
        this.lsdEnabled = local.lsdEnabled();
        this.splitViscous = local.splitViscous();
        this.couplingRatio = local.couplingRatio();
        this.splitCapacity = local.splitCapacity();
        this.splitViscosity = local.splitViscosity();
        this.couplingExponent = local.couplingExponent();
        this.primaryMap = local.primaryMap();
        this.splitMap = local.splitMap();
        this.wheelTorques = new float[wheelCount];
        reset();
    }

    int lockCount() { return differentialLock != null ? 1 : 0; }

    String lockName(int index) {
        if (index != 0 || differentialLock == null) throw new IndexOutOfBoundsException("Differential lock index");
        return lockName;
    }

    void setLock(String deviceName, double command) {
        if (differentialLock == null) throw new IndexOutOfBoundsException("Differential lock index");
        if (!lockName.equals(deviceName)) throw new IllegalArgumentException("Unknown differential lock");
        differentialLock.capacity(command);
        differentialLockCommand = command;
    }

    double lockCapacity(String deviceName) {
        if (differentialLock == null) throw new IndexOutOfBoundsException("Differential lock index");
        if (!lockName.equals(deviceName)) throw new IllegalArgumentException("Unknown differential lock");
        return differentialLock.capacity(differentialLockCommand);
    }

    void reset() {
        if (differentialLock != null) differentialLockCommand = differentialLock.initialCommand();
    }

    void solve(SoftBodyVehicle vehicle, PowertrainDriveUnit unit, float dt) {
        if (split != null || center != null) { solveAxleCoupling(vehicle, unit, dt); return; }
        if (lsd != null && lsdEnabled) { solveLsd(vehicle, unit, dt); return; }
        solveOpen(vehicle, unit, dt);
    }

    private void solveOpen(SoftBodyVehicle vehicle, PowertrainDriveUnit unit, float dt) {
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
        float transfer = unit.clutch.solve(dt, unit.engine.angularVelocity, outputSpeed,
                unit.parameters.inertia(), connected ? 1 / inverseInertia : 1, unit.effectivePedal, connected);
        unit.advanceEngine(dt, transfer);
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

    private void solveLsd(SoftBodyVehicle vehicle, PowertrainDriveUnit unit, float dt) {
        WheelLink left = unit.wheels[lsd.leftLink()], right = unit.wheels[lsd.rightLink()];
        double jl = vehicle.wheels.getDriveRotationalInertia(left.wheelIndex());
        double jr = vehicle.wheels.getDriveRotationalInertia(right.wheelIndex());
        if (!(jl > 1e-9) || !(jr > 1e-9) || !Double.isFinite(jl) || !Double.isFinite(jr)) { unit.couplingFailure(); return; }
        double wl = vehicle.wheels.predictDriveAngularVelocity(left.wheelIndex(), dt);
        double wr = vehicle.wheels.predictDriveAngularVelocity(right.wheelIndex(), dt);
        double dl = lsd.leftRatio(), dr = lsd.rightRatio();
        double gear = unit.totalRatio(), carrierRatio = gear * lsd.carrierRatio();
        double al = carrierRatio * dl * .5, ar = carrierRatio * dr * .5;
        double drivenSpeed = al * wl + ar * wr;
        double invOutput = al * al / jl + ar * ar / jr;
        double gcc = 1 / unit.parameters.inertia() + invOutput;
        double gcd = -al * dl / jl + ar * dr / jr;
        double gdd = dl * dl / jl + dr * dr / jr;
        boolean connected = gear != 0;
        double prediction = unit.clutch.predict(dt, unit.engine.angularVelocity, drivenSpeed,
                unit.parameters.inertia(), connected ? 1 / invOutput : 1, unit.effectivePedal, connected);
        double c = differentialLock != null ? differentialLock.capacity(differentialLockCommand)
                : LsdCouplingSolver.capacity(preload, driveCoef, coastCoef,
                carrierRatio * prediction, .5 * (dl * vehicle.wheels.getAngularVelocity(left.wheelIndex())
                        + dr * vehicle.wheels.getAngularVelocity(right.wheelIndex())));
        double slip = unit.engine.angularVelocity - drivenSpeed;
        if (!unit.clutch.solveWithDifferential(dt, slip, dl * wl - dr * wr, gcc, gcd, gdd, unit.effectivePedal, connected, c)) {
            unit.couplingFailure();
            return;
        }
        float transfer = unit.clutch.coupledClutchTorque();
        double lambda = unit.clutch.couplingTorque();
        double tl = al * transfer - dl * lambda, tr = ar * transfer + dr * lambda;
        if (!Float.isFinite((float) tl) || !Float.isFinite((float) tr)) { unit.couplingFailure(); return; }
        unit.clutch.commitCoupled();
        unit.advanceEngine(dt, transfer);
        vehicle.wheels.applyDriveTorqueAndReaction(left.wheelIndex(), (float) tl);
        vehicle.wheels.applyDriveTorqueAndReaction(right.wheelIndex(), (float) tr);
        for (TorsionMountReactionSolver reaction : unit.reactions)
            reaction.apply(vehicle.nodes, unit.reactionRatio(reaction), transfer, lambda);
        unit.transmittedTorque = transfer;
    }

    private void solveAxleCoupling(SoftBodyVehicle vehicle, PowertrainDriveUnit unit, float dt) {
        if (!Double.isFinite(unit.splitCommand)) { unit.couplingFailure(); return; }
        double gear = unit.totalRatio(), r = gear * couplingRatio;
        double primarySpeed = 0, secondarySlip = 0;
        double gcc = 1 / unit.parameters.inertia(), gcd = 0, gdd = 0;
        for (int i = 0; i < unit.wheels.length; i++) {
            int w = unit.wheels[i].wheelIndex();
            double j = vehicle.wheels.getDriveRotationalInertia(w);
            if (!(j > 1e-9) || !Double.isFinite(j)) { unit.couplingFailure(); return; }
            double speed = vehicle.wheels.predictDriveAngularVelocity(w, dt);
            // B_c=[1,-R*a], B_s=[0,p-s]. a=p for splitshaft, or f*p+(1-f)*s for center.
            // There is no intermediate rotor:
            // these Jacobians map the two slips directly onto engine and actual hub DOFs.
            double a = r * primaryMap[i], b = splitMap[i];
            primarySpeed += a * speed;
            secondarySlip += b * speed;
            gcc += a * a / j;
            gcd -= a * b / j;
            gdd += b * b / j;
        }
        double capacity = differentialLock == null ? unit.splitCommand * splitCapacity
                : differentialLock.capacity(differentialLockCommand);
        double coefficient = unit.splitCommand * splitViscosity;
        boolean solved = center != null && splitViscous
                ? unit.clutch.solveWithCenter(dt, unit.engine.angularVelocity - primarySpeed, secondarySlip,
                        gcc, gcd, gdd, unit.effectivePedal, gear != 0, capacity, coefficient, couplingExponent)
                : unit.clutch.solveWithSplit(dt, unit.engine.angularVelocity - primarySpeed, secondarySlip,
                        gcc, gcd, gdd, unit.effectivePedal, gear != 0, capacity, splitViscous, coefficient);
        if (!solved) { unit.couplingFailure(); return; }
        float tau = unit.clutch.coupledClutchTorque();
        double lambda = unit.clutch.couplingTorque();
        // Validate every mapped torque before committing either elastic memory or forces.
        // Wheels receive forces once; their velocities are integrated later by the soft body.
        for (int i = 0; i < unit.wheels.length; i++) {
            double torque = r * primaryMap[i] * tau - splitMap[i] * lambda;
            if (!Float.isFinite((float) torque)) { unit.couplingFailure(); return; }
            wheelTorques[i] = (float) torque;
        }
        unit.clutch.commitCoupled();
        unit.advanceEngine(dt, tau);
        for (int i = 0; i < unit.wheels.length; i++)
            vehicle.wheels.applyDriveTorqueAndReaction(unit.wheels[i].wheelIndex(), wheelTorques[i]);
        for (TorsionMountReactionSolver reaction : unit.reactions)
            reaction.apply(vehicle.nodes, unit.reactionRatio(reaction), tau, lambda);
        unit.transmittedTorque = tau;
    }
}
