// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.Arrays;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;

/**
 * Specialized nonlinear central-damper dual-clutch driveline:
 * two elastic clutch channels paired with one power-law viscous channel.
 */
final class NonlinearDctDriveline {
    private final double dctStiffness, dctDamping;
    private final boolean hasSplit;
    private final double couplingRatio, splitCapacity, splitViscosity, couplingExponent;
    private final double[] primaryMap, splitMap;
    private final float[] wheelTorques;

    private final NonlinearJointCouplingSolver.Workspace workspace = new NonlinearJointCouplingSolver.Workspace();
    private final double[] response = new double[9];
    private final double[] slip = new double[3];
    private final double[] stiffness = new double[3];
    private final double[] damping = new double[3];
    private final double[] capacity = new double[3];
    private final double[] angle = new double[3];

    NonlinearDctDriveline(int wheelCount, double dctStiffness, double dctDamping,
                          PowertrainDriveUnit.LocalCouplingConfig local) {
        this.dctStiffness = dctStiffness;
        this.dctDamping = dctDamping;
        this.hasSplit = local.split() != null;
        this.couplingRatio = local.couplingRatio();
        this.splitCapacity = local.splitCapacity();
        this.splitViscosity = local.splitViscosity();
        this.couplingExponent = local.couplingExponent();
        this.primaryMap = local.primaryMap();
        this.splitMap = local.splitMap();
        this.wheelTorques = new float[wheelCount];
    }

    double elasticEnergy() {
        return .5 * (stiffness[0] * angle[0] * angle[0] + stiffness[1] * angle[1] * angle[1]);
    }

    void reset() {
        Arrays.fill(angle, 0);
        Arrays.fill(stiffness, 0);
        Arrays.fill(workspace.torque, 0);
    }

    void solve(SoftBodyVehicle vehicle, PowertrainDriveUnit u, float dt) {
        if (!Double.isFinite(u.splitCommand)) { u.couplingFailure(); return; }
        u.dct.select(u.gearbox.index());
        u.dct.step(dt);
        double range = u.rangePrefix[u.ranges.length];
        if (range != u.dctRangeProduct) Arrays.fill(angle, 0);
        u.dctRangeProduct = range;
        for (int i = 0; i < 2; i++) if (u.dctGeneration[i] != u.dct.generation(i)) {
            angle[i] = 0;
            u.dctGeneration[i] = u.dct.generation(i);
        }
        double g0 = u.dct.ratio(0) * range, g1 = u.dct.ratio(1) * range;
        final int n = 3;
        Arrays.fill(response, 0);
        Arrays.fill(slip, 0);
        response[0] = response[n + 1] = response[1] = response[n] = 1 / u.parameters.inertia();
        slip[0] = slip[1] = u.engine.angularVelocity;
        for (int i = 0; i < u.wheels.length; i++) {
            int w = u.wheels[i].wheelIndex();
            double inertia = vehicle.wheels.getDriveRotationalInertia(w);
            double speed = vehicle.wheels.predictDriveAngularVelocity(w, dt);
            if (!(inertia > 1e-9) || !Double.isFinite(inertia) || !Double.isFinite(speed)) { u.couplingFailure(); return; }
            double map = hasSplit ? couplingRatio * primaryMap[i] : u.wheels[i].ratio() * u.wheels[i].share();
            double a0 = g0 * map, a1 = g1 * map, b = splitMap[i];
            slip[0] -= a0 * speed; slip[1] -= a1 * speed;
            response[0] += a0 * a0 / inertia; response[1] += a0 * a1 / inertia;
            response[n] += a1 * a0 / inertia; response[n + 1] += a1 * a1 / inertia;
            slip[2] += b * speed;
            response[2] -= a0 * b / inertia; response[6] -= a0 * b / inertia;
            response[5] -= a1 * b / inertia; response[7] -= a1 * b / inertia;
            response[8] += b * b / inertia;
        }
        for (int i = 0; i < 2; i++) {
            double e = u.dct.engagement(i) * (1 - u.effectivePedal);
            capacity[i] = e * u.effectiveDryCapacity;
            double nextStiffness = e * dctStiffness;
            angle[i] = JointCouplingSolver.rebaseAngleForStiffness(angle[i], stiffness[i], nextStiffness);
            stiffness[i] = nextStiffness;
            damping[i] = e * 2 * dctDamping * Math.sqrt(dctStiffness / response[i * n + i]);
        }
        try {
            capacity[2] = u.splitCommand * splitCapacity;
            damping[2] = u.splitCommand * splitViscosity;
            NonlinearJointCouplingSolver.solve(dt, response, slip, stiffness, damping,
                    capacity, angle, damping[2], couplingExponent, workspace);
        } catch (IllegalArgumentException | ArithmeticException failure) { u.couplingFailure(); return; }
        double t0 = workspace.torque[0], t1 = workspace.torque[1], lambda = workspace.torque[2];
        double weighted = g0 * t0 + g1 * t1;
        double load = t0 + t1;
        if (!Float.isFinite((float) load)) { u.couplingFailure(); return; }
        for (int i = 0; i < u.wheels.length; i++) {
            double map = hasSplit ? couplingRatio * primaryMap[i] : u.wheels[i].ratio() * u.wheels[i].share();
            double torque = map * weighted - splitMap[i] * lambda;
            if (!Float.isFinite((float) torque)) { u.couplingFailure(); return; }
            wheelTorques[i] = (float) torque;
        }
        for (int i = 0; i < n; i++) angle[i] = workspace.nextAngle[i];
        u.committedDctTorque[0] = t0;
        u.committedDctTorque[1] = t1;
        u.advanceEngine(dt, load);
        for (int i = 0; i < u.wheels.length; i++)
            vehicle.wheels.applyDriveTorqueAndReaction(u.wheels[i].wheelIndex(), wheelTorques[i]);
        for (TorsionMountReactionSolver reaction : u.reactions) {
            double local = (u.dct.ratio(0) * t0 + u.dct.ratio(1) * t1) * u.rangePrefix[reaction.rangeDepth()];
            reaction.apply(vehicle.nodes, 1, local, lambda);
        }
        u.transmittedTorque = (float) load;
    }
}
