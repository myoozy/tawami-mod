/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (c) 2026 M1AO
 * Rotational dynamics and interpolation independently authored.
 * Idle rescue follows the user-confirmed original Tawami idleControllerOutput
 * in PowertrainSystem.java at 73653a9, consulted only for that control method.
 * This attribution does not extend to the rest of that mixed-source file.
 */
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.Objects;

/** A single naturally aspirated shaft, with torque in Nm and angular velocity in rad/s. */
public final class NaturallyAspiratedEngineSolver {
    public enum LimiterMode { HARD, SOFT }
    /** Existing authored soft selects the project averaged limiter; other values retain hard fallback. */
    public static LimiterMode limiterMode(Object authored) { return "soft".equals(authored)?LimiterMode.SOFT:LimiterMode.HARD; }
    private static final double RPM_TO_RAD_PER_SECOND = Math.PI / 30.0;
    // Original Tawami controller's reserve opening above the balanced load.
    private static final double IDLE_THROTTLE_RESERVE = 0.05;

    private NaturallyAspiratedEngineSolver() {}

    public static final class State {
        public double angularVelocity;
        public double combustionTorque;
        public double actualThrottle;
        /** Speed-derived combustion eligibility with ignition implicitly enabled; not an on/off command. */
        public boolean running;
        public boolean limiterActive;
        /** Last-step control output, not a physical state or cylinder firing history. */
        public double limiterCutFraction;
        private final PreparedStep preparedStep = new PreparedStep(this);
    }

    /**
     * Reused, physics-owner work data, not another dynamic state or a cross-thread
     * snapshot. Values describe the beginning of a step, before shaft integration.
     * They remain readable after advance until the next prepare or reset. Retaining
     * this object does not retain a historical copy: the next prepare overwrites it.
     */
    public static final class PreparedStep {
        private final State owner;
        private Parameters parameters;
        private boolean valid, ready, runningBegin, runningForStep, limiterActive;
        private double omega, rpm, available, actualThrottle, torqueFactor, combustionTorque;
        private double starterTorque, dt, loadTorque, limiterCutFraction;

        private PreparedStep(State owner) { this.owner = owner; }
        private void requireValues() {
            if (!valid) throw new IllegalStateException("No valid prepared combustion step");
        }
        public boolean isReady() { return ready; }
        public double angularVelocityBegin() { requireValues(); return omega; }
        public double rpmBegin() { requireValues(); return rpm; }
        public double availableBaseTorque() { requireValues(); return available; }
        public double actualThrottle() { requireValues(); return actualThrottle; }
        public double torqueFactor() { requireValues(); return torqueFactor; }
        public double baseCombustionTorque() { requireValues(); return combustionTorque; }
        public boolean runningForStep() { requireValues(); return runningForStep; }
        public boolean limiterActive() { requireValues(); return limiterActive; }
        public double limiterCutFraction() { requireValues(); return limiterCutFraction; }
        public double starterTorque() { requireValues(); return starterTorque; }
        /** Project base combustion power, not exhaust power or net shaft power. */
        public double positiveCombustionPower() {
            requireValues();
            double power = combustionTorque * Math.max(omega, 0.0);
            if (!Double.isFinite(power)) throw new IllegalStateException("Prepared combustion power overflow");
            return power;
        }
        /** Project request proxy before mechanical limiting, not exhaust heat.
         * Preserves opening/reduction/stall semantics and excludes starter energy. */
        public double positiveRequestedCombustionPower() {
            requireValues();
            double power = runningForStep ? available * actualThrottle * torqueFactor * Math.max(omega, 0.0) : 0.0;
            if (!Double.isFinite(power)) throw new IllegalStateException("Prepared request power overflow");
            return power;
        }
    }

    /** Immutable configuration. Scalar/curve sampling is allocation-free; only copy methods export arrays.
     * dynamicFriction is viscous torque per rad/s. Constructor copies arrays once during setup. */
    public static final class Parameters {
        private final boolean electric;
        private final double inertia, idleRPM, maxRPM, friction, dynamicFriction;
        private final double starterTorque, starterMaxRPM, crankingRPM, peakTorque;
        private final double[] rpm, torque;
        private final LimiterMode limiterMode;
        public Parameters(double inertia, double idleRPM, double maxRPM,
                          double friction, double dynamicFriction, double starterTorque,
                          double starterMaxRPM, double crankingRPM, double[] rpm, double[] torque) {
            this(inertia,idleRPM,maxRPM,friction,dynamicFriction,starterTorque,starterMaxRPM,crankingRPM,rpm,torque,LimiterMode.HARD);
        }
        public Parameters(double inertia, double idleRPM, double maxRPM,
                          double friction, double dynamicFriction, double starterTorque,
                          double starterMaxRPM, double crankingRPM, double[] rpm, double[] torque, LimiterMode limiterMode) {
            this(inertia, idleRPM, maxRPM, friction, dynamicFriction, starterTorque, starterMaxRPM,
                    crankingRPM, rpm, torque, limiterMode, false);
        }

        static Parameters motor(double inertia, double maxRPM, double friction, double damping,
                                double[] rpm, double[] torque) {
            return new Parameters(inertia, 0, maxRPM, friction, damping, 0, 0, 0, rpm, torque, LimiterMode.HARD, true);
        }

        private Parameters(double inertia, double idleRPM, double maxRPM, double friction, double dynamicFriction,
                           double starterTorque, double starterMaxRPM, double crankingRPM, double[] rpm,
                           double[] torque, LimiterMode limiterMode, boolean electric) {
            this.electric = electric;
            this.limiterMode=Objects.requireNonNull(limiterMode,"limiterMode");
            this.inertia = inertia; this.idleRPM = idleRPM; this.maxRPM = maxRPM;
            this.friction = friction; this.dynamicFriction = dynamicFriction;
            this.starterTorque = starterTorque; this.starterMaxRPM = starterMaxRPM; this.crankingRPM = crankingRPM;
            positive(inertia, "inertia");
            if (!electric) positive(idleRPM, "idleRPM");
            positive(maxRPM, "maxRPM");
            nonnegative(friction, "friction");
            nonnegative(dynamicFriction, "dynamicFriction");
            nonnegative(starterTorque, "starterTorque");
            nonnegative(starterMaxRPM, "starterMaxRPM");
            if (!electric) positive(crankingRPM, "crankingRPM");
            if (crankingRPM > idleRPM || idleRPM >= maxRPM) {
                throw new IllegalArgumentException("Require crankingRPM <= idleRPM < maxRPM");
            }
            Objects.requireNonNull(rpm, "rpm");
            Objects.requireNonNull(torque, "torque");
            if (rpm.length == 0 || rpm.length != torque.length) {
                throw new IllegalArgumentException("Torque curve must have matching nonempty arrays");
            }
            this.rpm = rpm.clone();
            this.torque = torque.clone();
            double peak = 0;
            for (int i = 0; i < this.rpm.length; i++) {
                nonnegative(this.rpm[i], "curve rpm");
                nonnegative(this.torque[i], "curve torque");
                peak = Math.max(peak, this.torque[i]);
                if (i > 0 && this.rpm[i] <= this.rpm[i - 1]) {
                    throw new IllegalArgumentException("Curve rpm must be strictly increasing");
                }
            }
            peakTorque = peak;
        }

        public double inertia() { return inertia; }
        public double idleRPM() { return idleRPM; }
        public double maxRPM() { return maxRPM; }
        public LimiterMode limiterMode() { return limiterMode; }
        /** One global project band: last3% of maxRPM, capped at half the idle-to-limit gap. */
        public double softLimiterWidthRPM() { return Math.min(.03*maxRPM,.5*(maxRPM-idleRPM)); }
        public double limiterRetainedFraction(double speedRPM) {
            return limiterRetainedFraction(speedRPM,limiterMode);
        }
        public double limiterRetainedFraction(double speedRPM,LimiterMode mode) {
            finite(speedRPM,"limiter rpm");
            if(speedRPM>=maxRPM)return 0;
            if(Objects.requireNonNull(mode,"mode")==LimiterMode.HARD)return 1;
            return clamp((maxRPM-speedRPM)/softLimiterWidthRPM(),0,1);
        }
        public double friction() { return friction; }
        public double dynamicFriction() { return dynamicFriction; }
        public double starterTorque() { return starterTorque; }
        public double starterMaxRPM() { return starterMaxRPM; }
        public double crankingRPM() { return crankingRPM; }
        public double peakTorque() { return peakTorque; }
        public int curvePointCount() { return rpm.length; }
        public double curveRpmAt(int index) { return rpm[index]; }
        public double curveTorqueAt(int index) { return torque[index]; }
        /** Allocation-free base-curve interpolation; boost models can sample without copying arrays. */
        public double torqueAtRpm(double speedRPM) {
            finite(speedRPM, "curve sample rpm");
            return curveTorque(this, speedRPM);
        }
        /** Allocates a defensive copy for setup/export, not physics substeps. */
        public double[] copyRpmCurve() { return rpm.clone(); }
        /** Allocates a defensive copy for setup/export, not physics substeps. */
        public double[] copyTorqueCurve() { return torque.clone(); }
    }

    public static void reset(State state, Parameters parameters) {
        Objects.requireNonNull(state, "state");
        Objects.requireNonNull(parameters, "parameters");
        state.preparedStep.valid = state.preparedStep.ready = false;
        state.angularVelocity = parameters.idleRPM * RPM_TO_RAD_PER_SECOND;
        state.combustionTorque = 0.0;
        state.actualThrottle = 0.0;
        state.running = true;
        state.limiterActive = false;
        state.limiterCutFraction = 0;
    }

    /** Positive loadTorque opposes forward rotation; negative loadTorque drives it. */
    public static void step(State state, Parameters parameters, double dt,
                            double throttle, boolean starter, double loadTorque) {
        step(state, parameters, dt, throttle, starter, loadTorque, 1.0);
    }

    /**
     * Explicit combustion reduction command, applied after idle rescue and fuel
     * cutoff. It does not reduce starter torque, opposing load, or mechanical losses.
     * This actuator supplies no shift scheduling or torque coordination controller.
     */
    public static void step(State state, Parameters parameters, double dt,
                            double throttle, boolean starter, double loadTorque,
                            double torqueFactor) {
        advance(prepare(state, parameters, dt, throttle, starter, loadTorque, torqueFactor));
    }

    public static PreparedStep prepare(State state, Parameters parameters, double dt,
                                       double throttle, boolean starter, double loadTorque) {
        return prepare(state, parameters, dt, throttle, starter, loadTorque, 1.0);
    }

    /** Prepares base combustion without changing any public engine state. */
    public static PreparedStep prepare(State state, Parameters parameters, double dt,
                                       double throttle, boolean starter, double loadTorque,
                                       double torqueFactor) {
        return prepare(state,parameters,dt,throttle,starter,loadTorque,torqueFactor,
                Objects.requireNonNull(parameters,"parameters").limiterMode());
    }
    /** Physics-owner control override; immutable authored parameters are not changed. */
    public static PreparedStep prepare(State state, Parameters parameters, double dt,
                            double throttle, boolean starter, double loadTorque,
                            double torqueFactor,LimiterMode mode) {
        Objects.requireNonNull(state, "state");
        PreparedStep prepared = state.preparedStep;
        prepared.valid = prepared.ready = false;
        Objects.requireNonNull(parameters, "parameters");
        positive(dt, "dt");
        finite(throttle, "throttle");
        finite(loadTorque, "loadTorque");
        finite(state.angularVelocity, "angularVelocity");
        finite(torqueFactor, "torqueFactor");
        if (torqueFactor < 0 || torqueFactor > 1)
            throw new IllegalArgumentException("torqueFactor must be in [0,1]");
        double omega = state.angularVelocity;
        double rpm = omega / RPM_TO_RAD_PER_SECOND;
        // Ignition is implicitly on. Either the starter or driveline backdrive can
        // bring the crank to firing speed; a previous stall must not latch fuel off.
        boolean running = parameters.electric || rpm >= parameters.crankingRPM;
        double retained = running?parameters.limiterRetainedFraction(rpm,mode):1;
        boolean limiter = retained < 1;
        double available = curveTorque(parameters, parameters.electric ? Math.abs(rpm) : rpm);
        double actualThrottle = 0.0;
        double combustionTorque = 0.0;
        if (running) {
            double idleThrottle = 0.0;
            if (!parameters.electric && rpm < parameters.idleRPM) {
                // Directly balance this model's losses/opposing load, then reserve
                // 5% opening to lift the crank above idle. Yield completely at target.
                double balanceTorque = parameters.friction + parameters.dynamicFriction * omega
                        + Math.max(0.0, loadTorque);
                idleThrottle = available > 0.0
                        ? balanceTorque / available + IDLE_THROTTLE_RESERVE : 1.0;
            }
            actualThrottle = clamp(Math.max(throttle, idleThrottle), 0.0, 1.0);
            // Limiting cuts combustion, not the commanded throttle opening.
            // This abstraction does not distinguish fuel cut from ignition cut
            // and supplies no exhaust afterburn energy to the turbo observer.
            if(retained>0) {
                combustionTorque = available * actualThrottle;
                if(limiter)combustionTorque *= retained;
            }
        }
        combustionTorque *= torqueFactor;
        double startTorque = starter && rpm < parameters.starterMaxRPM ? parameters.starterTorque : 0.0;
        prepared.parameters = parameters;
        prepared.dt = dt;
        prepared.loadTorque = loadTorque;
        prepared.omega = omega;
        prepared.rpm = rpm;
        prepared.runningBegin = state.running;
        prepared.runningForStep = running;
        prepared.limiterActive = limiter;
        prepared.limiterCutFraction = 1-retained;
        prepared.available = available;
        prepared.actualThrottle = actualThrottle;
        prepared.torqueFactor = torqueFactor;
        prepared.combustionTorque = combustionTorque;
        prepared.starterTorque = startTorque;
        prepared.valid = prepared.ready = true;
        return prepared;
    }

    /** Consumes one prepared step at its original starting state; no boost is applied. */
    public static void advance(PreparedStep prepared) {
        advanceWithCombustionGain(prepared,1.0);
    }

    static void advanceMotor(PreparedStep step, double regen) {
        if (!step.ready || !step.parameters.electric) throw new IllegalStateException("Expected prepared motor");
        if (regen > 0) {
            double fade = Math.min(1, Math.abs(step.rpm) / (.05 * step.parameters.maxRPM));
            double requested = regen * fade * step.available * step.torqueFactor;
            // Limit the braking impulse to the remaining momentum along the initial direction.
            double direction = Math.signum(step.omega);
            double stopping = Math.abs(step.omega) * step.parameters.inertia / step.dt
                    + direction * (step.combustionTorque - step.loadTorque);
            step.combustionTorque -= direction * Math.min(requested, Math.max(0, stopping));
        }
        advance(step);
    }

    /** Isolated project baseline seam; legacy runtime callers retain unit gain.
     * Scales only post-control combustion, preserving the prepared base power.
     * The caller owns gain sampling and exhaust-supply policy. */
    public static void advanceWithCombustionGain(PreparedStep prepared,double gain) {
        Objects.requireNonNull(prepared, "prepared");
        if (!prepared.ready) throw new IllegalStateException("Prepared step is absent or already consumed");
        finite(gain,"combustion gain");
        if(gain<0)throw new IllegalArgumentException("Combustion gain must be >=0");
        double combustion=prepared.combustionTorque*gain;
        finite(combustion,"scaled combustion torque");
        State state = prepared.owner;
        if (Double.doubleToRawLongBits(state.angularVelocity) != Double.doubleToRawLongBits(prepared.omega)
                || state.running != prepared.runningBegin) {
            throw new IllegalStateException("Engine changed since combustion preparation");
        }
        prepared.ready = false;
        Parameters parameters = prepared.parameters;
        double omega = prepared.omega;
        double dt = prepared.dt;
        double startTorque = prepared.starterTorque;
        double loadTorque = prepared.loadTorque;
        state.running = prepared.runningForStep;
        state.limiterActive = prepared.limiterActive;
        state.limiterCutFraction = prepared.limiterCutFraction;
        state.actualThrottle = prepared.actualThrottle;
        state.combustionTorque = combustion;
        double drivenOmega = omega + dt * (state.combustionTorque + startTorque - loadTorque) / parameters.inertia;
        // Backward Euler for viscous loss; shrink Coulomb loss to stop exactly at zero.
        double remainingSpeed = Math.max(0.0, Math.abs(drivenOmega) - dt * parameters.friction / parameters.inertia);
        double nextOmega = Math.copySign(remainingSpeed / (1.0 + dt * parameters.dynamicFriction / parameters.inertia), drivenOmega);
        finite(nextOmega, "integrated angularVelocity");
        state.angularVelocity = nextOmega;
        state.running = parameters.electric || nextOmega / RPM_TO_RAD_PER_SECOND >= parameters.crankingRPM;
    }

    private static double curveTorque(Parameters parameters, double rpm) {
        // Project policy: no authored torque outside the curve domain.
        if (rpm < parameters.rpm[0] || rpm > parameters.rpm[parameters.rpm.length - 1]) return 0.0;
        if (rpm == parameters.rpm[0]) return parameters.torque[0];
        for (int i = 1; i < parameters.rpm.length; i++) {
            if (rpm <= parameters.rpm[i]) {
                double fraction = (rpm - parameters.rpm[i - 1]) / (parameters.rpm[i] - parameters.rpm[i - 1]);
                return parameters.torque[i - 1] * (1.0 - fraction) + parameters.torque[i] * fraction;
            }
        }
        return parameters.torque[parameters.torque.length - 1];
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private static void finite(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
    }

    private static void positive(double value, String name) {
        finite(value, name);
        if (value <= 0.0) throw new IllegalArgumentException(name + " must be positive");
    }

    private static void nonnegative(double value, String name) {
        finite(value, name);
        if (value < 0.0) throw new IllegalArgumentException(name + " must be nonnegative");
    }
}
