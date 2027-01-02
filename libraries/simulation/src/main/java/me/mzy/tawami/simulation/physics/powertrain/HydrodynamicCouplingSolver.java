/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Model derivation and design inputs: docs/powertrain/powertrain-hydraulic-cvt-model.md.
 * Current reuse and provenance boundaries: docs/provenance/powertrain-current-dependency-audit.md.
 *
 * Original passive three-port hydraulic surrogate, with a parallel dry lockup clutch.
 * This is not a measured converter characteristic or a reproduction of another engine.
 * A step freezes the selected turbine/pump torque multiplier m and Euler/Föttinger speed
 * scale (|pumpAV| + m*|turbineAV|) on free endpoint speeds, then solves both fluid
 * torque and bounded lockup torque together using backward Euler.
 * Pump torque opposes delta = pumpAV - m*turbineAV with conductance
 * g = coefficient * (|pumpAV| + m*|turbineAV|), reducing to coefficient*pumpAV^2 at stall
 * and coefficient*(pumpAV^2 - (m*turbineAV)^2) in forward operation. Turbine torque is
 * m times pump fluid torque. The stator/housing receives (1-m)*fluidTorque, conserving
 * angular momentum. Fluid dissipation is fluidTorque*delta >= 0, lockup dissipation is
 * lockTorque*(pumpAV-turbineAV) >= 0 at the end of the step.
 */
public final class HydrodynamicCouplingSolver {
    /** Tawami engineering choices, not inferred upstream constants or measured calibration. */
    public static final double REFERENCE_DIAMETER = .30;
    public static final double REFERENCE_STIFFNESS = 10;
    public static final double REFERENCE_TORQUE = 250;
    public static final double REFERENCE_SLIP_RPM = 2000;

    public record Parameters(double coefficient, double stallTorqueRatio, double couplingAVRatio,
                             double fluidTorqueCapacity, double lockupTorqueCapacity) {
        public Parameters {
            if (!finiteNonnegative(coefficient) || !Double.isFinite(stallTorqueRatio) || stallTorqueRatio < 1
                    || !Double.isFinite(couplingAVRatio) || couplingAVRatio <= 0 || couplingAVRatio > 1
                    || Double.isNaN(fluidTorqueCapacity) || fluidTorqueCapacity < 0
                    || !finiteNonnegative(lockupTorqueCapacity))
                throw new IllegalArgumentException("Invalid hydraulic surrogate parameters");
        }

        /**
         * Project policy: capacity coefficient grows linearly with authored stiffness and
         * with diameter^5. A reference slip of 2000 rpm produces 250 Nm at D=.30 m and
         * stiffness=10. Neither this numerical calibration nor stiffness units are
         * asserted to be upstream semantics. Infinity means no authored fluid capacity.
         */
        public static Parameters calibrated(double diameter, double stiffness, double stallRatio,
                                            double couplingRatio, double fluidCapacity, double lockupCapacity) {
            if (!Double.isFinite(diameter) || diameter <= 0 || !finiteNonnegative(stiffness))
                throw new IllegalArgumentException("Invalid hydraulic diameter or stiffness");
            double referenceAV = REFERENCE_SLIP_RPM * Math.PI / 30;
            double coefficient = REFERENCE_TORQUE / (referenceAV * referenceAV)
                    * Math.pow(diameter / REFERENCE_DIAMETER, 5) * stiffness / REFERENCE_STIFFNESS;
            return new Parameters(coefficient, stallRatio, couplingRatio, fluidCapacity, lockupCapacity);
        }

        /** Defaults for missing authored data are explicitly Tawami policy. Lockup defaults off. */
        public static Parameters projectDefaults() {
            return calibrated(.30, 10, 1.8, .9, Double.POSITIVE_INFINITY, 0);
        }

        /** Frozen Euler/Föttinger step conductance: coefficient * (|pumpAV| + m*|turbineAV|). */
        public double conductance(double pumpAV, double turbineAV, double multiplier) {
            return coefficient * (Math.abs(pumpAV) + multiplier * Math.abs(turbineAV));
        }
    }

    public static final class Result {
        /** Positive means the pump is resisting positive weighted slip. */
        public double fluidTorque;
        /** Positive means lockup removes torque from pump and adds it to turbine. */
        public double lockupTorque;
        public double multiplier;
        public double nextPumpAV;
        public double nextTurbineAV;
        public double pumpLoadTorque;
        public double turbineDriveTorque;
        public double housingTorque;
        public double fluidDissipationPower;
        public double lockupDissipationPower;
        public void clear() {
            fluidTorque = lockupTorque = nextPumpAV = nextTurbineAV = pumpLoadTorque = turbineDriveTorque
                    = housingTorque = fluidDissipationPower = lockupDissipationPower = 0;
            multiplier = 1;
        }
    }

    private HydrodynamicCouplingSolver() { }

    /**
     * Single equivalent turbine endpoint. More downstream dynamic couplings require a
     * larger joint solve; do not serially add an LSD/central solve to these endpoint states.
     * pumpInertia includes any independently justified authored additionalEngineInertia;
     * turbineCompliance is the compiled speed response to turbine torque.
     */
    public static void solve(double dt, double pumpAV, double turbineAV, double pumpInertia,
                             double turbineCompliance, double lockupCommand, Parameters p, Result out) {
        if (!Double.isFinite(dt) || dt <= 0 || !Double.isFinite(pumpAV) || !Double.isFinite(turbineAV)
                || !Double.isFinite(pumpInertia) || pumpInertia <= 0 || !finiteNonnegative(turbineCompliance)
                || !Double.isFinite(lockupCommand) || lockupCommand < 0 || lockupCommand > 1)
            throw new IllegalArgumentException("Invalid hydraulic endpoint state");
        double inversePump = 1 / pumpInertia;
        double m = multiplier(pumpAV, turbineAV, p);
        double conductance = p.conductance(pumpAV, turbineAV, m);
        double a11 = inversePump + m * m * turbineCompliance;
        double a12 = inversePump + m * turbineCompliance;
        double a22 = inversePump + turbineCompliance;
        double weightedSlip = pumpAV - m * turbineAV;
        double lockSlip = pumpAV - turbineAV;
        double lockCapacity = p.lockupTorqueCapacity * lockupCommand;
        double initialLock = lockTorque(0, dt, lockSlip, a12, a22, lockCapacity);
        double fluidOnlySlip = weightedSlip - dt * a12 * initialLock;
        double bound = demand(fluidOnlySlip, conductance, p.fluidTorqueCapacity);
        if (!Double.isFinite(a11) || !Double.isFinite(a12) || !Double.isFinite(a22)
                || !Double.isFinite(conductance)
                || !Double.isFinite(weightedSlip) || !Double.isFinite(fluidOnlySlip) || !Double.isFinite(bound))
            throw new IllegalArgumentException("Hydraulic response overflow");
        double lower = Math.min(0, bound), upper = Math.max(0, bound);
        // Eliminating the bounded lockup gives a monotone fluid residual, including
        // sticking and either slipping face. No independent sequential endpoint update.
        for (int iteration = 0; iteration < 80 && lower < upper; iteration++) {
            double torque = lower + (upper - lower) * .5;
            if (torque == lower || torque == upper) break;
            double lock = lockTorque(torque, dt, lockSlip, a12, a22, lockCapacity);
            double postSlip = weightedSlip - dt * (a11 * torque + a12 * lock);
            double residual = torque - demand(postSlip, conductance, p.fluidTorqueCapacity);
            if (residual > 0) upper = torque;
            else lower = torque;
        }
        double fluid = lower + (upper - lower) * .5;
        double lock = lockTorque(fluid, dt, lockSlip, a12, a22, lockCapacity);
        out.fluidTorque = fluid;
        out.lockupTorque = lock;
        out.multiplier = m;
        out.pumpLoadTorque = fluid + lock;
        out.turbineDriveTorque = m * fluid + lock;
        out.housingTorque = (1 - m) * fluid;
        out.nextPumpAV = pumpAV - dt * inversePump * out.pumpLoadTorque;
        out.nextTurbineAV = turbineAV + dt * turbineCompliance * out.turbineDriveTorque;
        out.fluidDissipationPower = fluid * (out.nextPumpAV - m * out.nextTurbineAV);
        out.lockupDissipationPower = lock * (out.nextPumpAV - out.nextTurbineAV);
        if (!Double.isFinite(out.nextPumpAV) || !Double.isFinite(out.nextTurbineAV)
                || !Double.isFinite(out.fluidDissipationPower) || !Double.isFinite(out.lockupDissipationPower))
            throw new ArithmeticException("Hydraulic solution overflow");
    }

    /**
     * Original smooth stall-to-coupling interpolation, chosen on free endpoint speeds.
     * Overrun, opposite rotation and zero pump use equal-torque fluid coupling (m=1).
     * The reciprocal ceiling enforces m*s<=1 in the selected pump-driving region.
     */
    public static double multiplier(double pumpAV, double turbineAV, Parameters p) {
        if (pumpAV == 0) return 1;
        double s = turbineAV / pumpAV;
        if (!Double.isFinite(s) || s < 0 || s >= p.couplingAVRatio) return 1;
        double fraction = 1 - s / p.couplingAVRatio;
        double value = 1 + (p.stallTorqueRatio - 1) * fraction * fraction;
        return s > 0 ? Math.min(value, 1 / s) : value;
    }

    private static double lockTorque(double fluid, double dt, double slip,
                                     double a12, double a22, double capacity) {
        if (capacity == 0) return 0;
        return Math.clamp((slip / dt - a12 * fluid) / a22, -capacity, capacity);
    }

    private static double demand(double slip, double conductance, double fluidCapacity) {
        if (conductance == 0 || fluidCapacity == 0 || slip == 0) return 0;
        double magnitude = conductance * Math.abs(slip);
        return Math.copySign(Math.min(magnitude, fluidCapacity), slip);
    }

    private static boolean finiteNonnegative(double value) { return Double.isFinite(value) && value >= 0; }
}
