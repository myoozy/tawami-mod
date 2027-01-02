// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** SC04 pressure and SC05 project torque companion, admitted by SC06 at setup.
 * One existing engine owner plus one pressure history, no independent rotor.
 * Raw crank-loss units remain unknown: the peak-normalized damping is explicitly
 * a project assumption. See docs/powertrain/supercharger-torque.md. */
public final class ProjectSuperchargerPreparedDriver {
    public static final double MAX_STEP_SECONDS = (double)(float).0005;
    private static final double PSI_RATIO = 6894.757293168 / 101325;
    private static final double AIR_ADIABATIC_EXPONENT = 1.4;

    /** Typed roots/always-engaged inputs, not a selected-JBeam admission mapper. */
    public static final class Inputs {
        private final double ratio, pressurePerK, rate, rawLoss;
        private final Double authoredMaxRPM;
        private final double[] opening, factor;

        public Inputs(double ratio, double pressurePerK, double rate, Double authoredMaxRPM,
                      double rawLoss, double[] openingPercent, double[] boostFactor) {
            positive(ratio); positive(pressurePerK); positive(rate); nonnegative(rawLoss);
            if (authoredMaxRPM != null) positive(authoredMaxRPM);
            if (openingPercent == null || boostFactor == null || openingPercent.length < 2
                    || openingPercent.length != boostFactor.length) throw new IllegalArgumentException("Need controller curve");
            this.opening = openingPercent.clone(); this.factor = boostFactor.clone();
            for (int i=0;i<opening.length;i++) {
                finite(opening[i]); finite(factor[i]);
                if (factor[i]<0 || factor[i]>1 || (i>0 && opening[i]<=opening[i-1]))
                    throw new IllegalArgumentException("Invalid controller curve");
            }
            if (opening[0]>0 || opening[opening.length-1]<100) throw new IllegalArgumentException("Controller must cover 0..100");
            this.ratio=ratio; this.pressurePerK=pressurePerK; this.rate=rate;
            this.authoredMaxRPM=authoredMaxRPM; this.rawLoss=rawLoss;
        }
        private double controller(double percent) {
            int i=1;
            while (i<opening.length-1 && percent>opening[i]) i++;
            return factor[i-1]+(factor[i]-factor[i-1])*(percent-opening[i-1])/(opening[i]-opening[i-1]);
        }
    }

    private final NaturallyAspiratedEngineSolver.State engine;
    private final NaturallyAspiratedEngineSolver.Parameters loaded;
    private final Inputs inputs;
    private final double referenceRPM, damping, pressureEndpointRPM;
    private double pressure, lastGain=1, lastDragTorque;
    private boolean released;
    private long steps;
    private String diagnostic="";

    public ProjectSuperchargerPreparedDriver(NaturallyAspiratedEngineSolver.State engine,
            NaturallyAspiratedEngineSolver.Parameters base, Inputs inputs) {
        if (engine==null || base==null || inputs==null) throw new IllegalArgumentException("Need NA owner and typed inputs");
        this.engine=engine; this.inputs=inputs;
        double maximum=base.maxRPM()*inputs.ratio;
        positive(maximum);
        referenceRPM=inputs.authoredMaxRPM!=null?inputs.authoredMaxRPM:.85*maximum;
        positive(referenceRPM);
        double supported=inputs.authoredMaxRPM!=null?Math.min(maximum,referenceRPM):maximum;
        if (.35*Math.pow(supported/referenceRPM,2)>1) throw new IllegalArgumentException("Negative pressure efficiency in domain");
        double endpoint=inputs.authoredMaxRPM==null?base.maxRPM():Math.min(base.maxRPM(),referenceRPM/inputs.ratio);
        // Keep division/multiplication roundoff inside the strict reference domain.
        if(inputs.authoredMaxRPM!=null && endpoint*inputs.ratio>referenceRPM)endpoint=Math.nextDown(endpoint);
        pressureEndpointRPM=endpoint;
        damping=inputs.rawLoss*base.peakTorque()*30/(Math.PI*1000);
        nonnegative(damping);
        // Setup-only copy: idle rescue and all shaft-loss paths see the same burden.
        loaded=new NaturallyAspiratedEngineSolver.Parameters(base.inertia(),base.idleRPM(),base.maxRPM(),
                base.friction(),base.dynamicFriction()+damping,base.starterTorque(),base.starterMaxRPM(),
                base.crankingRPM(),base.copyRpmCurve(),base.copyTorqueCurve(),base.limiterMode());
    }

    public static double combustionGain(double pressurePSI) {
        nonnegative(pressurePSI);
        double gain=Math.pow(1+pressurePSI*PSI_RATIO,1/AIR_ADIABATIC_EXPONENT); finite(gain); return gain;
    }

    /** SC04 target; callers must distinguish unsupported speed from valid zero. */
    public double targetPressurePSI(double rpm, double actualOpening) {
        finite(rpm); finite(actualOpening); rpm=Math.max(0,rpm);
        if (outside(rpm)) throw new IllegalArgumentException("Outside pressure speed domain");
        double u=Math.max(0,Math.min(1,actualOpening));
        double nsc=rpm*inputs.ratio, x=nsc/referenceRPM;
        double result=inputs.pressurePerK*nsc/1000*inputs.controller(100*u)*Math.min(1,20*u)*(1-.35*x*x);
        nonnegative(result); return result;
    }

    private boolean outside(double rpm) {
        return rpm<0 || rpm>loaded.maxRPM() || (inputs.authoredMaxRPM!=null && rpm*inputs.ratio>referenceRPM);
    }

    public void step(double dt, double throttle, boolean starter, double loadTorque, double torqueFactor) {
        step(dt,throttle,starter,loadTorque,torqueFactor,loaded.limiterMode());
    }

    public void step(double dt, double throttle, boolean starter, double loadTorque, double torqueFactor,
                     NaturallyAspiratedEngineSolver.LimiterMode mode) {
        if (released) throw new IllegalStateException("Supercharger driver released");
        positive(dt);
        if (dt>MAX_STEP_SECONDS) throw new IllegalArgumentException("Owner step too long");
        double oldOmega=engine.angularVelocity, oldCombustion=engine.combustionTorque;
        double oldOpening=engine.actualThrottle, oldCut=engine.limiterCutFraction;
        boolean oldRunning=engine.running, oldLimiter=engine.limiterActive;
        try {
            var packet=NaturallyAspiratedEngineSolver.prepare(engine,loaded,dt,throttle,starter,loadTorque,torqueFactor,mode);
            double rpm=packet.rpmBegin();
            boolean reverse=rpm<0;
            // A pressure interpolation endpoint is not a mechanical disengagement
            // or damage threshold. Keep the curve bounded when the actual crank
            // crosses it (including ordinary limiter overshoot/roundoff).
            double pressureRPM=Math.max(0,Math.min(rpm,pressureEndpointRPM));
            double gain=reverse?1:combustionGain(pressure);
            finite(packet.baseCombustionTorque()*gain);
            double target=reverse || !packet.runningForStep()?0:targetPressurePSI(pressureRPM,packet.actualThrottle());
            double next=pressure+Math.max(-inputs.rate*dt,Math.min(inputs.rate*dt,target-pressure));
            nonnegative(next);
            NaturallyAspiratedEngineSolver.advanceWithCombustionGain(packet,gain);
            double drag=damping*engine.angularVelocity; finite(drag);
            // All validation precedes pressure commit; telemetry adds no history.
            pressure=next; lastGain=gain; lastDragTorque=drag; steps++;
            diagnostic=reverse?"Reverse rotation: venting with unit gain":rpm>pressureEndpointRPM?"Pressure curve endpoint held (forward speed)":"";
        } catch (RuntimeException failure) {
            engine.angularVelocity=oldOmega; engine.combustionTorque=oldCombustion;
            engine.actualThrottle=oldOpening; engine.limiterCutFraction=oldCut;
            engine.running=oldRunning; engine.limiterActive=oldLimiter;
            throw failure;
        }
    }

    public void reset() {
        if (released) throw new IllegalStateException("Supercharger driver released");
        NaturallyAspiratedEngineSolver.reset(engine,loaded);
        pressure=lastDragTorque=0; lastGain=1; steps=0; diagnostic="";
    }
    public void clear() { released=true; }
    public double pressurePSI() { return pressure; }
    public double lastCombustionGain() { return lastGain; }
    /** Signed opposing viscous moment at the end speed; never subtract it again. */
    public double lastDriveTorque() { return lastDragTorque; }
    public double driveDamping() { return damping; }
    /** Conservative all-opening SC04 target bound, including a possible interior maximum. */
    public double maximumPressurePSI() {
        double max=loaded.maxRPM()*inputs.ratio;
        if(inputs.authoredMaxRPM!=null)max=Math.min(max,referenceRPM);
        double n=Math.min(max,referenceRPM/Math.sqrt(3*.35)),x=n/referenceRPM;
        double bound=inputs.pressurePerK*n/1000*(1-.35*x*x);
        nonnegative(bound); return bound;
    }
    public double maximumCombustionGain() { return combustionGain(maximumPressurePSI()); }
    public long advancedSteps() { return steps; }
    public String diagnostic() { return diagnostic; }
    private static void finite(double x) { if (!Double.isFinite(x)) throw new IllegalArgumentException("Nonfinite SC input/result"); }
    private static void positive(double x) { finite(x); if (x<=0) throw new IllegalArgumentException("Positive SC value required"); }
    private static void nonnegative(double x) { finite(x); if (x<0) throw new IllegalArgumentException("Nonnegative SC value required"); }
}
