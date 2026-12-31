// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** Synchronous physics-owner coordinator for the project turbo and combustion gain.
 * One NA prepare/advance per owner step; shaft subdivisions reuse its beginning values.
 * One shaft state plus one project output-history proxy (not physical MAP).
 * Status, counters and event buffers are work telemetry.
 * The caller must serialize access with its existing NA owner; no packet is retained. */
public final class ProjectTurboPreparedDriver {
    /** Production REQUEST supply and isolated MECHANICAL reference; neither certifies exhaust energy. */
    public enum SupplyMode {
        MECHANICAL, REQUEST
    }
    public static final double MAX_AXIS_STEP_SECONDS=.00025;
    public static final double MAX_OWNER_STEP_SECONDS=(double)(float).0005;
    private static final String RPM_COAST_DIAGNOSTIC="Engine RPM outside E domain: coasting";
    private final NaturallyAspiratedEngineSolver.State engine;
    private final NaturallyAspiratedEngineSolver.Parameters parameters;
    private final ProjectTurboInputMapper.ScheduledInputs inputs;
    private final ProjectTurboGearIndex gearIndex;
    private final ProjectTurboShaftSolver shaft;
    private final double[] offsets=new double[12];
    private final String[] kinds=new String[12];
    private boolean active=true,released;
    private String diagnostic="";
    private int events,lastSubsteps,lastWorkSubsteps;
    private double lastOwnerDt,lastAxisDt,lastRpm,lastPower,lastStart,lastLimit;
    private SupplyMode lastSupplyMode=SupplyMode.MECHANICAL;
    private double lastCombustionGain=1;
    private double pressurePSI;
    private long preparedSteps,advancedSteps,axisStepCalls;

    public ProjectTurboPreparedDriver(NaturallyAspiratedEngineSolver.State engine,
            NaturallyAspiratedEngineSolver.Parameters parameters,
            ProjectTurboInputMapper.ScheduledInputs inputs,ManualGearboxSolver gearbox,double initialOmega) {
        if(engine==null||parameters==null||inputs==null)throw new IllegalArgumentException("Need admitted inputs and existing NA owner");
        this.engine=engine;this.parameters=parameters;this.inputs=inputs;
        gearIndex=new ProjectTurboGearIndex(gearbox);shaft=inputs.newSolver(initialOmega);
    }
    public void step(double ownerDt,double throttle,boolean starter,double loadTorque,double torqueFactor,
                     int authoredGearIndex,boolean externalDualClutchControl) {
        step(ownerDt,throttle,starter,loadTorque,torqueFactor,authoredGearIndex,externalDualClutchControl,parameters.limiterMode());
    }
    public void step(double ownerDt,double throttle,boolean starter,double loadTorque,double torqueFactor,
                     int authoredGearIndex,boolean externalDualClutchControl,NaturallyAspiratedEngineSolver.LimiterMode mode) {
        step(ownerDt,throttle,starter,loadTorque,torqueFactor,authoredGearIndex,externalDualClutchControl,mode,SupplyMode.MECHANICAL);
    }
    public void step(double ownerDt,double throttle,boolean starter,double loadTorque,double torqueFactor,
                     int authoredGearIndex,boolean externalDualClutchControl,NaturallyAspiratedEngineSolver.LimiterMode mode,
                     SupplyMode supplyMode) {
        step(ownerDt,throttle,starter,loadTorque,torqueFactor,authoredGearIndex,externalDualClutchControl,mode,supplyMode,false);
    }
    /** Explicit optional project torque coupling; existing overloads remain observation only. */
    public void step(double ownerDt,double throttle,boolean starter,double loadTorque,double torqueFactor,
                     int authoredGearIndex,boolean externalDualClutchControl,NaturallyAspiratedEngineSolver.LimiterMode mode,
                     SupplyMode supplyMode,boolean torqueGainEnabled) {
        if(released)throw new IllegalStateException("Driver released");
        if(supplyMode==null)throw new IllegalArgumentException("Need a supply mode");
        if(!Double.isFinite(ownerDt)||ownerDt<=0)throw new IllegalArgumentException("Owner dt must be finite and positive");
        var packet=NaturallyAspiratedEngineSolver.prepare(engine,parameters,ownerDt,throttle,starter,loadTorque,torqueFactor,mode);
        preparedSteps++;
        lastSupplyMode=supplyMode;
        double before=shaft.omega(),pressureBefore=pressurePSI,pressureNext=pressurePSI;int pendingEvents=0,pendingSubsteps=0;
        double gain=1;
        lastCombustionGain=1;
        events=lastSubsteps=lastWorkSubsteps=0;lastAxisDt=0;lastOwnerDt=ownerDt;lastRpm=lastPower=lastStart=lastLimit=0;
        if(active) {
            try {
                if(ownerDt>MAX_OWNER_STEP_SECONDS)throw new IllegalArgumentException("Owner dt exceeds admitted companion duration");
                int logical=gearIndex.logicalGear(authoredGearIndex,externalDualClutchControl);
                if(torqueGainEnabled) {
                    gain=ProjectTurboTorqueGain.fromSignedCurvePSI(pressureBefore);
                    if(!Double.isFinite(packet.baseCombustionTorque()*gain))throw new IllegalArgumentException("Scaled combustion torque overflow");
                }
                lastRpm=packet.rpmBegin();
                double lookupRpm=Math.abs(lastRpm);
                if(!Double.isFinite(lookupRpm))throw new IllegalArgumentException("Nonfinite engine RPM");
                boolean outside=lookupRpm>shaft.maxEngineInputRPM();
                diagnostic=outside?RPM_COAST_DIAGNOSTIC:"";
                // A finite transient excursion has no admitted E mapping. Use only
                // existing zero-supply losses; do not extrapolate or freeze the shaft.
                // Coordinate0 is valid and contributes no drive when power is zero.
                if(outside){lastPower=0;lookupRpm=0;}
                else lastPower=supplyMode==SupplyMode.REQUEST?packet.positiveRequestedCombustionPower():packet.positiveCombustionPower();
                // Pressure follows controller demand; idle rescue still powers the engine/shaft.
                double pressureDemand=Math.max(0,Math.min(1,throttle));
                pressureNext=ProjectTurboPressureOutput.advance(pressureBefore,shaft.signedCurvePSI(),pressureDemand,
                        packet.runningForStep()&&packet.rpmBegin()>0,inputs.base().pressureRiseRatePSI(),ownerDt);
                lastStart=inputs.gates().startForGear(logical);lastLimit=inputs.gates().limitForGear(logical);
                int count=(int)Math.ceil(ownerDt/MAX_AXIS_STEP_SECONDS);
                if(count<1||count>3)throw new IllegalArgumentException("Companion subdivision budget exceeded");
                double elapsed=0,regular=ownerDt/count;
                for(int i=0;i<count;i++) {
                    double h=i==count-1?ownerDt-elapsed:regular;
                    if(h<=0||h>MAX_AXIS_STEP_SECONDS)throw new IllegalArgumentException("Invalid companion subdivision");
                    axisStepCalls++;
                    // Lookup uses engine speed magnitude; retain signed telemetry and the
                    // chosen power (zero during reverse rotation). No reverse pumping
                    // or combustion energy is inferred by this input-boundary convention.
                    shaft.stepWithGate(h,lookupRpm,lastPower,lastStart,lastLimit);
                    lastWorkSubsteps++;
                    for(int j=0;j<shaft.eventCount();j++) {
                        if(pendingEvents==offsets.length)throw new IllegalStateException("Companion event buffer exceeded");
                        offsets[pendingEvents]=elapsed+shaft.eventOffset(j);kinds[pendingEvents++]=shaft.eventKind(j);
                    }
                    elapsed+=h;
                }
                pendingSubsteps=count;
            } catch(IllegalArgumentException|IllegalStateException failure) {
                shaft.reset(before);pressureNext=pressureBefore;pendingEvents=pendingSubsteps=0;gain=1;disable(failure.getMessage());
            }
        }
        try {
            NaturallyAspiratedEngineSolver.advanceWithCombustionGain(packet,gain);advancedSteps++;
            pressurePSI=pressureNext;
            lastCombustionGain=gain;
        } catch(RuntimeException failure) {
            shaft.reset(before);pressurePSI=pressureBefore;disable("NA advance failed: "+failure.getMessage());throw failure;
        }
        events=pendingEvents;lastSubsteps=pendingSubsteps;
        if(pendingSubsteps>0)lastAxisDt=ownerDt;
    }
    private void disable(String reason) { active=false;diagnostic=reason; }
    /** Combined owner reset. Invalid shaft reset is rejected before changing the NA owner. */
    public void reset(double initialOmega) {
        if(released)throw new IllegalStateException("Driver released");
        shaft.reset(initialOmega);NaturallyAspiratedEngineSolver.reset(engine,parameters);
        pressurePSI=0;
        active=true;diagnostic="";events=lastSubsteps=lastWorkSubsteps=0;lastOwnerDt=lastAxisDt=lastRpm=lastPower=lastStart=lastLimit=0;
        lastSupplyMode=SupplyMode.MECHANICAL;
        lastCombustionGain=1;
    }
    /** Retires this coordinator; existing NA owner data is left for its caller's release. */
    public void clear() { released=true;active=false;diagnostic="released";events=lastSubsteps=lastWorkSubsteps=0;lastAxisDt=0;lastCombustionGain=1; }
    public double lastCombustionGain(){return lastCombustionGain;}
    public boolean active(){return active;}
    public String diagnostic(){return diagnostic;}
    public double omega(){return shaft.omega();}
    /** Nonnegative target PSI, or 0 when inactive/released (check active()). */
    public double pressureTargetPSI(){return active?shaft.pressureTargetPSI():0;}
    /** Committed project output proxy, or 0 when inactive/released (check active()). Near-closed demand vents; native partial-opening transients remain unvalidated. */
    public double pressurePSI(){return active?pressurePSI:0;}
    /** Raw signed Q curve sample, or 0 when inactive/released (check active()). */
    public double signedCurvePSI(){return active?shaft.signedCurvePSI():0;}
    public double upperAxis(){return shaft.upperAxis();}
    public int eventCount(){return events;}
    public String eventKind(int i){eventIndex(i);return kinds[i];}
    public double eventOffset(int i){eventIndex(i);return offsets[i];}
    private void eventIndex(int i){if(i<0||i>=events)throw new IndexOutOfBoundsException(i);}
    public int lastSubsteps(){return lastSubsteps;}
    public int lastWorkSubsteps(){return lastWorkSubsteps;}
    public double lastOwnerDt(){return lastOwnerDt;}
    public double lastAxisDt(){return lastAxisDt;}
    public double lastRpm(){return lastRpm;}
    public double lastPower(){return lastPower;}
    public SupplyMode lastSupplyMode(){return lastSupplyMode;}
    public double lastGateStart(){return lastStart;}
    public double lastGateLimit(){return lastLimit;}
    public long preparedSteps(){return preparedSteps;}
    public long advancedSteps(){return advancedSteps;}
    public long axisStepCalls(){return axisStepCalls;}
    public long rhsEvaluations(){return shaft.rhsEvaluations();}
}
