/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (c) 2026 M1AO
 * Project shaft model and event integration (research records T247/T251/T254).
 * Shared coefficients are interval midpoint selections and their ratio.
 * See docs/MODELS.md for assumptions and SOURCE_PROVENANCE.md for earlier
 * source exposure and the limits of the historical record.
 */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Project shaft used for observation by the vehicle runtime.
 * Owns one angular-velocity state (rad/s). Raw I/F/B/D units are unknown;
 * coefficients are project-wide approximations, not vehicle calibration.
 * Exposes a static curve target only, without pressure state, torque gain or engine feedback.
 * Mutable scratch/telemetry is owner-local; instances must not cross threads.
 */
public final class ProjectTurboShaftSolver {
    private static final double BETA=12.102414528942916, GAMMA=28.38325440928861;
    private static final double A=5.902026348688273, K=2.0897944225827487;
    public static final double MAX_STEP_SECONDS=.0005;
    private final double d,c,driveScale,gateStart,gateLimit,qzero,upper;
    private final double[] qRPM,qPSI,eRPM,eThird;
    private final double[] offsets=new double[4];
    private final int[] kinds=new int[4];
    private int events;
    private long rhsEvaluations;
    private double omega;

    /** Copies existing compatible inputs once; no vehicle identity or profile. */
    public ProjectTurboShaftSolver(double inertia,double friction,double backPressure,double maxExhaust,
            double gateStart,double gateLimit,double[] qRPM,double[] qPSI,
            double[] eRPM,double[] eThird,double initialOmega) {
        positive(inertia); nonnegative(friction); nonnegative(backPressure); positive(maxExhaust);
        nonnegative(gateStart); positive(gateLimit);
        if(gateLimit<=gateStart)throw new IllegalArgumentException("Invalid gate interval");
        this.qRPM=axisCopy(qRPM);this.eRPM=axisCopy(eRPM);
        this.qPSI=valueCopy(qPSI,this.qRPM.length,false);this.eThird=valueCopy(eThird,this.eRPM.length,true);
        for(int i=1;i<this.qPSI.length;i++)if(this.qPSI[i]<this.qPSI[i-1])
            throw new IllegalArgumentException("Candidate requires nondecreasing Q");
        if(this.qPSI[0]>0 || this.qPSI[this.qPSI.length-1]<=0)
            throw new IllegalArgumentException("Q must start nonpositive and reach positive pressure");
        // G(Q)=1 for Q<0, K for Q>=0. A curve starting at zero has
        // no negative branch and no interior branch event, even with a zero plateau.
        // qzero is the first nonnegative coordinate, not the first positive one.
        double crossing=0;
        if(this.qPSI[0]<0)for(int i=1;i<this.qPSI.length;i++)if(this.qPSI[i]>=0){
            crossing=this.qRPM[i-1]+(this.qRPM[i]-this.qRPM[i-1])*(-this.qPSI[i-1])/(this.qPSI[i]-this.qPSI[i-1]);break;
        }
        qzero=crossing*Math.PI/30;upper=this.qRPM[this.qRPM.length-1]*Math.PI/30;
        nonnegative(qzero);positive(upper);
        d=BETA*friction/inertia;c=GAMMA*backPressure/inertia;driveScale=maxExhaust/inertia;
        finite(d);finite(c);finite(driveScale);this.gateStart=gateStart;this.gateLimit=gateLimit;
        reset(initialOmega);
    }
    public double omega(){return omega;}
    /** Upper engine-speed coordinate of authored E, not the engine's rev limiter. */
    public double maxEngineInputRPM(){return eRPM[eRPM.length-1];}
    /** Nonnegative authored Q target (PSI), not measured/manifold/absolute pressure.
     * T252 diagnostic projection; no pressure history or engine feedback. */
    public double pressureTargetPSI(){return Math.max(0,sample(qRPM,qPSI,omega*30/Math.PI));}
    /** Raw signed Q curve sample (PSI), not measured/manifold/absolute pressure. */
    public double signedCurvePSI(){return sample(qRPM,qPSI,omega*30/Math.PI);}
    /** First nonnegative-Q coordinate; zero means the whole axis uses G=K. */
    public double qzero(){return qzero;}
    public double upperAxis(){return upper;}
    /** Cumulative work telemetry, not a physical state or model input. */
    public long rhsEvaluations(){return rhsEvaluations;}
    public void reset(double value){axis(value);omega=value;events=0;}
    public int eventCount(){return events;}
    public String eventKind(int index){eventIndex(index);return switch(kinds[index]){case 0->"down";case 1->"zero";default->"up";};}
    public double eventOffset(int index){eventIndex(index);return offsets[index];}
    private void eventIndex(int i){if(i<0||i>=events)throw new IndexOutOfBoundsException(i);}

    /** Positive base power already contains opening and combustion reduction. */
    public double supply(double rpm,double positivePower){
        nonnegative(rpm);nonnegative(positivePower);
        // Project policy: exhaust drive is zero outside the authored engineDef domain.
        if(rpm<eRPM[0] || rpm>eRPM[eRPM.length-1])return 0;
        double value=driveScale*sample(eRPM,eThird,rpm)*positivePower/100000;
        finite(value);return value;
    }
    /** Caller must pass the same dt as the live NA prepare; packet is not consumed. */
    public void stepPrepared(double dt,NaturallyAspiratedEngineSolver.PreparedStep packet){
        if(packet==null || !packet.isReady())throw new IllegalStateException("Need a live ready NA packet");
        step(dt,packet.rpmBegin(),packet.positiveCombustionPower());
    }
    /** Valid steps allocate no objects. Failure does not commit a new shaft speed. */
    public void step(double dt,double rpm,double positivePower){
        stepWithGate(dt,rpm,positivePower,gateStart,gateLimit);
    }
    /** Same equation with an owner-selected gate command, held fixed over this step.
     * Changing this command never resets or directly assigns the shaft state. */
    public void stepWithGate(double dt,double rpm,double positivePower,double start,double limit){
        positive(dt);if(dt>MAX_STEP_SECONDS)throw new IllegalArgumentException("Candidate step exceeds verified maximum");
        nonnegative(start);positive(limit);if(limit<=start)throw new IllegalArgumentException("Invalid gate interval");
        double U=supply(rpm,positivePower);events=0;
        double value=advance(omega,dt,U,omega>=qzero,0,0,start,limit);axis(value);omega=value;
    }
    private double advance(double w,double h,double U,boolean high,double offset,int depth,double start,double limit){
        if(depth>=5)throw new IllegalStateException("Unsupported event density");
        if(U==0){
            double next=passive(w,h);
            if(qzero>0 && w>qzero && next<=qzero)event(0,offset+timeTo(w,qzero));
            if(w>0 && next==0)event(1,offset+timeTo(w,0));
            return next;
        }
        if(w==0 && rhs(0,U,high,start,limit)<=0)return 0;
        double value=trial(w,h,U,high,start,limit),boundary=Double.NaN;int kind=-1;
        if(qzero>0 && high && w>=qzero && value<qzero){kind=0;boundary=qzero;}
        else if(!high && w<qzero && value>=qzero){kind=2;boundary=qzero;}
        else if(value<=0){kind=1;boundary=0;}
        if(kind<0){axis(value);return value;}
        double lo=0,hi=h;
        for(int i=0;i<40 && hi-lo>1e-11;i++){
            double mid=(lo+hi)/2,y=trial(w,mid,U,high,start,limit);
            if(kind==2?y<boundary:y>boundary)lo=mid;else hi=mid;
        }
        double hit=(lo+hi)/2;event(kind,offset+hit);
        if(kind==1)return 0;
        double remaining=h-hit;
        return remaining<=1e-14?boundary:advance(boundary,remaining,U,kind==2,offset+hit,depth+1,start,limit);
    }
    private double trial(double w,double h,double U,boolean high,double start,double limit){
        double k1=rhs(w,U,high,start,limit),k2=rhs(w+h*k1/2,U,high,start,limit);
        double k3=rhs(w+h*k2/2,U,high,start,limit),k4=rhs(w+h*k3,U,high,start,limit);
        double value=w+h*(k1+2*k2+2*k3+k4)/6;finite(value);return value;
    }
    private double rhs(double value,double U,boolean high,double start,double limit){
        rhsEvaluations++;
        finite(value);double w=Math.max(0,value);
        if(w>upper)throw new IllegalArgumentException("Authored shaft axis exit");
        double Q=Math.max(0,sample(qRPM,qPSI,w*30/Math.PI));
        double gate=Math.max(0,Math.min(1,(limit-Q)/(limit-start)));
        double f=A*U*(high?K:1)*gate-d-c*w*w;finite(f);return f;
    }
    private double passive(double w,double h){
        if(c==0)return Math.max(0,w-d*h);
        if(d==0)return w/(1+c*w*h);
        double clock=timeTo(w,0);
        return h>=clock?0:Math.sqrt(d/c)*Math.tan((clock-h)*Math.sqrt(c*d));
    }
    private double timeTo(double w,double target){
        if(d==0)return c==0||target==0?Double.POSITIVE_INFINITY:(1/target-1/w)/c;
        if(c==0)return (w-target)/d;
        return (Math.atan(w*Math.sqrt(c/d))-Math.atan(target*Math.sqrt(c/d)))/Math.sqrt(c*d);
    }
    private void event(int kind,double offset){
        if(events==offsets.length)throw new IllegalStateException("Unsupported event density");
        offsets[events]=offset;kinds[events++]=kind;
    }
    private void axis(double x){finite(x);if(x<0||x>upper)throw new IllegalArgumentException("Shaft outside authored domain");}
    private static double[] axisCopy(double[] a){
        if(a==null||a.length<2)throw new IllegalArgumentException("Missing authored axis");
        double[] b=a.clone();for(int i=0;i<b.length;i++){nonnegative(b[i]);if(i>0&&b[i]<=b[i-1])throw new IllegalArgumentException("Axis must increase");}
        if(b[0]!=0)throw new IllegalArgumentException("Candidate axis must begin at zero");return b;
    }
    private static double[] valueCopy(double[] a,int length,boolean positive){
        if(a==null||a.length!=length)throw new IllegalArgumentException("Table lengths differ");
        double[] b=a.clone();for(double v:b){finite(v);if(positive&&v<0)throw new IllegalArgumentException("Negative E factor");}return b;
    }
    private static double sample(double[] x,double[] y,double v){
        if(v<=x[0])return y[0];if(v>=x[x.length-1])return y[y.length-1];
        int lo=0,hi=x.length-1;while(hi-lo>1){int m=(lo+hi)>>>1;if(v<=x[m])hi=m;else lo=m;}
        return y[lo]+(v-x[lo])*(y[hi]-y[lo])/(x[hi]-x[lo]);
    }
    private static void finite(double x){if(!Double.isFinite(x))throw new IllegalArgumentException("Nonfinite candidate input");}
    private static void nonnegative(double x){finite(x);if(x<0)throw new IllegalArgumentException("Negative candidate input");}
    private static void positive(double x){finite(x);if(x<=0)throw new IllegalArgumentException("Nonpositive candidate input");}
}
