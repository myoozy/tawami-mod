/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Original backward-Euler joint solve for quadratic fluid, parallel dry lockup,
 * and one dry or power-law coupling, or a fluid row with up to four bounded dry rows.
 * Derivation: docs/powertrain/powertrain-mixed-passive-model.md.
 * The caller supplies A=J M^-1 J^T and free slips; no converter multiplier,
 * differential topology, capacity scheduling, or control policy is chosen here.
 */
public final class MixedPassiveCouplingSolver {
    public static final class Workspace {
        public final double[] torque = new double[JointCouplingSolver.MAX_CHANNELS];
        public final double[] nextSlip = new double[JointCouplingSolver.MAX_CHANNELS];
        public final double[] dissipationPower = new double[JointCouplingSolver.MAX_CHANNELS];
        private final JointCouplingSolver.Workspace dry = new JointCouplingSolver.Workspace();
        private final double[] dryResponse = new double[JointCouplingSolver.MAX_CHANNELS*JointCouplingSolver.MAX_CHANNELS];
        private final double[] drySlip = new double[JointCouplingSolver.MAX_CHANNELS];
        private final double[] dryStiffness = new double[JointCouplingSolver.MAX_CHANNELS];
        private final double[] dryDamping = new double[JointCouplingSolver.MAX_CHANNELS];
        private final double[] dryCapacity = new double[JointCouplingSolver.MAX_CHANNELS];
        private final double[] dryAngle = new double[JointCouplingSolver.MAX_CHANNELS];
        private final boolean[] dryFlags = new boolean[JointCouplingSolver.MAX_CHANNELS];
        private final double[] responseCheck = new double[JointCouplingSolver.MAX_CHANNELS*JointCouplingSolver.MAX_CHANNELS];
    }

    private MixedPassiveCouplingSolver() { }

    /** One quadratic fluid channel coupled implicitly to zero through four bounded dry channels. */
    public static void solveFluidWithDryChannels(double dt,int count,double[] response,double[] freeSlip,
                                                  double fluidCoefficient,double fluidCapacity,
                                                  double[] dryCapacities,Workspace w) {
        solveFluidWithDryChannels(dt,count,response,freeSlip,fluidCoefficient,fluidCapacity,false,dryCapacities,w);
    }

    /** One linear-conductance fluid channel coupled implicitly to zero through four bounded dry channels. */
    public static void solveLinearFluidWithDryChannels(double dt,int count,double[] response,double[] freeSlip,
                                                       double fluidConductance,double fluidCapacity,
                                                       double[] dryCapacities,Workspace w) {
        solveFluidWithDryChannels(dt,count,response,freeSlip,fluidConductance,fluidCapacity,true,dryCapacities,w);
    }

    private static void solveFluidWithDryChannels(double dt,int count,double[] response,double[] freeSlip,
                                                  double fluidCoefficient,double fluidCapacity,boolean linearFluid,
                                                  double[] dryCapacities,Workspace w) {
        if(count<1||count>JointCouplingSolver.MAX_CHANNELS||response.length<count*count||freeSlip.length<count
                ||dryCapacities.length<count-1||!Double.isFinite(dt)||dt<=0
                ||!nonnegative(fluidCoefficient)||Double.isNaN(fluidCapacity)||fluidCapacity<0)
            throw new IllegalArgumentException("Invalid mixed fluid/dry channel inputs");
        validatePsd(count,response,freeSlip,w);
        int dryCount=count-1;
        for(int i=0;i<dryCount;i++) {
            double capacity=dryCapacities[i];
            if(!nonnegative(capacity))throw new IllegalArgumentException("Invalid dry channel capacity");
            w.dryCapacity[i]=capacity; w.dryFlags[i]=true;
            for(int j=0;j<dryCount;j++)w.dryResponse[i*dryCount+j]=response[(i+1)*count+j+1];
        }
        double fluidSlipAtZero=solveDryAtFluidTorque(0,dt,count,response,freeSlip,w);
        double sign=Math.signum(fluidSlipAtZero);
        double magnitude=fluidCapacity==0||fluidCoefficient==0||sign==0?0:Math.abs(fluidDemand(fluidSlipAtZero,fluidCoefficient,fluidCapacity,linearFluid));
        double fluidTorque=0;
        if(magnitude>0) {
            double ceiling=Double.isFinite(fluidCapacity)?fluidCapacity:Double.MAX_VALUE;
            double scale=response[0]>0?Math.abs(fluidSlipAtZero)/(dt*response[0]):magnitude;
            double lo=0,hi=Math.min(ceiling,Math.min(scale,magnitude));
            if(!(hi>0)||!Double.isFinite(hi))hi=Math.min(ceiling,scale);
            if(!(hi>0)||!Double.isFinite(hi))hi=Math.min(ceiling,magnitude);
            if(!(hi>0)||!Double.isFinite(hi))hi=Math.min(ceiling,1);
            double residual=fluidResidual(sign*hi,sign,dt,count,response,freeSlip,fluidCoefficient,fluidCapacity,linearFluid,w);
            for(int i=0;residual<0&&hi<ceiling&&i<1074;i++) {
                lo=hi;
                hi=hi<=ceiling/2?hi*2:ceiling;
                residual=fluidResidual(sign*hi,sign,dt,count,response,freeSlip,fluidCoefficient,fluidCapacity,linearFluid,w);
            }
            if(residual<0) {
                if(!Double.isFinite(fluidCapacity))throw new ArithmeticException("Fluid torque root is unbounded");
                fluidTorque=sign*ceiling;
            }
            else fluidTorque=sign*bisectFluid(lo,hi,sign,dt,count,response,freeSlip,fluidCoefficient,fluidCapacity,linearFluid,w);
        }
        solveDryAtFluidTorque(fluidTorque,dt,count,response,freeSlip,w);
        w.torque[0]=fluidTorque;
        for(int i=1;i<count;i++)w.torque[i]=w.dry.torque[i-1];
        for(int i=0;i<count;i++) {
            double slip=freeSlip[i];
            for(int j=0;j<count;j++)slip-=dt*response[i*count+j]*w.torque[j];
            w.nextSlip[i]=slip; w.dissipationPower[i]=w.torque[i]*slip;
            if(!Double.isFinite(slip)||!Double.isFinite(w.dissipationPower[i]))throw new ArithmeticException("Mixed fluid/dry solution overflow");
        }
    }

    private static double bisectFluid(double lo,double hi,double sign,double dt,int count,double[] response,double[] freeSlip,
                                      double coefficient,double capacity,boolean linearFluid,Workspace w) {
        for(int i=0;i<96&&lo<hi;i++) {
            double mid=lo+(hi-lo)*.5;
            if(mid==lo||mid==hi)break;
            if(fluidResidual(sign*mid,sign,dt,count,response,freeSlip,coefficient,capacity,linearFluid,w)>0)hi=mid;else lo=mid;
        }
        return lo+(hi-lo)*.5;
    }
    private static double fluidResidual(double torque,double sign,double dt,int count,double[] response,double[] freeSlip,
                                        double coefficient,double capacity,boolean linearFluid,Workspace w) {
        double slip=solveDryAtFluidTorque(torque,dt,count,response,freeSlip,w);
        return Math.abs(torque)-sign*fluidDemand(slip,coefficient,capacity,linearFluid);
    }
    private static double solveDryAtFluidTorque(double fluidTorque,double dt,int count,double[] response,double[] freeSlip,Workspace w) {
        int n=count-1;
        if(n==0)return freeSlip[0]-dt*response[0]*fluidTorque;
        for(int i=0;i<n;i++)w.drySlip[i]=freeSlip[i+1]-dt*response[(i+1)*count]*fluidTorque;
        JointCouplingSolver.solve(n,dt,w.dryResponse,w.drySlip,w.dryStiffness,w.dryDamping,w.dryCapacity,w.dryFlags,w.dryAngle,w.dry);
        double slip=freeSlip[0]-dt*response[0]*fluidTorque;
        for(int i=0;i<n;i++)slip-=dt*response[i+1]*w.dry.torque[i];
        return slip;
    }
    private static double fluidDemand(double slip,double coefficient,double capacity,boolean linearFluid) {
        if(slip==0||coefficient==0||capacity==0)return 0;
        if(linearFluid)return Math.copySign(Math.min(coefficient*Math.abs(slip),capacity),slip);
        double log=Math.log(coefficient)+2*Math.log(Math.abs(slip));
        return Math.copySign(log>=Math.log(capacity)?capacity:Math.exp(log),slip);
    }
    private static void validatePsd(int n,double[] response,double[] slip,Workspace w) {
        double scale=0;
        for(int i=0;i<n;i++) {
            if(!Double.isFinite(slip[i]))throw new IllegalArgumentException("Nonfinite free slip");
            for(int j=0;j<n;j++) {
                double value=response[i*n+j];
                if(!Double.isFinite(value))throw new IllegalArgumentException("Invalid mixed response matrix");
                w.responseCheck[i*n+j]=value; scale=Math.max(scale,Math.abs(value));
            }
        }
        if(scale==0)return;
        for(int i=0;i<n;i++) {
            if(response[i*n+i]<0)throw new IllegalArgumentException("Negative mixed response diagonal");
            for(int j=0;j<n;j++)w.responseCheck[i*n+j]/=scale;
        }
        double tolerance=1e-12;
        for(int i=0;i<n;i++) {
            if(w.responseCheck[i*n+i]<-tolerance)throw new IllegalArgumentException("Indefinite mixed response");
            for(int j=i+1;j<n;j++)if(Math.abs(w.responseCheck[i*n+j]-w.responseCheck[j*n+i])>tolerance)
                throw new IllegalArgumentException("Invalid mixed response matrix");
        }
        for(int k=0;k<n;k++) {
            int pivot=k; for(int i=k+1;i<n;i++)if(w.responseCheck[i*n+i]>w.responseCheck[pivot*n+pivot])pivot=i;
            if(pivot!=k) {
                for(int j=0;j<n;j++){double t=w.responseCheck[k*n+j];w.responseCheck[k*n+j]=w.responseCheck[pivot*n+j];w.responseCheck[pivot*n+j]=t;}
                for(int i=0;i<n;i++){double t=w.responseCheck[i*n+k];w.responseCheck[i*n+k]=w.responseCheck[i*n+pivot];w.responseCheck[i*n+pivot]=t;}
            }
            double d=w.responseCheck[k*n+k];
            if(d < -tolerance)throw new IllegalArgumentException("Indefinite mixed response");
            if(d<=tolerance) {
                for(int i=k;i<n;i++)for(int j=k;j<n;j++)if(Math.abs(w.responseCheck[i*n+j])>tolerance)
                    throw new IllegalArgumentException("Singular mixed response has nonzero residual row");
                return;
            }
            for(int i=k+1;i<n;i++) {
                double factor=w.responseCheck[i*n+k]/d;
                for(int j=k+1;j<n;j++)w.responseCheck[i*n+j]-=factor*w.responseCheck[k*n+j];
            }
        }
    }

    /**
     * Row-major symmetric PSD response[9], freeSlip[3]. All capacities are finite
     * nonnegative except fluidCapacity, which may be positive infinity. Power-law
     * coefficients are Nm/(rad/s)^exponent. A zero capacity disconnects a channel.
     * extraDry selects Coulomb friction; otherwise a finite positive extraExponent
     * and nonnegative extraCoefficient specify its viscous law.
     */
    public static void solve(double dt, double[] response, double[] freeSlip,
                             double fluidCoefficient, double fluidCapacity, double lockupCapacity,
                             boolean extraDry, double extraCoefficient, double extraExponent,
                             double extraCapacity, Workspace w) {
        solveInternal(dt, response, freeSlip, fluidCoefficient, fluidCapacity, false, lockupCapacity,
                extraDry, extraCoefficient, extraExponent, extraCapacity, w);
    }

    /** Same three-channel joint solve with a linear-conductance fluid channel (T = clamp(g*s, -C, C)). */
    public static void solveLinearFluid(double dt, double[] response, double[] freeSlip,
                                        double fluidConductance, double fluidCapacity, double lockupCapacity,
                                        boolean extraDry, double extraCoefficient, double extraExponent,
                                        double extraCapacity, Workspace w) {
        solveInternal(dt, response, freeSlip, fluidConductance, fluidCapacity, true, lockupCapacity,
                extraDry, extraCoefficient, extraExponent, extraCapacity, w);
    }

    private static void solveInternal(double dt, double[] response, double[] freeSlip,
                                      double fluidCoefficient, double fluidCapacity, boolean linearFluid,
                                      double lockupCapacity, boolean extraDry, double extraCoefficient,
                                      double extraExponent, double extraCapacity, Workspace w) {
        validate(dt, response, freeSlip, fluidCoefficient, fluidCapacity, lockupCapacity,
                extraCoefficient, extraExponent, extraCapacity);
        double slipZero = eliminate(0, dt, response, freeSlip, fluidCoefficient, fluidCapacity,
                linearFluid, lockupCapacity, w);
        double bound = extraDry ? Math.copySign(extraCapacity, slipZero)
                : demand(slipZero, extraCoefficient, extraExponent, extraCapacity);
        if (slipZero == 0) bound = 0;
        // Bracket by growing from the uncoupled inertia scale instead of starting
        // at an astronomically large capacity. Cross-channel response can reduce
        // the Schur inertia, so this scale is a starting point, not an upper bound.
        if (bound != 0 && response[8] > 0) {
            double radius = Math.min(Math.abs(bound), Math.abs(slipZero)/(dt*response[8]));
            if (radius > 0 && Double.isFinite(radius)) {
                for (int i = 0; i < 1074; i++) {
                    double trial = Math.copySign(radius, bound);
                    double slip = eliminate(trial, dt, response, freeSlip, fluidCoefficient,
                            fluidCapacity, linearFluid, lockupCapacity, w);
                    double residual = extraDry ? -slip
                            : trial-demand(slip, extraCoefficient, extraExponent, extraCapacity);
                    if (Math.copySign(1, bound)*residual >= 0 || radius == Math.abs(bound)) {
                        bound = trial; break;
                    }
                    radius = Math.min(Math.abs(bound), radius <= Double.MAX_VALUE/2
                            ? radius*2 : Double.MAX_VALUE);
                }
            }
        }
        double lo = Math.min(0, bound), hi = Math.max(0, bound);
        // Fixed third-channel torque leaves a convex two-channel problem. Its
        // minimized response is monotone, including lockup face transitions.
        // Bisection never evaluates a derivative at zero for sublinear viscosity.
        for (int i = 0; i < 96 && lo < hi; i++) {
            double t = lo + (hi-lo)*.5;
            if (t == lo || t == hi) break;
            double slip = eliminate(t, dt, response, freeSlip, fluidCoefficient, fluidCapacity,
                    linearFluid, lockupCapacity, w);
            double residual = extraDry ? -slip
                    : t - demand(slip, extraCoefficient, extraExponent, extraCapacity);
            if (residual > 0) hi = t; else lo = t;
        }
        double t = lo + (hi-lo)*.5;
        eliminate(t, dt, response, freeSlip, fluidCoefficient, fluidCapacity, linearFluid, lockupCapacity, w);
        w.torque[2] = t;
        for (int i = 0; i < 3; i++) {
            w.nextSlip[i] = freeSlip[i] - dt*(response[3*i]*w.torque[0]
                    + response[3*i+1]*w.torque[1] + response[3*i+2]*t);
            w.dissipationPower[i] = w.torque[i]*w.nextSlip[i];
            if (!Double.isFinite(w.nextSlip[i]) || !Double.isFinite(w.dissipationPower[i]))
                throw new ArithmeticException("Mixed passive solution overflow");
        }
    }

    private static double eliminate(double t, double dt, double[] a, double[] v,
                                    double coefficient, double capacity, boolean linearFluid,
                                    double lockCapacity, Workspace w) {
        double x = v[0]-dt*a[2]*t, y = v[1]-dt*a[5]*t;
        double f, lock;
        if (lockCapacity == 0) {
            f = fluidScalar(x, dt*a[0], coefficient, capacity, linearFluid); lock = 0;
        } else if (a[4] == 0) {
            // A PSD zero diagonal has a zero row. Dry friction is then a bounded
            // load against a prescribed speed, including the all-zero response.
            f = fluidScalar(x, dt*a[0], coefficient, capacity, linearFluid);
            lock = y == 0 ? 0 : Math.copySign(lockCapacity, y);
        } else {
            double ratio = a[1]/a[4];
            double schur = Math.max(0, a[0]-ratio*a[3]);
            f = fluidScalar(x-ratio*y, dt*schur, coefficient, capacity, linearFluid);
            lock = (y/dt-a[3]*f)/a[4];
            if (Math.abs(lock) > lockCapacity) {
                lock = Math.copySign(lockCapacity, lock);
                f = fluidScalar(x-dt*a[1]*lock, dt*a[0], coefficient, capacity, linearFluid);
            }
        }
        w.torque[0] = f; w.torque[1] = lock;
        double slip = v[2]-dt*(a[6]*f+a[7]*lock+a[8]*t);
        if (!Double.isFinite(f) || !Double.isFinite(lock) || !Double.isFinite(slip))
            throw new ArithmeticException("Mixed passive elimination overflow");
        return slip;
    }

    private static double fluidScalar(double b, double alpha, double coefficient, double capacity, boolean linearFluid) {
        if (!linearFluid) return quadratic(b, alpha, coefficient, capacity);
        if (b == 0 || coefficient == 0 || capacity == 0) return 0;
        double denominator = 1 + alpha * coefficient;
        double magnitude = Double.isFinite(denominator) ? coefficient * Math.abs(b) / denominator : Math.abs(b) / alpha;
        return Math.copySign(Math.min(magnitude, capacity), b);
    }

    /** T=c*s*abs(s), s=b-alpha*T. The quadratic slip root uses logs to avoid
     * squaring a large free speed before implicit inertia has limited demand. */
    private static double quadratic(double b, double alpha, double coefficient, double capacity) {
        if (b == 0 || coefficient == 0 || capacity == 0) return 0;
        double magnitude = Math.abs(b);
        if (alpha == 0) return demand(b, coefficient, 2, capacity);
        double product = alpha*coefficient*magnitude;
        double slip;
        if (Double.isFinite(product) && product <= Double.MAX_VALUE/4 && magnitude <= Double.MAX_VALUE/2) {
            // Normal vehicle scales need only a square root, not logarithms in
            // every scalar iteration. The log branch handles extreme finite input.
            slip = 2*magnitude/(1+Math.sqrt(1+4*product));
        } else {
            double logProduct = Math.log(alpha)+Math.log(coefficient)+Math.log(magnitude);
            double logDenominator = logProduct > 700 ? Math.log(2)+.5*logProduct
                    : Math.log1p(Math.sqrt(1+4*Math.exp(logProduct)));
            slip = Math.exp(Math.log(2)+Math.log(magnitude)-logDenominator);
        }
        return Math.copySign(Math.min(demand(slip, coefficient, 2, capacity), magnitude/alpha), b);
    }

    private static double demand(double slip, double coefficient, double exponent, double capacity) {
        if (slip == 0 || coefficient == 0 || capacity == 0) return 0;
        if (exponent == 2) {
            double magnitude = coefficient*Math.abs(slip)*Math.abs(slip);
            if (Double.isFinite(magnitude)) return Math.copySign(Math.min(magnitude, capacity), slip);
        }
        double log = Math.log(coefficient)+exponent*Math.log(Math.abs(slip));
        return Math.copySign(log >= Math.log(capacity) ? capacity : Math.exp(log), slip);
    }

    private static void validate(double dt, double[] a, double[] v, double coefficient,
                                 double capacity, double lock, double extraCoefficient,
                                 double exponent, double extraCapacity) {
        if (!Double.isFinite(dt) || dt <= 0 || a.length < 9 || v.length < 3
                || !nonnegative(coefficient) || Double.isNaN(capacity) || capacity < 0
                || !nonnegative(lock) || !nonnegative(extraCoefficient)
                || !Double.isFinite(exponent) || exponent <= 0 || !nonnegative(extraCapacity))
            throw new IllegalArgumentException("Invalid mixed passive inputs");
        double scale = 0;
        for (int i = 0; i < 9; i++) {
            if (!Double.isFinite(a[i])) throw new IllegalArgumentException("Nonfinite response");
            scale = Math.max(scale, Math.abs(a[i]));
        }
        for (int i = 0; i < 3; i++) {
            if (!Double.isFinite(v[i]) || a[4*i] < 0)
                throw new IllegalArgumentException("Invalid slip or response diagonal");
            for (int j = i+1; j < 3; j++) {
                if (Math.abs(a[3*i+j]-a[3*j+i]) > 1e-12*scale)
                    throw new IllegalArgumentException("Asymmetric response");
                if (scale > 0 && (a[4*i]/scale)*(a[4*j]/scale)
                        -(a[3*i+j]/scale)*(a[3*j+i]/scale) < -1e-12)
                    throw new IllegalArgumentException("Indefinite response");
            }
        }
        if (scale > 0) {
            double x=a[0]/scale,y=a[4]/scale,z=a[8]/scale,p=a[1]/scale,q=a[2]/scale,r=a[5]/scale;
            if (x*y*z+2*p*q*r-x*r*r-y*q*q-z*p*p < -1e-12)
                throw new IllegalArgumentException("Indefinite response");
        }
    }

    private static boolean nonnegative(double v) { return Double.isFinite(v) && v >= 0; }
}
