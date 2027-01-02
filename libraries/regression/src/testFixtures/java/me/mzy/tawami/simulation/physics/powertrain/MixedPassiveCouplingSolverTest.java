/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.Arrays;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

class MixedPassiveCouplingSolverTest {
    @Test void disabledExtraMatchesExistingConverterIncludingStickingAndSlippingLockup() {
        var random = new Random(194582);
        var w = new MixedPassiveCouplingSolver.Workspace();
        var old = new HydrodynamicCouplingSolver.Result();
        for (int i=0; i<1000; i++) {
            double pump=random.nextDouble()*600-300, turbine=random.nextDouble()*600-300;
            double inertia=.1+random.nextDouble(), compliance=random.nextDouble()*3;
            double dt=.0005+random.nextDouble()*.1;
            var p = new HydrodynamicCouplingSolver.Parameters(.005, 2, .9,
                    i%2==0 ? Double.POSITIVE_INFINITY : 500, random.nextDouble()*1000);
            double m=HydrodynamicCouplingSolver.multiplier(pump,turbine,p), ip=1/inertia;
            double[] a={ip+m*m*compliance,ip+m*compliance,0,
                    ip+m*compliance,ip+compliance,0,0,0,0};
            MixedPassiveCouplingSolver.solveLinearFluid(dt,a,new double[]{pump-m*turbine,pump-turbine,0},
                    p.conductance(pump,turbine,m),p.fluidTorqueCapacity(),p.lockupTorqueCapacity(),false,0,1,0,w);
            HydrodynamicCouplingSolver.solve(dt,pump,turbine,inertia,compliance,1,p,old);
            assertEquals(old.fluidTorque,w.torque[0],1e-7);
            assertEquals(old.lockupTorque,w.torque[1],1e-7);
        }
    }

    @Test void randomJointConstitutiveLawsAndBackwardEulerEnergyIdentity() {
        var random=new Random(822031);
        var w=new MixedPassiveCouplingSolver.Workspace();
        for(int sample=0; sample<2500; sample++) {
            // Real generalized velocities make energy checks independent of solver formulas.
            double[][] j=new double[3][3];
            for(int i=0;i<3;i++) for(int k=0;k<3;k++) j[i][k]=random.nextDouble()*2-1;
            if(sample%5==0) for(int k=0;k<3;k++) j[1][k]=j[0][k]; // singular PSD
            double[] omega={random.nextDouble()*200-100,random.nextDouble()*200-100,random.nextDouble()*200-100};
            double[] a=new double[9],v=new double[3];
            for(int i=0;i<3;i++) for(int k=0;k<3;k++) {
                v[i]+=j[i][k]*omega[k];
                for(int l=0;l<3;l++) a[3*i+l]+=j[i][k]*j[l][k];
            }
            double dt=.0005+random.nextDouble()*.1, c=.01+random.nextDouble(),
                    fc=random.nextDouble()*400, lc=random.nextDouble()*300, ec=random.nextDouble()*300;
            double vc=.01+random.nextDouble()*2, exponent=.15+random.nextDouble()*3;
            boolean dry=sample%2==0;
            MixedPassiveCouplingSolver.solve(dt,a,v,c,fc,lc,dry,vc,exponent,ec,w);
            assertLaw(w,0,false,c,2,fc);
            assertLaw(w,1,true,0,1,lc);
            assertLaw(w,2,dry,vc,exponent,ec);
            double before=0,after=0,numerical=0;
            for(int k=0;k<3;k++) {
                double change=0;
                for(int i=0;i<3;i++) change-=dt*j[i][k]*w.torque[i];
                before+=.5*omega[k]*omega[k];
                after+=.5*(omega[k]+change)*(omega[k]+change);
                numerical+=.5*change*change;
            }
            double physical=dt*(w.dissipationPower[0]+w.dissipationPower[1]+w.dissipationPower[2]);
            assertEquals(before-after,physical+numerical,2e-8);
            assertTrue(after<=before+1e-8);
        }
    }

    private static void assertLaw(MixedPassiveCouplingSolver.Workspace w,int i,boolean dry,
                                  double coefficient,double exponent,double cap) {
        double t=w.torque[i],s=w.nextSlip[i];
        assertTrue(Math.abs(t)<=cap+1e-7);
        assertTrue(t*s>=-1e-7,"Non-passive channel "+i+": "+t+", "+s);
        if(dry) {
            if(Math.abs(t)<cap-1e-6) assertEquals(0,s,1e-7);
        } else {
            double expected=Math.copySign(Math.min(cap,coefficient*Math.pow(Math.abs(s),exponent)),s);
            assertEquals(expected,t,2e-6);
        }
    }

    @Test void zeroResponseAndDisconnectedChannelsRemainWellDefined() {
        var w=new MixedPassiveCouplingSolver.Workspace();
        MixedPassiveCouplingSolver.solve(.01,new double[9],new double[]{2,-3,4},
                2,100,7,true,0,1,9,w);
        assertArrayEquals(new double[]{8,-7,9},Arrays.copyOf(w.torque,3),1e-12);
        MixedPassiveCouplingSolver.solve(.01,new double[9],new double[3],
                2,100,7,true,0,1,9,w);
        assertArrayEquals(new double[3],Arrays.copyOf(w.torque,3),0);
        MixedPassiveCouplingSolver.solve(.01,new double[]{1,0,0,0,1,0,0,0,1},new double[]{2,-3,4},
                2,0,0,false,10,.5,0,w);
        assertArrayEquals(new double[3],Arrays.copyOf(w.torque,3),0);
    }

    @Test void enormousCapacityAndDemandAreLimitedByInertiaBeforeScalarRootSearch() {
        var w=new MixedPassiveCouplingSolver.Workspace();
        MixedPassiveCouplingSolver.solve(.1,new double[]{2,1,0,1,2,0,0,0,3},new double[]{10,20,30},
                1e200,Double.POSITIVE_INFINITY,100,false,1e200,2,1e250,w);
        assertEquals(100,w.torque[2],1e-10);
        assertEquals(0,w.nextSlip[2],1e-10);
        assertTrue(Double.isFinite(w.torque[0]));
    }

    @Test void nearlyDependentRowsAcrossInertiaScalesStayPassiveAndFinite() {
        var w=new MixedPassiveCouplingSolver.Workspace();
        for(int scaleExponent=-8;scaleExponent<=8;scaleExponent++) {
            double scale=Math.pow(10,scaleExponent);
            // Rows [1,0,0], [1,epsilon,0], [1,0,epsilon] share a dominant
            // rotor. Free slips are generated from the same velocities.
            for(double epsilon : new double[]{0,1e-8,1e-5,.001}) {
                double[] a={scale,scale,scale,scale,scale*(1+epsilon*epsilon),scale,
                        scale,scale,scale*(1+epsilon*epsilon)};
                double[] v={100,100-30*epsilon,100+20*epsilon};
                MixedPassiveCouplingSolver.solve(.0005,a,v,.03,500,300,true,0,1,400,w);
                for(int i=0;i<3;i++) {
                    assertTrue(Double.isFinite(w.torque[i]));
                    assertTrue(Double.isFinite(w.nextSlip[i]));
                    assertTrue(w.dissipationPower[i]>=-1e-5);
                }
                assertLaw(w,0,false,.03,2,500);
                assertLaw(w,1,true,0,1,300);
                assertLaw(w,2,true,0,1,400);
            }
        }
    }

    @Test void invalidMatricesAndConstitutiveParametersFailExplicitly() {
        var w=new MixedPassiveCouplingSolver.Workspace();
        assertThrows(IllegalArgumentException.class,()-> MixedPassiveCouplingSolver.solve(.1,
                new double[]{1,2,0,2,1,0,0,0,1},new double[3],1,100,10,false,1,1,10,w));
        assertThrows(IllegalArgumentException.class,()-> MixedPassiveCouplingSolver.solve(.1,
                new double[9],new double[3],1,100,10,false,1,0,10,w));
    }
}
