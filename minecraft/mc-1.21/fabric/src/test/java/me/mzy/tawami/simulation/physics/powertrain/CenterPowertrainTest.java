// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

/** Independent synthetic four-hub fixtures and constitutive/energy checks. */
class CenterPowertrainTest {
    static List<Device> devices(Map<String,Object> center, boolean mounts, double left, double right) {
        var rows = SplitPowertrainRuntimeTest.devices(Map.of(), mounts, left, right);
        var old = rows.get(4);
        rows.set(4, new Device("differential", old.name(), old.inputName(), old.inputIndex(), center));
        return rows;
    }
    static Map<String,Object> parameters(double coefficient, double capacity, double exponent, double share) {
        return Map.of("diffType","viscous","viscousCoef",coefficient,"viscousTorque",capacity,
                "viscousExponent",exponent,"diffTorqueSplit",share);
    }
    static SoftBodyVehicle rig(Map<String,Object> p, boolean mounts, double left, double right) {
        var v = SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(devices(p,mounts,left,right)); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        return v;
    }
    static double torque(SoftBodyVehicle v,int w) { return SplitPowertrainRuntimeTest.torque(v,w); }
    static void speed(SoftBodyVehicle v,int w,double value) { SplitPowertrainRuntimeTest.speed(v,w,value); }
    static double axle(SoftBodyVehicle v,int b,double ratio) {
        return ratio * (v.wheels.getAngularVelocity(b*2)+v.wheels.getAngularVelocity(b*2+1))*.5;
    }
    @Test void zeroViscosityDrivesBothAxlesWithWeightedPortShare() {
        for(double f:new double[]{.3,.5,.79}) {
            var v=rig(parameters(0,100,1,f),false,2,-1);
            v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100;
            v.powertrain.solve(.01f);
            double input=4*v.powertrain.debugClutchTorque(); assertTrue(input>0);
            assertEquals(input*f,torque(v,0),1e-4);
            assertEquals(-input*(1-f)*.5,torque(v,2),1e-4);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-3);
        }
    }
    @Test void neutralPowerLawCouplesAxleAveragesAndLeavesLeftRightDifferencesFree() {
        var v=rig(parameters(3,10000,1.8,.5),false,1,1);
        speed(v,0,12); speed(v,1,8); speed(v,2,1); speed(v,3,-1);
        v.powertrain.solve(.01f);
        double lambda=2*torque(v,2); assertTrue(lambda>0);
        assertEquals(-lambda/2,torque(v,0),1e-4);
        assertEquals(12,v.wheels.getAngularVelocity(0),"force stage must not integrate hubs");
        SplitPowertrainRuntimeTest.integrate(v);
        assertEquals(3*Math.pow(axle(v,0,1)-axle(v,1,1),1.8),lambda,1e-4);
        assertEquals(4,v.wheels.getAngularVelocity(0)-v.wheels.getAngularVelocity(1),1e-5);
        assertEquals(2,v.wheels.getAngularVelocity(2)-v.wheels.getAngularVelocity(3),1e-5);
        assertEquals(0,v.powertrain.debugClutchTorque());
    }
    @Test void jointResponseBackdrivesCrankInBothGearDirections() {
        for(boolean reverse:new boolean[]{false,true}) {
            var v=rig(parameters(15,50,1.8,.3),false,1,1);
            if(reverse) v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
            speed(v,2,20); speed(v,3,20);
            var e=v.powertrain.engineState(0); e.angularVelocity=0; e.running=false;
            v.powertrain.solve(.01f); double tau=v.powertrain.debugClutchTorque();
            double r=reverse?-4:4;
            assertTrue(r*tau<0); assertEquals(-.01f*tau,e.angularVelocity,1e-5);
            assertEquals(r*tau,torque(v,0)+torque(v,1)+torque(v,2)+torque(v,3),1e-3);
            double[] expected=new double[4];
            for(int w=0;w<4;w++) expected[w]=(w<2?0:20)+.01f*torque(v,w)/(w<2?4:8);
            SplitPowertrainRuntimeTest.integrate(v);
            for(int w=0;w<4;w++) assertEquals(expected[w],v.wheels.getAngularVelocity(w),1e-5);
            double lambda=(r*tau*.3-2*torque(v,0));
            double slip=axle(v,0,1)-axle(v,1,1);
            assertEquals(Math.copySign(Math.min(50,15*Math.pow(Math.abs(slip),1.8)),slip),lambda,1e-3);
        }
    }
    @Test void mountsRouteWeightedInputAndCouplingWithoutUnbalancedMoment() {
        var v=rig(parameters(15,50,1.8,.3),true,2,-1);
        assertEquals(3,v.powertrain.mountedReactionCount());
        v.powertrain.requestShiftUp(); speed(v,0,100); speed(v,1,100);
        v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.01f);
        double input=4*v.powertrain.debugClutchTorque();
        assertEquals(-input/2,LsdPowertrainRuntimeTest.moment(v,52,54),1e-3);
        for(int b=0;b<2;b++) {
            double branch=(torque(v,2*b)+torque(v,2*b+1))/(b==0?6:-5);
            double returned=input/2*(b==0?.3:.7);
            assertEquals(-branch+returned,LsdPowertrainRuntimeTest.moment(v,55+b*3,57+b*3),3e-3);
        }
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
    }
    @Test void accumulatedForcesAndZeroSlipHaveNoViscousMemory() {
        var v=rig(parameters(10,1000,1.8,.5),false,1,1);
        v.wheels.applyDriveTorque(0,40); v.wheels.applyDriveTorque(1,40);
        v.powertrain.solve(.01f); assertTrue(torque(v,2)>0);
        SplitPowertrainRuntimeTest.clearForces(v);
        for(int w=0;w<4;w++) speed(v,w,5);
        v.powertrain.solve(.01f);
        for(int w=0;w<4;w++) assertEquals(0,torque(v,w),1e-4);
    }
    @Test void rejectsMalformedParametersAxleCouplingsAndDuplicateEndpoints() {
        for(String field:List.of("viscousCoef","viscousTorque","viscousExponent","diffTorqueSplit")) {
            var p=new HashMap<>(parameters(10,50,1.8,.5)); p.put(field,Double.NaN);
            assertTrue(BaselinePowertrainCompiler.compile(devices(p,false,1,1),SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());
        }
        for(double f:new double[]{0,1,-.1,1.1}) {
            assertTrue(BaselinePowertrainCompiler.compile(devices(parameters(10,50,1.8,f),false,1,1),SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());
        }
        var rows=devices(parameters(10,50,1.8,.5),false,1,1);
        var axle=rows.get(5); rows.set(5,new Device(axle.type(),axle.name(),axle.inputName(),axle.inputIndex(),Map.of("diffType","lsd")));
        var nonlinearAxleCoupling=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(nonlinearAxleCoupling.drives().isEmpty());
        assertTrue(nonlinearAxleCoupling.diagnostics().toString().contains("nonlinear central viscosity with axle couplings"));
        rows=devices(parameters(10,50,1.8,.5),false,1,1);
        var endpoint=rows.getLast(); rows.set(rows.size()-1,new Device(endpoint.type(),endpoint.name(),endpoint.inputName(),endpoint.inputIndex(),Map.of("wheelName","W0")));
        assertTrue(BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());
    }
    @Test void linearCenterAdmitsASeparateActiveLockAxleCoupling() {
        var p=parameters(10,50,1,.5);
        var rows=new java.util.ArrayList<>(devices(p,false,1,1));
        rows.set(5,new Device("differential","axle0","split",1,
                Map.of("diffType","activeLock","activeLockTorque",40)));
        rows.set(8,new Device("differential","axle1","split",2,
                Map.of("diffType","activeLock","activeLockTorque",60)));
        var build=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        var drive=build.drives().getFirst();
        assertNotNull(drive.center());
        assertNull(drive.lsd(),"legacy accessor is reserved for a standalone axle coupling");
        assertEquals(List.of("axle0","axle1"),drive.axles().stream().map(a->a.device().name()).toList());
        assertEquals(2,build.diagnostics().stream().filter(d->d.contains("Tawami finite Coulomb axle lock")).count());

        var hydraulicRows=new java.util.ArrayList<>(rows);
        var clutch=hydraulicRows.get(1);
        hydraulicRows.set(1,new Device("torqueConverter",clutch.name(),clutch.inputName(),clutch.inputIndex(),Map.of()));
        var hydraulic=BaselinePowertrainCompiler.compile(hydraulicRows,SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(hydraulic.drives().isEmpty());
        assertTrue(hydraulic.diagnostics().toString().contains("multi-coupling requires an open/locked carrier or locked splitshaft"));
    }
    @Test void invalidInertiaCommitsNeitherEngineNorForces() {
        var v=rig(parameters(10,50,1.8,.5),false,1,1);
        for(int i=31;i<=34;i++) v.nodes.mass[i]=0;
        double before=v.powertrain.engineState(0).angularVelocity; v.powertrain.solve(.01f);
        assertEquals(before,v.powertrain.engineState(0).angularVelocity);
        for(float force:v.nodes.forceY) assertEquals(0,force);
    }
    @Test void realSoftBeamLoadReachesOtherAxleAndTireKeepsElasticFeedback() {
        var v=rig(parameters(100,1000,1.8,.5),false,1,1);
        var beams=v.normalBeams;
        beams.count=1; beams.node1[0]=5; beams.node2[0]=9;
        beams.restLength[0]=beams.baseRestLength[0]=1; beams.actuationRatio[0]=1;
        beams.spring[0]=1000; beams.deform[0]=beams.strength[0]=Float.MAX_VALUE;
        v.nodes.posZ[9]=.2f; v.solveInternalForces(.0005f,1);
        assertTrue(v.nodes.forceZ[9]<0);
        assertTrue(axle(v,1,1)>0,"secondary receives actual soft-beam feedback in neutral");
    }
    @Test void ownCenterReductionUsesOutputSideCouplingAndInputSideCarrier() {
        var p=new HashMap<>(parameters(0,50,1,.3)); p.put("gearRatio",-3);
        var v=rig(p,false,2,-1); v.powertrain.requestShiftUp();
        v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.01f);
        double input=-12*v.powertrain.debugClutchTorque();
        assertEquals(input*.3,torque(v,0),1e-4);
        assertEquals(-input*.7*.5,torque(v,2),1e-4);
    }
    @Test void nonlinearJointKernelSatisfiesBothConstitutiveLawsForRandomPositiveMatrices() {
        var random=new Random(6006); var out=new LsdCouplingSolver.Result();
        for(int i=0;i<2000;i++) {
            double dt=.0005+random.nextDouble()*.05, gcc=.1+random.nextDouble()*10, gdd=.1+random.nextDouble()*10;
            double gcd=(random.nextDouble()*1.8-.9)*Math.sqrt(gcc*gdd);
            double sc=random.nextDouble()*200-100, sd=random.nextDouble()*100-50;
            double k=1+random.nextDouble()*1000, damping=random.nextDouble(), cap=1+random.nextDouble()*100;
            double engagement=random.nextDouble(), old=(random.nextDouble()-.5)*.01;
            double c=1+random.nextDouble()*100, coef=1+random.nextDouble()*20, n=.5+random.nextDouble()*2;
            assertTrue(LsdCouplingSolver.solvePowerViscousInto(dt,sc,sd,gcc,gcd,gdd,k,damping,cap,engagement,old,c,coef,n,out),"sample="+i);
            double nc=sc-dt*(gcc*out.clutchTorque+gcd*out.differentialTorque);
            double nd=sd-dt*(gcd*out.clutchTorque+gdd*out.differentialTorque);
            double wanted=k*old+engagement*(k*dt+2*damping*Math.sqrt(k/gcc))*nc;
            assertEquals(Math.clamp(wanted,-cap*engagement,cap*engagement),out.clutchTorque,1e-6);
            assertEquals(Math.copySign(Math.min(c,coef*Math.pow(Math.abs(nd),n)),nd),out.differentialTorque,1e-6);
            assertTrue(out.differentialTorque*nd>=-1e-7);
        }
    }
    @Test void neutralNonlinearCouplingDissipatesHubEnergyAcrossRepeatedIntegration() {
        var v=rig(parameters(15,50,1.8,.5),false,1,1);
        for(int w=0;w<4;w++) speed(v,w,w<2?10:-5);
        double previous=Double.POSITIVE_INFINITY;
        for(int step=0;step<500;step++) {
            v.powertrain.solve(.01f); SplitPowertrainRuntimeTest.integrate(v);
            double energy=0;
            for(int w=0;w<4;w++) { double s=v.wheels.getAngularVelocity(w); energy+=.5*(w<2?4:8)*s*s; }
            assertTrue(energy<=previous+1e-5); previous=energy;
            SplitPowertrainRuntimeTest.clearForces(v);
        }
    }
    @Test void weightedOpenCenterDistributesTorqueAndSpeedByPortShare() {
        for (double f : new double[]{.25, .5, .75}) {
            var v = rig(Map.of("diffType", "open", "diffTorqueSplit", f), false, 2, -1);
            boolean weightedNotice = v.powertrain.configurationDiagnostics().stream()
                    .anyMatch(d -> d.contains("Tawami weighted open differential"));
            assertEquals(f != .5, weightedNotice);
            v.powertrain.requestShiftUp();
            v.powertrain.engineState(0).angularVelocity = 100;
            v.powertrain.solve(.01f);
            double input = 4 * v.powertrain.debugClutchTorque();
            assertTrue(input > 0);
            assertEquals(input * f, torque(v, 0), 1e-4);
            assertEquals(input * f, torque(v, 1), 1e-4);
            assertEquals(-input * (1 - f) * .5, torque(v, 2), 1e-4);
            assertEquals(-input * (1 - f) * .5, torque(v, 3), 1e-4);
            assertEquals(0, LsdPowertrainRuntimeTest.moment(v, 0, v.nodes.count - 1), 1e-3);
        }
    }
    @Test void weightedOpenCenterComposesWithLeafLsdAndStartsFromRest() {
        var rows = new java.util.ArrayList<>(devices(Map.of("diffType", "open", "diffTorqueSplit", .7), false, 1, 1));
        rows.set(5, new Device("differential", "axle0", "split", 1,
                Map.of("diffType", "lsd", "lsdPreload", 25, "lsdLockCoef", .2)));
        rows.set(8, new Device("differential", "axle1", "split", 2,
                Map.of("diffType", "lsd", "lsdPreload", 25, "lsdLockCoef", .2)));
        var build = BaselinePowertrainCompiler.compile(rows, SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertNotNull(build.drives().getFirst().branchCarrier());
        assertEquals(.7, build.drives().getFirst().branchCarrier().firstShare(), 1e-9);

        var v = SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(rows);
        v.powertrain.finalizeSetup();
        assertEquals(1, v.powertrain.driveCount(), v.powertrain.configurationDiagnostics().toString());
        v.powertrain.requestShiftUp();
        v.powertrain.engineState(0).angularVelocity = 100;
        v.powertrain.solve(.01f);
        double input = 4 * v.powertrain.debugClutchTorque();
        assertTrue(input > 0);
        assertEquals(input * .7, torque(v, 0) + torque(v, 1), 1e-3);
        assertEquals(input * .3, torque(v, 2) + torque(v, 3), 1e-3);
        assertEquals(0, LsdPowertrainRuntimeTest.moment(v, 0, v.nodes.count - 1), 1e-2);

        v.powertrain.reset();
        v.powertrain.engineState(0).angularVelocity = 0;
        v.powertrain.engineState(0).running = false;
        v.powertrain.setControls(0, 1, true);
        for (int step = 0; step < 200; step++) v.powertrain.solve(.005f);
        assertTrue(v.powertrain.engineState(0).running);
        assertTrue(v.powertrain.debugEngineRPM() > 0);
    }
    @Test void weightedOpenRejectsOutOfRangeSplitAndAsymmetricLeafAxle() {
        for (double bad : new double[]{0, 1, -.2, 1.2, Double.NaN}) {
            var rows = devices(Map.of("diffType", "open", "diffTorqueSplit", bad), false, 1, 1);
            assertTrue(BaselinePowertrainCompiler.compile(rows, SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());
        }
        var rows = new java.util.ArrayList<>(devices(Map.of("diffType", "open"), false, 1, 1));
        rows.set(5, new Device("differential", "axle0", "split", 1,
                Map.of("diffType", "open", "diffTorqueSplit", .65)));
        var rejected = BaselinePowertrainCompiler.compile(rows, SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(rejected.drives().isEmpty());
        assertTrue(rejected.diagnostics().toString().contains("axle differential supports only symmetric diffTorqueSplit=0.5"));
    }
}
