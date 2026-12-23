// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Drive;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.LsdLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.WheelLink;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Axle power-law viscosity reuses the shared nonlinear joint map and output transpose. */
class AxleViscousPowertrainTest {
    private static final double DT=.01;

    private static Map<String,Object> viscous(double coefficient,double capacity,double exponent) {
        return Map.of("diffType","viscous","viscousCoef",coefficient,"viscousTorque",capacity,"viscousExponent",exponent);
    }

    static SoftBodyVehicle rig(double coefficient,double capacity,double exponent,double leftRatio,double rightRatio,
                                       boolean mounts,String gearbox) {
        var v=LsdPowertrainRuntimeTest.rig("viscous",viscous(coefficient,capacity,exponent),leftRatio,rightRatio,mounts);
        var rows=new ArrayList<>(v.powertrain.inputDevices());
        v.powertrain.clear();
        if("sequentialGearbox".equals(gearbox)) {
            for(int i=0;i<rows.size();i++) if("manualGearbox".equals(rows.get(i).type())) {
                Device d=rows.get(i); rows.set(i,new Device("sequentialGearbox",d.name(),d.inputName(),d.inputIndex(),d.parameters()));
            }
        } else if("dctGearbox".equals(gearbox)) {
            rows.removeIf(d->"frictionClutch".equals(d.type()));
            for(int i=0;i<rows.size();i++) if("manualGearbox".equals(rows.get(i).type()))
                rows.set(i,new Device("dctGearbox",rows.get(i).name(),"engine",1,
                        Map.of("gearRatios",List.of(-2,0,1,2),"clutchTorque",200,
                                "clutchStiffness",10000,"clutchDampingRatio",1)));
        }
        v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        return v;
    }

    private static Drive drive(SoftBodyVehicle v) {
        var build=BaselinePowertrainCompiler.compile(v.powertrain.inputDevices(),v.wheels);
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        return build.drives().getFirst();
    }

    private static void speeds(SoftBodyVehicle v,double left,double right) {
        LsdPowertrainRuntimeTest.speed(v,0,left); LsdPowertrainRuntimeTest.speed(v,1,right);
    }
    private static double energy(SoftBodyVehicle v) {
        double result=.5*Math.pow(v.powertrain.engineState(0).angularVelocity,2);
        for(int i=0;i<2;i++) result+=.5*v.wheels.getDriveRotationalInertia(i)*Math.pow(v.wheels.getAngularVelocity(i),2);
        result+=v.powertrain.dualClutchElasticEnergy(0);
        return result;
    }
    private static double independentLambda(double free,double response,double dt,double coefficient,double capacity,double exponent) {
        if(coefficient==0||capacity==0||free==0)return 0;
        if(exponent==1) return Math.clamp(coefficient*free/(1+dt*response*coefficient),-capacity,capacity);
        double lo=-capacity,hi=capacity;
        for(int i=0;i<120;i++) {
            double mid=(lo+hi)*.5, slip=free-dt*response*mid;
            double wanted=Math.copySign(Math.min(capacity,coefficient*Math.pow(Math.abs(slip),exponent)),slip);
            if(mid-wanted>0)hi=mid;else lo=mid;
        }
        return (lo+hi)*.5;
    }

    @Test void localRatioJacobianMatchesIndependentPowerLawAndNegativeTranspose() {
        for(double exponent:new double[]{.5,1,1.8}) for(double[] ratios:new double[][]{{2,1},{2,-1}})
                for(boolean saturated:new boolean[]{false,true})for(double direction:new double[]{-1,1}) {
            double coefficient=saturated?8:.15,capacity=saturated?30:1000;
            var v=rig(coefficient,capacity,exponent,ratios[0],ratios[1],false,"manualGearbox");
            var d=drive(v); LsdLink axle=d.lsd();
            speeds(v,12*direction,-3*direction); v.powertrain.setEngineTorqueFactor(0,0);
            double wl=v.wheels.getAngularVelocity(0),wr=v.wheels.getAngularVelocity(1);
            double jl=v.wheels.getDriveRotationalInertia(0),jr=v.wheels.getDriveRotationalInertia(1);
            double free=axle.leftRatio()*wl-axle.rightRatio()*wr;
            double response=axle.leftRatio()*axle.leftRatio()*(1/jl+DrivelineTestPhysics.MOUNT_INVERSE_INERTIA)
                    +axle.rightRatio()*axle.rightRatio()*(1/jr+DrivelineTestPhysics.MOUNT_INVERSE_INERTIA);
            double expected=independentLambda(free,response,DT,coefficient,capacity,exponent);
            assertEquals(saturated,Math.abs(expected)>=capacity-1e-8,"fixture must exercise the intended cap regime");
            v.powertrain.solve((float)DT);
            assertEquals(-axle.leftRatio()*expected,LsdPowertrainRuntimeTest.moment(v,5,8),3e-3);
            assertEquals(axle.rightRatio()*expected,LsdPowertrainRuntimeTest.moment(v,18,21),3e-3);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,5,8)/axle.leftRatio()
                    +LsdPowertrainRuntimeTest.moment(v,18,21)/axle.rightRatio(),3e-3,
                    "the same local coordinate must be returned through -J^T");
            LsdPowertrainRuntimeTest.integrate(v,(float)DT);
            double next=axle.leftRatio()*DrivelineTestPhysics.localSpeed(v,0)
                    -axle.rightRatio()*DrivelineTestPhysics.localSpeed(v,1);
            double wanted=Math.copySign(Math.min(capacity,coefficient*Math.pow(Math.abs(next),exponent)),next);
            assertEquals(wanted,expected,3e-2,"implicit solution must satisfy post-step power-law constitutive law");
            assertTrue(expected*next>=-1e-8,"viscous coupling produced energy");
        }
    }

    @Test void zeroCoefficientOrCapacityIsAnExactOpenAxleLimit() {
        for(double[] values:new double[][]{{0,50,1.8},{20,0,1.8}}) {
            var v=rig(values[0],values[1],values[2],2,-1,false,"manualGearbox");
            speeds(v,10,-2); v.powertrain.setEngineTorqueFactor(0,0); v.powertrain.solve((float)DT);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,5,8),0);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,18,21),0);
        }
    }

    @Test void neutralMainReleaseKeepsFiniteCapacityCouplingPassiveOverRepeatedSteps() {
        var v=rig(12,15,1.8,2,-1,false,"manualGearbox");
        v.powertrain.selectGear(0,1); v.powertrain.setEngineTorqueFactor(0,0);
        v.powertrain.engineState(0).running=false; v.powertrain.engineState(0).angularVelocity=0;
        speeds(v,20,-5);
        for(int i=0;i<200;i++) {
            SplitPowertrainRuntimeTest.clearForces(v);
            double before=energy(v); v.powertrain.solve((float)DT);
            double localTorque=-LsdPowertrainRuntimeTest.moment(v,5,8)/drive(v).lsd().leftRatio();
            assertTrue(Double.isFinite(localTorque));
            LsdPowertrainRuntimeTest.integrate(v,(float)DT);
            assertTrue(energy(v)<=before+2e-5);
        }
    }

    @Test void manualSequentialAndDctTransmitForwardReverseAndBackdriveTorque() {
        for(String gearbox:List.of("manualGearbox","sequentialGearbox","dctGearbox")) for(boolean reverse:new boolean[]{false,true}) {
            var v=rig(6,80,1.8,1,-1,true,gearbox);
            if(reverse)v.powertrain.requestShiftDown();else v.powertrain.requestShiftUp();
            if("dctGearbox".equals(gearbox) && !reverse) v.powertrain.requestShiftUp();
            v.powertrain.engineState(0).angularVelocity=200;
            v.powertrain.setEngineTorqueFactor(0,0); speeds(v,0,0);
            v.powertrain.solve((float)DT);
            double left=LsdPowertrainRuntimeTest.moment(v,5,8);
            assertTrue(Math.signum(left)==Math.signum(v.powertrain.debugActiveRatio()),gearbox+" reverse="+reverse);
            assertTrue(Double.isFinite(v.powertrain.transmittedTorque(0)));
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),5e-2);

            var backdrive=rig(6,80,1.8,1,-1,true,gearbox);
            if(reverse) backdrive.powertrain.requestShiftDown(); else backdrive.powertrain.requestShiftUp();
            if("dctGearbox".equals(gearbox) && !reverse) backdrive.powertrain.requestShiftUp();
            backdrive.powertrain.setEngineTorqueFactor(0,0); backdrive.powertrain.engineState(0).angularVelocity=0;
            backdrive.powertrain.engineState(0).running=false;
            double wheelDirection=reverse?-1:1; speeds(backdrive,40*wheelDirection,10*wheelDirection);
            for(int step=0;step<8;step++) {
                SplitPowertrainRuntimeTest.clearForces(backdrive);
                backdrive.powertrain.solve((float)DT);
                LsdPowertrainRuntimeTest.integrate(backdrive,(float)DT);
            }
            assertTrue(backdrive.powertrain.engineState(0).angularVelocity>0,gearbox+" reverse="+reverse+" must backdrive the crank");
            assertTrue(Double.isFinite(backdrive.powertrain.transmittedTorque(0)));
        }
    }

    @Test void dctBothChannelsRemainPassiveDuringActualEngagementHandoff() {
        var v=rig(.15,80,1.8,2,-1,true,"dctGearbox");
        v.powertrain.setEngineTorqueFactor(0,0); v.powertrain.engineState(0).angularVelocity=0;
        speeds(v,20,-40);
        for(double engagement:new double[]{.8,.6,.4,.2}) {
            v.powertrain.setDualClutchChannel(0,0,2,engagement);
            v.powertrain.setDualClutchChannel(0,1,3,1-engagement);
            SplitPowertrainRuntimeTest.clearForces(v);
            double before=energy(v); v.powertrain.solve((float)DT);
            assertTrue(v.powertrain.dualClutchTorque(0,0)<0);
            assertTrue(v.powertrain.dualClutchTorque(0,1)<0);
            assertTrue(v.powertrain.engineState(0).angularVelocity>0,"hubs must backdrive the crank");
            LsdPowertrainRuntimeTest.integrate(v,(float)DT);
            assertTrue(energy(v)<=before+1e-3,"handoff generated mechanical energy");
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),3e-2);
        }
    }

    @Test void unusedLsdAndSplitFieldsDoNotChangeAxleViscosity() {
        var a=rig(.15,80,1.8,2,-1,false,"manualGearbox");
        var b=rig(.15,80,1.8,2,-1,false,"manualGearbox");
        var rows=new ArrayList<>(b.powertrain.inputDevices());
        for(int i=0;i<rows.size();i++)if("differential".equals(rows.get(i).type())) {
            Device d=rows.get(i); var p=new java.util.LinkedHashMap<String,Object>(d.parameters());
            p.put("lsdPreload",1e6); p.put("lsdLockCoef",1e6); p.put("activeLockTorque",1e6);
            p.put("defaultClutchRatio",0); p.put("splitType","locked");
            rows.set(i,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),p));
        }
        b.powertrain.clear(); b.powertrain.addSpecs(rows); b.powertrain.finalizeSetup();
        for(var v:List.of(a,b)) {
            v.powertrain.setEngineTorqueFactor(0,0); speeds(v,12,-3); v.powertrain.solve((float)DT);
            assertEquals(0,v.powertrain.differentialLockCount(0));
        }
        for(int node=0;node<a.nodes.count;node++) {
            assertEquals(a.nodes.forceX[node],b.nodes.forceX[node],1e-5);
            assertEquals(a.nodes.forceY[node],b.nodes.forceY[node],1e-5);
            assertEquals(a.nodes.forceZ[node],b.nodes.forceZ[node],1e-5);
        }
    }

    @Test void downstreamMountReceivesTheSameLocalViscousReactionAndRowsAreOrderIndependent() {
        var a=rig(20,30,1.8,2,-1,true,"manualGearbox");
        var rows=new ArrayList<>(a.powertrain.inputDevices()); java.util.Collections.reverse(rows);
        var b=LsdPowertrainRuntimeTest.rig("viscous",viscous(20,30,1.8),2,-1,true);
        b.powertrain.clear(); b.powertrain.addSpecs(rows); b.powertrain.finalizeSetup();
        speeds(a,30,-10); speeds(b,30,-10); a.powertrain.setEngineTorqueFactor(0,0); b.powertrain.setEngineTorqueFactor(0,0);
        a.powertrain.solve((float)DT); b.powertrain.solve((float)DT);
        for(int w=0;w<2;w++) assertEquals(LsdPowertrainRuntimeTest.moment(a,w==0?5:18,w==0?8:21),
                LsdPowertrainRuntimeTest.moment(b,w==0?5:18,w==0?8:21),1e-4);
        for(int i=26;i<32;i++) {
            assertEquals(a.nodes.forceX[i],b.nodes.forceX[i],1e-4);
            assertEquals(a.nodes.forceY[i],b.nodes.forceY[i],1e-4);
            assertEquals(a.nodes.forceZ[i],b.nodes.forceZ[i],1e-4);
        }
        double lambda=-LsdPowertrainRuntimeTest.moment(a,5,8)/drive(a).lsd().leftRatio();
        assertEquals(lambda,LsdPowertrainRuntimeTest.moment(a,29,31),2e-3);
    }

    @Test void nonlinearHydraulicExtraUsesMixedPassiveMapWithoutLsdCapacityPolicy() {
        for(double exponent:new double[]{.5,1,1.8})for(boolean saturated:new boolean[]{false,true}) {
        double coefficient=saturated?12:.01, capacity=saturated?20:1000;
        var seed=LsdPowertrainRuntimeTest.rig("viscous",viscous(coefficient,capacity,exponent),2,-1,false);
        var rows=new ArrayList<>(seed.powertrain.inputDevices());
        rows.set(1,new Device("torqueConverter","clutch","engine",1,OtherTransmissionPowertrainTest.FLUID));
        rows.set(2,new Device("automaticGearbox","box","clutch",1,OtherTransmissionPowertrainTest.DIRECTIONS));
        seed.powertrain.clear(); seed.powertrain.addSpecs(rows); seed.powertrain.finalizeSetup();
        assertEquals(1,seed.powertrain.driveCount(),seed.powertrain.configurationDiagnostics().toString());
        seed.powertrain.selectGear(0,2); seed.powertrain.setEngineTorqueFactor(0,0);
        seed.powertrain.setConverterLockup(0,.6); seed.powertrain.engineState(0).angularVelocity=160; speeds(seed,20,-5);
        var axle=drive(seed).lsd(); var left=drive(seed).wheels().get(axle.leftLink());
        SplitPowertrainRuntimeTest.clearForces(seed);
        double omega=seed.powertrain.engineState(0).angularVelocity;
        double additionalInertia=((Number)OtherTransmissionPowertrainTest.FLUID.get("additionalEngineInertia")).doubleValue();
        double before=energy(seed)+.5*additionalInertia*omega*omega;
        seed.powertrain.solve((float)DT);
        assertNotEquals(0,seed.powertrain.converterHousingTorque(0),1e-9,"fluid channel must be active");
        assertNotEquals(0,seed.powertrain.converterLockupTorque(0),1e-9,"parallel lockup channel must be active");
        double output=seed.powertrain.converterTurbineTorque(0),gear=seed.powertrain.debugActiveRatio();
        double main=gear*left.ratio()*left.share()*output;
        double lambda=(main-LsdPowertrainRuntimeTest.moment(seed,5,8))/axle.leftRatio();
        LsdPowertrainRuntimeTest.integrate(seed,(float)DT);
        double next=axle.leftRatio()*seed.wheels.getAngularVelocity(0)-axle.rightRatio()*seed.wheels.getAngularVelocity(1);
        assertEquals(Math.copySign(Math.min(capacity,coefficient*Math.pow(Math.abs(next),exponent)),next),lambda,2e-2);
        assertEquals(saturated,Math.abs(lambda)>=capacity-2e-2,"hydraulic fixture must exercise both cap regimes");
        assertTrue(lambda*next>=0,"post-step axle viscous response must dissipate local slip");
        assertEquals(0,LsdPowertrainRuntimeTest.moment(seed,0,seed.nodes.count-1),5e-2);
        double nextOmega=seed.powertrain.engineState(0).angularVelocity;
        assertTrue(energy(seed)+.5*additionalInertia*nextOmega*nextOmega<=before+1e-3,
                "fluid, lockup and axle viscosity generated rotor energy");
        }
    }

    @Test void extraCentralOrMultipleNonlinearTopologiesAreRejectedRatherThanOpened() {
        var rows=new ArrayList<>(SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100),false,1,1));
        Device original=rows.get(5);
        rows.set(5,new Device(original.type(),original.name(),original.inputName(),original.inputIndex(),viscous(5,20,1.8)));
        var rejected=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(rejected.drives().isEmpty());
        assertTrue(rejected.diagnostics().stream().anyMatch(d->d.contains("standalone local coupling")),rejected.diagnostics().toString());
    }

    @Test void invalidHubResponseDoesNotCommitAxleTorqueOrEngineAndRecoversAfterRepair() {
        for(String gearbox:List.of("manualGearbox","dctGearbox")) {
            var v=rig(10,50,1.8,2,-1,false,gearbox);
            var reference=rig(10,50,1.8,2,-1,false,gearbox);
            for(var body:List.of(v,reference)) {
                body.powertrain.setEngineTorqueFactor(0,0); body.powertrain.engineState(0).angularVelocity=200;
                speeds(body,20,-5);
                if(gearbox.equals("dctGearbox")) {
                    body.powertrain.setDualClutchChannel(0,0,2,.6);
                    body.powertrain.setDualClutchChannel(0,1,3,.4);
                } else body.powertrain.requestShiftUp();
                body.powertrain.solve((float)DT); SplitPowertrainRuntimeTest.clearForces(body);
            }
            double engine=v.powertrain.engineState(0).angularVelocity;
            double memory=v.powertrain.dualClutchElasticEnergy(0);
            assertTrue(memory>0,"failure must preserve nonzero committed main-clutch memory");
            for(int node=5;node<=8;node++)v.nodes.mass[node]=0;
            v.powertrain.solve((float)DT);
            assertEquals(engine,v.powertrain.engineState(0).angularVelocity,0);
            assertEquals(memory,v.powertrain.dualClutchElasticEnergy(0),0);
            for(int node=0;node<v.nodes.count;node++) {
                assertEquals(0,v.nodes.forceX[node],0); assertEquals(0,v.nodes.forceY[node],0); assertEquals(0,v.nodes.forceZ[node],0);
            }
            for(int node=5;node<=8;node++)v.nodes.mass[node]=1;
            v.powertrain.solve((float)DT); reference.powertrain.solve((float)DT);
            assertEquals(reference.powertrain.engineState(0).angularVelocity,v.powertrain.engineState(0).angularVelocity,1e-5);
            assertEquals(reference.powertrain.dualClutchElasticEnergy(0),v.powertrain.dualClutchElasticEnergy(0),1e-5);
            for(int node=0;node<v.nodes.count;node++) {
                assertEquals(reference.nodes.forceX[node],v.nodes.forceX[node],1e-4);
                assertEquals(reference.nodes.forceY[node],v.nodes.forceY[node],1e-4);
                assertEquals(reference.nodes.forceZ[node],v.nodes.forceZ[node],1e-4);
            }
        }
    }
}
