// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class DifferentialLockPowertrainTest {
    @Test void activeLockStartsReleasedAndExplicitCommandCouplesInNeutral() {
        var v=LsdPowertrainRuntimeTest.rig("activeLock",Map.of("activeLockTorque",40),1,1,false);
        CenterPowertrainTest.speed(v,0,10); v.powertrain.solve(.01f);
        assertEquals(0,CenterPowertrainTest.torque(v,0));
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.setDifferentialLockRatio(0,.5); v.powertrain.solve(.01f);
        assertEquals(-20,CenterPowertrainTest.torque(v,0),1e-4); assertEquals(20,CenterPowertrainTest.torque(v,1),1e-4);
        assertEquals(20,v.powertrain.differentialLockCapacity(0));
        assertThrows(IllegalArgumentException.class,()->v.powertrain.setDifferentialLockRatio(0,Double.NaN));
        v.powertrain.reset(); assertEquals(0,v.powertrain.differentialLockCapacity(0));
    }
    @Test void lockedDefaultEngagesAndLargeCapacitySticksWithUnequalHubInertias() {
        var v=LsdPowertrainRuntimeTest.rig("locked",Map.of("lockTorque",10000),1,1,true);
        CenterPowertrainTest.speed(v,0,10); v.powertrain.solve(.01f);
        SplitPowertrainRuntimeTest.integrate(v);
        assertEquals(v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(1),1e-4);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        v.powertrain.setDifferentialLockRatio(0,0); v.powertrain.reset(); assertEquals(10000,v.powertrain.differentialLockCapacity(0));
    }
    @Test void missingCapacityUsesClearlyDefinedRatedCarrierMoment() {
        var v=LsdPowertrainRuntimeTest.rig("activeLock",Map.of(),1,1,false);
        v.powertrain.setDifferentialLockRatio(0,1); assertEquals(600,v.powertrain.differentialLockCapacity(0));
        assertTrue(v.powertrain.configurationDiagnostics().toString().contains("rated base-engine carrier moment"));
        var override=LsdPowertrainRuntimeTest.rig("activeLock",Map.of("lockTorque",500,"activeLockTorque",200,"tawamiLockTorque",70),1,1,false);
        override.powertrain.setDifferentialLockRatio(0,1); assertEquals(70,override.powertrain.differentialLockCapacity(0));
    }
    @Test void singleAndDualClutchUseSameAxleLockCoordinateAndPairMounts() {
        for(boolean dct:new boolean[]{false,true}) {
            var v=LsdPowertrainRuntimeTest.rig("locked",Map.of("lockTorque",100),2,-1,true);
            if(dct) {
                var rows=new ArrayList<>(v.powertrain.inputDevices()); rows.remove(1);
                rows.set(1,new Device("dctGearbox","box","engine",1,Map.of("gearRatios",List.of(-2,0,2),"clutchTorque",200)));
                v.powertrain.clear(); v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
            }
            v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100;
            CenterPowertrainTest.speed(v,0,5); v.powertrain.solve(.05f);
            double sum=CenterPowertrainTest.torque(v,0)/2-CenterPowertrainTest.torque(v,1);
            assertEquals(6*v.powertrain.debugClutchTorque(),sum,1e-3);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        }
    }
    @Test void neutralCommandedLockDissipatesAcrossRealHubSteps() {
        var v=LsdPowertrainRuntimeTest.rig("activeLock",Map.of("activeLockTorque",40),1,1,false);
        CenterPowertrainTest.speed(v,0,12); CenterPowertrainTest.speed(v,1,-3);
        double previous=Double.POSITIVE_INFINITY;
        for(int i=0;i<500;i++) {
            v.powertrain.setDifferentialLockRatio(0,(i%4)/3.0); v.powertrain.solve(.01f); SplitPowertrainRuntimeTest.integrate(v);
            double a=v.wheels.getAngularVelocity(0),b=v.wheels.getAngularVelocity(1),energy=.5*4*a*a+.5*8*b*b;
            assertTrue(energy<=previous+1e-4); previous=energy; SplitPowertrainRuntimeTest.clearForces(v);
        }
    }
    @Test void centralLockUsesAxleAveragesWithSingleAndDualClutches() {
        for(boolean dct:new boolean[]{false,true}) {
            var rows=CenterPowertrainTest.devices(Map.of("diffType","activeLock","activeLockTorque",40),true,1,1);
            if(dct) { rows.remove(1); rows.set(1,new Device("dctGearbox","box","engine",1,Map.of("gearRatios",List.of(-2,0,2),"clutchTorque",200))); }
            var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
            assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
            v.powertrain.setDifferentialLockRatio(0,1);
            CenterPowertrainTest.speed(v,0,10); CenterPowertrainTest.speed(v,1,6); v.powertrain.solve(.01f);
            assertTrue(CenterPowertrainTest.torque(v,2)>0);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        }
    }
    @Test void invalidCapacitiesAndUnknownModesReject() {
        for(var value:List.of(-1,Double.NaN,"$missing")) {
            var v=SplitPowertrainRuntimeTest.body();
            var rows=CenterPowertrainTest.devices(Map.of("diffType","locked","lockTorque",value),false,1,1);
            assertTrue(BaselinePowertrainCompiler.compile(rows,v.wheels).drives().isEmpty());
        }
    }
    @Test void asymmetricCentralLockDistributesWeightedShareAndEngagesAcrossBackends() {
        double split=.55;
        var simple=CenterPowertrainTest.rig(Map.of("diffType","activeLock","lockTorque",10000,"diffTorqueSplit",split),true,1,1);
        simple.powertrain.requestShiftUp(); simple.powertrain.engineState(0).angularVelocity=100;
        simple.powertrain.solve(.01f);
        double input=4*simple.powertrain.debugClutchTorque();
        assertTrue(input>0);
        assertEquals(input*split*3,CenterPowertrainTest.torque(simple,0)+CenterPowertrainTest.torque(simple,1),1e-3);
        assertEquals(input*(1-split)*5,CenterPowertrainTest.torque(simple,2)+CenterPowertrainTest.torque(simple,3),1e-3);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(simple,0,simple.nodes.count-1),1e-2);

        simple.powertrain.reset();
        SplitPowertrainRuntimeTest.clearForces(simple);
        simple.powertrain.setDifferentialLockRatio(0,1);
        CenterPowertrainTest.speed(simple,0,12); CenterPowertrainTest.speed(simple,1,12);
        CenterPowertrainTest.speed(simple,2,2); CenterPowertrainTest.speed(simple,3,2);
        double before=HydraulicCoupledPowertrainTest.energy(simple);
        simple.powertrain.solve(.01f);
        SplitPowertrainRuntimeTest.integrate(simple);
        assertEquals(CenterPowertrainTest.axle(simple,0,3),CenterPowertrainTest.axle(simple,1,5),1e-3);
        assertTrue(HydraulicCoupledPowertrainTest.energy(simple)<=before+1e-4);

        var coupledRows=new ArrayList<>(CenterPowertrainTest.devices(
                Map.of("diffType","activeLock","lockTorque",10000,"diffTorqueSplit",split),true,1,1));
        for(int i=0;i<coupledRows.size();i++) {
            Device axle=coupledRows.get(i);
            if("axle0".equals(axle.name()) || "axle1".equals(axle.name())) {
                coupledRows.set(i,new Device(axle.type(),axle.name(),axle.inputName(),axle.inputIndex(),
                        Map.of("diffType","lsd","lsdPreload",20,"lsdLockCoef",.2,"lsdRevLockCoef",.1)));
            }
        }
        var coupled=SplitPowertrainRuntimeTest.body();
        coupled.powertrain.addSpecs(coupledRows); coupled.powertrain.finalizeSetup();
        assertEquals(1,coupled.powertrain.driveCount(),coupled.powertrain.configurationDiagnostics().toString());
        coupled.powertrain.requestShiftUp(); coupled.powertrain.engineState(0).angularVelocity=100;
        coupled.powertrain.solve(.01f);
        double coupledInput=4*coupled.powertrain.debugClutchTorque();
        assertTrue(coupledInput>0);
        assertEquals(coupledInput*split*3,CenterPowertrainTest.torque(coupled,0)+CenterPowertrainTest.torque(coupled,1),1e-3);
        assertEquals(coupledInput*(1-split)*5,CenterPowertrainTest.torque(coupled,2)+CenterPowertrainTest.torque(coupled,3),1e-3);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(coupled,0,coupled.nodes.count-1),1e-2);

        coupled.powertrain.reset();
        SplitPowertrainRuntimeTest.clearForces(coupled);
        coupled.powertrain.setDifferentialLockRatio(0,1);
        CenterPowertrainTest.speed(coupled,0,12); CenterPowertrainTest.speed(coupled,1,12);
        CenterPowertrainTest.speed(coupled,2,2); CenterPowertrainTest.speed(coupled,3,2);
        coupled.powertrain.solve(.01f);
        assertTrue(CenterPowertrainTest.torque(coupled,0)<0);
        assertTrue(CenterPowertrainTest.torque(coupled,2)>0);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(coupled,0,coupled.nodes.count-1),1e-2);

        var coupledRigidRows=new ArrayList<>(CenterPowertrainTest.devices(
                Map.of("diffType","activeLock","lockTorque",10000,"diffTorqueSplit",split),false,2,3));
        for(int i=0;i<coupledRigidRows.size();i++) {
            Device axle=coupledRigidRows.get(i);
            if("axle0".equals(axle.name()) || "axle1".equals(axle.name())) {
                coupledRigidRows.set(i,new Device(axle.type(),axle.name(),axle.inputName(),axle.inputIndex(),
                        Map.of("diffType","lsd","lsdPreload",20,"lsdLockCoef",.2,"lsdRevLockCoef",.1)));
            }
        }
        var coupledRigid=SplitPowertrainRuntimeTest.body();
        coupledRigid.powertrain.addSpecs(coupledRigidRows); coupledRigid.powertrain.finalizeSetup();
        coupledRigid.powertrain.setDifferentialLockRatio(0,1);
        CenterPowertrainTest.speed(coupledRigid,0,12); CenterPowertrainTest.speed(coupledRigid,1,12);
        CenterPowertrainTest.speed(coupledRigid,2,2); CenterPowertrainTest.speed(coupledRigid,3,2);
        double coupledEnergy=mechanicalEnergy(coupledRigid);
        coupledRigid.powertrain.solve(.01f);
        assertTrue(CenterPowertrainTest.torque(coupledRigid,0)<0);
        assertTrue(CenterPowertrainTest.torque(coupledRigid,2)>0);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(coupledRigid,0,coupledRigid.nodes.count-1),1e-2);
        SplitPowertrainRuntimeTest.integrate(coupledRigid);
        assertTrue(mechanicalEnergy(coupledRigid)<=coupledEnergy+1e-3);
        SplitPowertrainRuntimeTest.clearForces(coupledRigid);
        coupledRigid.powertrain.solve(.01f);
        assertEquals(0,CenterPowertrainTest.torque(coupledRigid,0),1e-3);
        assertEquals(0,CenterPowertrainTest.torque(coupledRigid,2),1e-3);

        var hydraulic=HydraulicCoupledPowertrainTest.rig(CenterPowertrainTest.devices(
                Map.of("diffType","locked","lockTorque",100,"diffTorqueSplit",.65),true,1,1));
        hydraulic.powertrain.selectGear(0,2); hydraulic.powertrain.engineState(0).angularVelocity=200;
        for(int w=0;w<4;w++) CenterPowertrainTest.speed(hydraulic,w,w<2?25:5);
        hydraulic.powertrain.solve(.01f);
        assertTrue(CenterPowertrainTest.torque(hydraulic,2)>0);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(hydraulic,0,hydraulic.nodes.count-1),2e-2);
    }
    @Test void asymmetricCentralLockRejectsOutOfRangeSplit() {
        for(String mode:List.of("locked","activeLock")) {
            for(double bad:new double[]{0,1,-.2,1.2,Double.NaN}) {
                var rows=CenterPowertrainTest.devices(
                        Map.of("diffType",mode,"lockTorque",100,"diffTorqueSplit",bad),false,1,1);
                var result=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
                assertTrue(result.drives().isEmpty(),mode+" "+bad);
                assertTrue(result.diagnostics().toString().contains("diffTorqueSplit must be finite strictly between 0 and 1"),
                        result.diagnostics().toString());
            }
        }
    }
    private static double mechanicalEnergy(SoftBodyVehicle v) {
        double e=.5*Math.pow(v.powertrain.engineAngularVelocity(0),2);
        for(int i=0;i<v.nodes.count;i++) {
            double vx=v.nodes.velX[i],vy=v.nodes.velY[i],vz=v.nodes.velZ[i];
            e+=.5*v.nodes.mass[i]*(vx*vx+vy*vy+vz*vz);
        }
        return e;
    }
}
