/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class HydraulicCoupledPowertrainTest {
    static SoftBodyVehicle rig(List<Device> rows) {
        var v=SplitPowertrainRuntimeTest.body(); var r=new ArrayList<>(rows);
        r.set(1,new Device("torqueConverter","clutch","engine",1,OtherTransmissionPowertrainTest.FLUID));
        r.set(2,new Device("automaticGearbox","box","clutch",1,OtherTransmissionPowertrainTest.DIRECTIONS));
        v.powertrain.addSpecs(r); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        return v;
    }
    @Test void hydraulicCentralPowerLawIsPassiveWithOneRealHubIntegration() {
        for(double exponent:new double[]{.5,1,2,4}) {
            var v=rig(CenterPowertrainTest.devices(CenterPowertrainTest.parameters(10,100,exponent,.3),false,1,2));
            v.powertrain.selectGear(0,2); v.powertrain.setEngineTorqueFactor(0,0);
            v.powertrain.setConverterLockup(0,.4); v.powertrain.engineState(0).angularVelocity=120;
            for(int w=0;w<4;w++) CenterPowertrainTest.speed(v,w,w<2?30:2);
            double energy=energy(v);
            for(int step=0;step<300;step++) {
                SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.solve(.0005f);
                double[] expected=new double[4];
                for(int w=0;w<4;w++) expected[w]=v.wheels.getAngularVelocity(w)+.0005f*CenterPowertrainTest.torque(v,w)
                        /v.wheels.getDriveRotationalInertia(w);
                LsdPowertrainRuntimeTest.integrate(v,.0005f);
                for(int w=0;w<4;w++) assertEquals(expected[w],v.wheels.getAngularVelocity(w),1e-5);
                double next=energy(v); assertTrue(next<=energy+1e-3,"energy grew: "+exponent+" "+step);
                energy=next;
                assertEquals(v.powertrain.transmittedTorque(0)-v.powertrain.converterTurbineTorque(0),
                        v.powertrain.converterHousingTorque(0),1e-4);
            }
        }
    }
    static double energy(SoftBodyVehicle v) {
        double e=.5*1.1*Math.pow(v.powertrain.engineAngularVelocity(0),2);
        for(int w=0;w<v.wheels.count;w++) e+=.5*v.wheels.getDriveRotationalInertia(w)*Math.pow(v.wheels.getAngularVelocity(w),2);
        return e;
    }
    @Test void neutralLeavesAxleCouplingActiveButUnloadsPumpAndLockup() {
        var v=rig(CenterPowertrainTest.devices(CenterPowertrainTest.parameters(10,100,1,.5),false,1,1));
        CenterPowertrainTest.speed(v,0,20); CenterPowertrainTest.speed(v,1,20);
        v.powertrain.setConverterLockup(0,1); v.powertrain.solve(.01f);
        assertEquals(0,v.powertrain.transmittedTorque(0)); assertEquals(0,v.powertrain.converterTurbineTorque(0));
        assertTrue(CenterPowertrainTest.torque(v,0)<0); assertTrue(CenterPowertrainTest.torque(v,2)>0);
    }
    @Test void hydraulicSplitAndCommandedCentralLockUseTheirExistingMaps() {
        for(var rows:List.of(SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100),true,1,1),
                CenterPowertrainTest.devices(Map.of("diffType","activeLock","lockTorque",100),true,1,1))) {
            var v=rig(rows); v.powertrain.selectGear(0,2);
            v.powertrain.engineState(0).angularVelocity=200;
            if(v.powertrain.hasDifferentialLock(0)) v.powertrain.setDifferentialLockRatio(0,1);
            for(int w=0;w<4;w++) CenterPowertrainTest.speed(v,w,w<2?30:0);
            v.powertrain.solve(.01f);
            assertTrue(CenterPowertrainTest.torque(v,2)>0);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),2e-2);
            assertTrue(Double.isFinite(v.powertrain.converterTurbineTorque(0)));
        }
    }
    @Test void hydraulicLsdCapacityAndReverseAreFinite() {
        var seed=LsdPowertrainRuntimeTest.rig("lsd",Map.of("lsdPreload",20,"lsdLockCoef",.3,"lsdRevLockCoef",.1),1,2,false);
        var rows=new ArrayList<>(seed.powertrain.inputDevices());
        rows.set(1,new Device("torqueConverter","clutch","engine",1,OtherTransmissionPowertrainTest.FLUID));
        rows.set(2,new Device("automaticGearbox","box","clutch",1,OtherTransmissionPowertrainTest.DIRECTIONS));
        seed.powertrain.clear(); seed.powertrain.addSpecs(rows); seed.powertrain.finalizeSetup();
        assertEquals(1,seed.powertrain.driveCount()); seed.powertrain.selectGear(0,0);
        seed.powertrain.solve(.01f);
        assertTrue(Double.isFinite(seed.powertrain.converterTurbineTorque(0)));
        assertTrue(LsdPowertrainRuntimeTest.moment(seed,5,8)<0);
    }
    @Test void invalidResponseClearsHydraulicTelemetryWithoutCommittingForces() {
        var v=rig(SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100),false,1,1));
        v.powertrain.selectGear(0,2); v.powertrain.solve(.01f);
        assertTrue(v.powertrain.converterTurbineTorque(0)>0);
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.setSplitClutchRatio(0,Double.NaN);
        v.powertrain.solve(.01f);
        assertEquals(0,v.powertrain.converterTurbineTorque(0)); assertEquals(0,v.powertrain.converterHousingTorque(0));
        for(int w=0;w<4;w++) assertEquals(0,CenterPowertrainTest.torque(v,w));
    }
}
