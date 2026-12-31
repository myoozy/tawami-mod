/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import com.sun.management.ThreadMXBean;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;
import java.lang.management.ManagementFactory;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.*;

/** Allocation counter regression, not a timing benchmark. Fixtures/setup stay outside measurement. */
class PowertrainAllocationTest {
    private static volatile double sampleSink;
    private static ThreadMXBean allocationCounter() {
        var bean=ManagementFactory.getThreadMXBean();
        assumeTrue(bean instanceof ThreadMXBean);
        var counter=(ThreadMXBean)bean;
        assumeTrue(counter.isThreadAllocatedMemorySupported());
        if (!counter.isThreadAllocatedMemoryEnabled()) counter.setThreadAllocatedMemoryEnabled(true);
        return counter;
    }
    @Test void curveSamplingDoesNotCopyAndExportsRemainDefensive() {
        var p=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,0,0,100,400,200,
                new double[]{0,2000,6000},new double[]{100,200,100});
        assertEquals(3,p.curvePointCount()); assertEquals(2000,p.curveRpmAt(1));
        assertEquals(200,p.curveTorqueAt(1)); assertEquals(200,p.peakTorque());
        assertEquals(150,p.torqueAtRpm(1000)); assertEquals(150,p.torqueAtRpm(4000));
        assertEquals(100,p.torqueAtRpm(-100)); assertEquals(0,p.torqueAtRpm(8000));
        var rpm=p.copyRpmCurve(); rpm[1]=0; assertEquals(2000,p.curveRpmAt(1));
        var torque=p.copyTorqueCurve(); torque[1]=0; assertEquals(200,p.curveTorqueAt(1));
        assertThrows(IllegalArgumentException.class,()->p.torqueAtRpm(Double.NaN));
        var bean=allocationCounter(); long thread=Thread.currentThread().threadId();
        for(int i=0;i<30000;i++) sampleSink=p.torqueAtRpm(i%6000)+p.curveRpmAt(i%3)+p.curveTorqueAt(i%3);
        long start=bean.getThreadAllocatedBytes(thread);
        for(int i=0;i<10000;i++) sampleSink=p.torqueAtRpm(i%6000)+p.curveRpmAt(i%3)+p.curveTorqueAt(i%3);
        long bytes=bean.getThreadAllocatedBytes(thread)-start;
        assertTrue(bytes<=256,"Curve sample allocation: "+bytes);
    }
    @Test void warmedValidRuntimePathsHaveNoSustainedSubstepAllocation() {
        SoftBodyVehicle[] vehicles={
                CenterPowertrainTest.rig(Map.of("diffType","open"),true,1,1),
                LsdPowertrainRuntimeTest.rig("lsd",Map.of("lsdPreload",20,"lsdLockCoef",.2),1,1,true),
                SplitPowertrainRuntimeTest.rig(Map.of("splitType","locked","lockTorque",100),true,1,1),
                CenterPowertrainTest.rig(CenterPowertrainTest.parameters(10,100,.5,.3),true,1,2),
                DualClutchPowertrainTest.rig(true,true),
                MultiAxlePowertrainTest.rig(Map.of("splitType","locked","lockTorque",100),
                        Map.of("diffType","lsd","lsdPreload",20,"lsdLockCoef",.2),
                        Map.of("diffType","lsd","lsdPreload",20,"lsdLockCoef",.2),1,1,true),
                CentralLsdPowertrainTest.rig(CentralLsdPowertrainTest.devices(
                        Map.of("diffType","lsd","diffTorqueSplit",.65,"lsdPreload",20,"lsdLockCoef",.2,"lsdRevLockCoef",.1),
                        Map.of("diffType","lsd","lsdPreload",10,"lsdLockCoef",.2,"lsdRevLockCoef",.1),true,true),
                        new double[]{0,0,0,0}),
                AxleViscousPowertrainTest.rig(15,80,1.8,2,-1,true,"dctGearbox"),
                OtherTransmissionPowertrainTest.rig("torqueConverter","automaticGearbox",
                        OtherTransmissionPowertrainTest.FLUID,OtherTransmissionPowertrainTest.DIRECTIONS,true),
                HydraulicCoupledPowertrainTest.rig(CenterPowertrainTest.devices(
                        CenterPowertrainTest.parameters(10,100,2,.3),true,1,2)),
                CitybusHydraulicPowertrainTest.allocationRig(),
                HydraulicSplitNetworkTest.allocationRig(),
                GeneralTreePowertrainTest.eightByEightAllocationRig(),
                OtherTransmissionPowertrainTest.rig("centrifugalClutch","cvtGearbox",
                        OtherTransmissionPowertrainTest.CENT,OtherTransmissionPowertrainTest.CVT,false)
        };
        var bean=allocationCounter(); long thread=Thread.currentThread().threadId();
        for(var v:vehicles) {
            v.powertrain.requestShiftUp(); v.powertrain.setControls(.5f,0);
            for(int i=0;i<20000;i++) step(v);
            long start=bean.getThreadAllocatedBytes(thread);
            for(int i=0;i<3000;i++) step(v);
            long bytes=bean.getThreadAllocatedBytes(thread)-start;
            assertTrue(bytes<=256,"Substep allocation for "+v.powertrain.inputDevices().get(1).type()+": "+bytes);
        }
    }
    private static void step(SoftBodyVehicle v) {
        SplitPowertrainRuntimeTest.clearForces(v);
        v.powertrain.engineState(0).angularVelocity=200;
        v.powertrain.solve(.0005f);
    }
}
