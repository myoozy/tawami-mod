// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import me.mzy.tawami.simulation.physics.*;
import me.mzy.tawami.assets.jbeam.*;
import me.mzy.tawami.simulation.physics.*;
import org.junit.jupiter.api.Test;
import java.nio.file.*;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class TurboPressurePreparedTest {
    private static void clearForces(SoftBodyVehicle v) { java.util.Arrays.fill(v.nodes.forceX,0); java.util.Arrays.fill(v.nodes.forceY,0); java.util.Arrays.fill(v.nodes.forceZ,0); }
    static final double DT=(double)(float).0005;
    private static ProjectTurboPreparedDriver driver(NaturallyAspiratedEngineSolver.State e) {
        var n=new NaturallyAspiratedEngineSolver.Parameters(.3,800,6000,5,.01,80,1200,200,new double[]{0,6000},new double[]{200,200});
        var in=new ProjectTurboInputMapper.Inputs(1.1,15.5,2e-6,5000,10.3,11.3,6000,new double[]{0,24000,60000,250000},new double[]{-3.5,-1.5,22,45},new double[]{0,3000,6000},new double[]{.1,1,1});
        var gates=ProjectTurboGateSchedule.from(Map.of("wastegateStart",10.3,"wastegateLimit",11.3),45,new ArrayList<>());
        e.running=true;e.angularVelocity=3000*Math.PI/30;
        return new ProjectTurboPreparedDriver(e,n,new ProjectTurboInputMapper.ScheduledInputs(in,gates),new ManualGearboxSolver(new double[]{0,1}),5000);
    }
    @Test void preparedPressureIsAppliedOnceAndResetFailureAndShutdownRemainCoherent() throws Exception {
        var e=new NaturallyAspiratedEngineSolver.State();var d=driver(e);
        d.reset(0);e.running=true;
        boolean negative=false,subUnit=false;
        for(int i=0;i<2000;i++) {
            e.angularVelocity=3000*Math.PI/30;
            double before=d.pressurePSI();
            d.step(DT,1,false,0,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.HARD,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            assertEquals(ProjectTurboTorqueGain.fromSignedCurvePSI(before),d.lastCombustionGain());
            assertEquals(200*d.lastCombustionGain(),e.combustionTorque,1e-10);
            negative|=d.pressurePSI()<0;
            subUnit|=d.lastCombustionGain()>0&&d.lastCombustionGain()<1;
        }
        assertTrue(negative&&subUnit,"startup must traverse signed pressure and reduced combustion before boosting");
        assertTrue(d.pressurePSI()>5);
        double saved=d.pressurePSI(),axis=d.omega();
        d.step(.001,1,false,0,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.HARD,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
        assertFalse(d.active());assertEquals(axis,d.omega());assertEquals(0,d.pressurePSI());
        var field=ProjectTurboPreparedDriver.class.getDeclaredField("pressurePSI");field.setAccessible(true);
        assertEquals(saved,field.getDouble(d),"failed companion duration must roll output back with shaft");
        d.reset(5000);assertEquals(0,d.pressurePSI());assertEquals(1,d.lastCombustionGain());
        for(int i=0;i<2000;i++) {e.angularVelocity=3000*Math.PI/30;d.step(DT,1,false,0,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.HARD,ProjectTurboPreparedDriver.SupplyMode.REQUEST,false);}
        assertTrue(d.pressurePSI()>5);assertEquals(1,d.lastCombustionGain());
        for(int i=0;i<1000;i++){e.running=false;e.angularVelocity=0;d.step(DT,0,false,0,1,1,false);}
        assertEquals(0,d.pressurePSI());assertEquals(0,e.combustionTorque);
        d.clear();assertFalse(d.active());assertEquals(0,d.pressurePSI());
    }
    @Test void freelyEvolvingEnginePressureAndCombustionConvergeAcrossReleaseAndReopen() {
        var a=new NaturallyAspiratedEngineSolver.State();var b=new NaturallyAspiratedEngineSolver.State();
        var coarse=driver(a);var fine=driver(b);
        for(int i=0;i<6000;i++) {
            double opening=i>=2000&&i<2500?0:1;
            coarse.step(DT,opening,false,.7*a.angularVelocity,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.SOFT,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            for(int j=0;j<2;j++)fine.step(DT/2,opening,false,.7*b.angularVelocity,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.SOFT,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            assertTrue(coarse.active()&&fine.active());
            if(i%100==0) {
                assertEquals(coarse.pressurePSI(),fine.pressurePSI(),.1);
                assertEquals(a.angularVelocity,b.angularVelocity,Math.max(.1,.01*Math.abs(b.angularVelocity)));
            }
        }
    }
    @Test void releasedControllerVentsWhileIdleRescueStillSuppliesCombustion() {
        var e=new NaturallyAspiratedEngineSolver.State();var d=driver(e);
        for(int i=0;i<2000;i++) {
            e.angularVelocity=3000*Math.PI/30;
            d.step(DT,1,false,0,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.SOFT,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
        }
        assertTrue(d.pressurePSI()>5);
        e.angularVelocity=600*Math.PI/30;
        double before=d.pressurePSI(),minRpm=Double.POSITIVE_INFINITY,maxRpm=0;
        for(int i=0;i<8000;i++) {
            d.step(DT,0,false,.5*e.angularVelocity,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.SOFT,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            assertTrue(d.active()&&e.running);
            if(i==0) {
                assertTrue(e.actualThrottle>0,"idle rescue must be active for this witness");
                assertEquals(before-150*DT,d.pressurePSI(),1e-10);
                assertTrue(e.combustionTorque>0);
            }
            if(i>=400)assertEquals(0,d.pressurePSI());
            if(i>=4000){double rpm=e.angularVelocity*30/Math.PI;minRpm=Math.min(minRpm,rpm);maxRpm=Math.max(maxRpm,rpm);}
        }
        assertTrue(minRpm>700&&maxRpm<900);
        assertTrue(maxRpm-minRpm<10,"no sustained large idle oscillation");
    }
    @Test void nearClosedSweepConvergesWithFreeCrankAndIdleControl() {
        var a=new NaturallyAspiratedEngineSolver.State();var b=new NaturallyAspiratedEngineSolver.State();
        var coarse=driver(a);var fine=driver(b);
        for(int i=0;i<8000;i++) {
            double opening=i<2000?1:i<3000?0:i<4000?.01:i<5000?.015:i<6000?.02:1;
            coarse.step(DT,opening,false,.7*a.angularVelocity,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.SOFT,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            for(int j=0;j<2;j++)fine.step(DT/2,opening,false,.7*b.angularVelocity,1,1,false,NaturallyAspiratedEngineSolver.LimiterMode.SOFT,ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            assertTrue(coarse.active()&&fine.active());
            assertTrue(Double.isFinite(a.combustionTorque)&&Double.isFinite(b.combustionTorque));
            if(i%100==0) {
                assertEquals(coarse.pressurePSI(),fine.pressurePSI(),.1);
                assertEquals(a.angularVelocity,b.angularVelocity,Math.max(.1,.01*Math.abs(b.angularVelocity)));
            }
            if(i>=3400&&i<4000)assertEquals(0,coarse.pressurePSI());
        }
    }
}
