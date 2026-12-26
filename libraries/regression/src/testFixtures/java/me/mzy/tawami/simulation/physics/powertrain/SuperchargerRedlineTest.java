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

class SuperchargerRedlineTest {
    private static final double C=Math.PI/30,DT=(double).0005f;
    private static NaturallyAspiratedEngineSolver.Parameters parameters() {
        return new NaturallyAspiratedEngineSolver.Parameters(.3,800,6000,10,.02,100,1200,200,
                new double[]{0,8000},new double[]{400,400});
    }
    private static ProjectSuperchargerPreparedDriver driver(NaturallyAspiratedEngineSolver.State s,Double max) {
        return new ProjectSuperchargerPreparedDriver(s,parameters(),
                new ProjectSuperchargerPreparedDriver.Inputs(2,5.2,250,max,.04,new double[]{0,100},new double[]{.2,1}));
    }
    private static double endpoint(Double max) {return max==null?6000:Math.min(6000,max/2);}
    private static void warm(NaturallyAspiratedEngineSolver.State s,ProjectSuperchargerPreparedDriver d,double rpm) {
        s.running=true;
        for(int i=0;i<800;i++){s.angularVelocity=rpm*C;d.step(DT,1,false,0,1);}
    }

    @Test void forwardCurveEndpointDoesNotBecomeAnArtificialPressureDump() {
        for(Double max:new Double[]{null,16000.,12000.,8000.}) {
            var s=new NaturallyAspiratedEngineSolver.State();var d=driver(s,max);
            double boundary=endpoint(max);warm(s,d,boundary);
            double expected=d.targetPressurePSI(boundary,1);
            for(double rpm:new double[]{6000.01,6050,12000}) {
                s.angularVelocity=rpm*C;d.step(DT,1,false,0,1);
                assertEquals(expected,d.pressurePSI(),1e-10,"forward pressure endpoint max="+max+" rpm="+rpm);
                assertEquals(ProjectSuperchargerPreparedDriver.combustionGain(expected),d.lastCombustionGain(),1e-10);
                assertEquals(0,s.combustionTorque,"fuel limiter still cuts combustion");
                double damping=parameters().dynamicFriction()+d.driveDamping();
                assertEquals((rpm*C-DT*10/.3)/(1+DT*damping/.3),s.angularVelocity,1e-10,"crank speed is not clamped");
                assertFalse(d.diagnostic().contains("venting"));
                assertTrue(d.pressurePSI()<=d.maximumPressurePSI()+1e-10);
            }
            assertThrows(IllegalArgumentException.class,()->d.targetPressurePSI(boundary+1,1),"strict reference function keeps its declared interpolation domain");
            s.angularVelocity=-100;d.step(DT,1,false,0,1);
            assertEquals(1,d.lastCombustionGain());assertEquals(expected-250*DT,d.pressurePSI(),1e-10);
            assertTrue(d.diagnostic().contains("venting"));
            s.angularVelocity=3000*C;d.step(DT,0,false,0,1);
            assertEquals(expected-500*DT,d.pressurePSI(),1e-10,"release still vents");
            d.reset();assertEquals(0,d.pressurePSI());assertTrue(d.diagnostic().isEmpty());
        }
    }

    @Test void existingInteriorFormulaAndCapacityEnvelopeStayUnchanged() {
        for(Double max:new Double[]{null,16000.,12000.,8000.}) {
            var d=driver(new NaturallyAspiratedEngineSolver.State(),max);
            double ref=max==null?.85*6000*2:max;
            for(int i=0;i<=100;i++)for(int j=0;j<=100;j++) {
                double rpm=endpoint(max)*i/100,u=j/100.;
                double q=5.2*(2*rpm)/1000*(.2+.8*u)*Math.min(1,20*u)*(1-.35*Math.pow(2*rpm/ref,2));
                assertEquals(q,d.targetPressurePSI(rpm,u),1e-10);
                assertTrue(q<=d.maximumPressurePSI()+1e-10);
            }
        }
    }

    @Test void nonBinaryRatioEndpointRoundoffDoesNotRejectTheOwner() {
        var s=new NaturallyAspiratedEngineSolver.State();
        var p=new NaturallyAspiratedEngineSolver.Parameters(.3,800,12000,10,.02,100,1200,200,
                new double[]{0,12000},new double[]{400,400});
        var d=new ProjectSuperchargerPreparedDriver(s,p,new ProjectSuperchargerPreparedDriver.Inputs(
                1.2,5.2,250,12500.,.04,new double[]{0,100},new double[]{.2,1}));
        warm(s,d,12000);
        assertEquals(5.2*12.5*.65,d.pressurePSI(),1e-10);
        assertTrue(d.diagnostic().contains("endpoint held"));
    }

    @Test void freeHardLimiterKeepsPressureWhileFuelCycles() {
        for(Double max:new Double[]{null,16000.,12000.,8000.}) {
            var s=new NaturallyAspiratedEngineSolver.State();var d=driver(s,max);s.running=true;s.angularVelocity=3000*C;
            double minimum=Double.POSITIVE_INFINITY,maximum=0;int cuts=0,fueled=0;
            for(int i=0;i<20000;i++) {
                d.step(DT,1,false,0,1);
                assertTrue(Double.isFinite(s.angularVelocity));
                assertTrue(d.pressurePSI()<=d.maximumPressurePSI()+1e-10);
                if(i>=16000) {
                    minimum=Math.min(minimum,d.pressurePSI());maximum=Math.max(maximum,d.pressurePSI());
                    if(s.limiterActive)cuts++;else fueled++;
                    assertTrue(d.lastCombustionGain()>1);
                }
            }
            double expected=d.targetPressurePSI(endpoint(max),1);
            assertTrue(cuts>0&&fueled>0,"actual hard limiter cycles");
            assertTrue(minimum>=.98*expected,"redline pressure must remain within 2% of curve endpoint: "+minimum+" / "+expected);
            System.out.println("[redline] max="+max+" pressureRange="+minimum+".."+maximum+" cuts="+cuts+" fueled="+fueled);
        }
    }

}
