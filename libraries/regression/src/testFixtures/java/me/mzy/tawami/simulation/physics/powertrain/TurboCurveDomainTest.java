// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

/** Equation/domain checks independent of vehicle identity and authored asset copies. */
class TurboCurveDomainTest {
    @Test void exhaustDriveIsZeroBeyondAuthoredDomain() {
        var s=shaft(0,new double[]{0,1000,2000},new double[]{-3,0,20},0);
        assertTrue(s.supply(6000,100)>0);
        assertEquals(0,s.supply(Math.nextUp(6000.0),100));
        var result=me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitTurbo(List.of(Map.of(
                "powertrain",List.of(List.of("type","name","inputName","inputIndex"),
                        List.of("combustionEngine","engine","dummy",0)),
                "engine",Map.of("maxRPM",7000,"turbocharger","turbo"),
                "turbo",Map.of("inertia",1,"maxExhaustPower",1000,"pressurePSI",List.of(List.of(0,-3),List.of(2000,20)),
                        "engineDef",List.of(List.of(0,1,1),List.of(6000,1,1))))),Map.of(),"engine");
        assertEquals(ProjectTurboInputMapper.Status.ADMITTED,result.status(),result.diagnostics().toString());
    }
    private static final double A=5.902026348688273, K=2.0897944225827487;
    private static final double BETA=12.102414528942916;
    private static ProjectTurboShaftSolver shaft(double friction,double[] rpm,double[] psi,double omega) {
        return new ProjectTurboShaftSolver(1,friction,0,1000,10,11,rpm,psi,
                new double[]{0,6000},new double[]{1,1},omega);
    }
    private static ProjectTurboInputMapper.ScheduledAdmission admit(List<List<Integer>> q) {
        return me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitTurbo(List.of(Map.of(
                "powertrain",List.of(List.of("type","name","inputName","inputIndex"),
                        List.of("combustionEngine","engine","dummy",0)),
                "engine",Map.of("maxRPM",6000,"turbocharger","turbo"),
                "turbo",Map.of("inertia",1,"maxExhaustPower",1000,"pressurePSI",q,
                        "engineDef",List.of(List.of(0,1,1),List.of(6000,1,1))))),Map.of(),"engine");
    }
    @Test void admissionAndConstructorShareTheCurveDomain() {
        for(var q:List.of(List.of(List.of(0,0),List.of(1000,10)),
                List.of(List.of(0,0),List.of(500,0),List.of(1000,10)),
                List.of(List.of(0,-3),List.of(1000,10)))) {
            var result=admit(q);
            assertEquals(ProjectTurboInputMapper.Status.ADMITTED,result.status(),result.diagnostics().toString());
            assertEquals(q.getFirst().get(1).doubleValue(),result.inputs().newSolver(0).signedCurvePSI());
        }
        for(var q:List.of(List.of(List.of(0,1),List.of(1000,10)),
                List.of(List.of(0,0),List.of(1000,0)),
                List.of(List.of(0,-3),List.of(1000,-1)),
                List.of(List.of(0,0),List.of(500,5),List.of(1000,4)))) {
            assertEquals(ProjectTurboInputMapper.Status.UNSUPPORTED_INPUT,admit(q).status());
            assertThrows(IllegalArgumentException.class,()->shaft(0,
                    q.stream().mapToDouble(r->r.getFirst()).toArray(),
                    q.stream().mapToDouble(r->r.get(1)).toArray(),0));
        }
    }
    @Test void zeroPlateauUsesNonnegativeBranchFromRestWithoutInventedCrossing() {
        var s=shaft(2,new double[]{0,10000,20000},new double[]{0,0,20},0);
        assertEquals(0,s.qzero());
        // Constant supply, unit gate and constant loss throughout this plateau.
        double acceleration=A*K*100-BETA*2;
        for(int i=0;i<1000;i++) {
            s.step(.00025,3000,10000);
            assertEquals(acceleration*(i+1)*.00025,s.omega(),1e-8);
            assertEquals(0,s.signedCurvePSI());
            assertEquals(0,s.eventCount());
        }
        // Continue across the zero plateau's end: no change in G, no branch event.
        for(int steps=1001;steps<=4000;steps++) {
            s.step(.00025,3000,10000);
            assertEquals(acceleration*steps*.00025,s.omega(),1e-8);
            assertEquals(0,s.eventCount());
        }
        assertTrue(s.signedCurvePSI()>0);
    }
    @Test void stoppingIsOneAxisEventAndRestartUsesTheSameEquation() {
        for(double power:new double[]{0,1}) {
            var s=shaft(2,new double[]{0,1000,2000},new double[]{0,0,20},.001);
            double deceleration=BETA*2-A*K*(1000*power/100000);
            s.step(.00025,3000,power);
            assertEquals(0,s.omega());
            assertEquals(1,s.eventCount());
            assertEquals("zero",s.eventKind(0));
            assertEquals(.001/deceleration,s.eventOffset(0),1e-8);
            for(int i=0;i<5;i++){s.step(.00025,3000,power);assertEquals(0,s.omega());assertEquals(0,s.eventCount());}
            s.step(.00025,3000,10000);
            assertEquals((A*K*100-BETA*2)*.00025,s.omega(),1e-8);
            assertEquals(0,s.eventCount());
        }
    }
    @Test void negativeBranchStillTransitionsAtFirstZeroIncludingAZeroPlateau() {
        var s=shaft(0,new double[]{0,1000,2000,3000},new double[]{-1,0,0,20},0);
        double boundary=1000*Math.PI/30, low=A*100, high=low*K;
        assertEquals(boundary,s.qzero());
        int up=0;
        for(int i=0;i<1000;i++) {
            s.step(.00025,3000,10000);
            double time=(i+1)*.00025;
            double expected=time<=boundary/low?time*low:boundary+(time-boundary/low)*high;
            assertEquals(expected,s.omega(),1e-8);
            for(int e=0;e<s.eventCount();e++){assertEquals("up",s.eventKind(e));up++;}
        }
        assertEquals(1,up);
    }
    @Test void forcedDriveReleaseAndReopenConvergeWithoutNegativePressure() {
        // Synthetic full-range dynamics; the project coefficients are fixed, not fitted.
        var coarse=new ProjectTurboShaftSolver(1,10,1e-6,1000,10,11,
                new double[]{0,30000,60000},new double[]{0,8,20},new double[]{0,6000},new double[]{1,1},0);
        var fine=new ProjectTurboShaftSolver(1,10,1e-6,1000,10,11,
                new double[]{0,30000,60000},new double[]{0,8,20},new double[]{0,6000},new double[]{1,1},0);
        double p=0,pFine=0,peak=0;
        for(int i=0;i<16000;i++) {
            boolean driven=i<6000||i>=8000;
            double power=driven?100000:0, opening=driven?1:0;
            p=ProjectTurboPressureOutput.advance(p,coarse.signedCurvePSI(),opening,true,25,.00025);
            coarse.step(.00025,3000,power);
            for(int j=0;j<2;j++) {
                pFine=ProjectTurboPressureOutput.advance(pFine,fine.signedCurvePSI(),opening,true,25,.000125);
                fine.step(.000125,3000,power);
            }
            assertEquals(fine.omega(),coarse.omega(),.1);
            assertEquals(pFine,p,.05);
            assertTrue(p>=0);
            if(i==6799)assertEquals(0,p,0,"release clears pressure in 0.2s");
            peak=Math.max(peak,p);
        }
        assertTrue(peak>1);
        assertTrue(p>1,"reopening restores positive pressure");
    }
}
