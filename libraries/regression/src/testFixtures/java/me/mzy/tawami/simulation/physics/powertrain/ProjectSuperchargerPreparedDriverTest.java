// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import java.nio.file.*;
import java.io.*;
import java.security.MessageDigest;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class ProjectSuperchargerPreparedDriverTest {
    private static final double C=Math.PI/30;
    @TempDir Path tempDir;
    private Path outputDirectory() throws IOException {
        Path out=Path.of(Optional.ofNullable(System.getenv("TAWAMI_SC_TEST_OUTPUT")).filter(s->!s.isBlank())
                .orElseGet(()->tempDir.toString()));
        Files.createDirectories(out);
        return out;
    }
    private static NaturallyAspiratedEngineSolver.Parameters params(double scale,double inertia) {
        return new NaturallyAspiratedEngineSolver.Parameters(inertia,800,6000,10,.02,100,1200,200,
                new double[]{0,8000},new double[]{400*scale,400*scale},NaturallyAspiratedEngineSolver.LimiterMode.SOFT);
    }
    private static ProjectSuperchargerPreparedDriver.Inputs inputs(double loss) {
        return new ProjectSuperchargerPreparedDriver.Inputs(2,5.2,250,16000.,loss,new double[]{0,100},new double[]{.2,1});
    }
    private static NaturallyAspiratedEngineSolver.State state(double rpm,boolean running) {
        var s=new NaturallyAspiratedEngineSolver.State();s.angularVelocity=rpm*C;s.running=running;return s;
    }

    @Test void copiedInputsAndParametersAndMissingReference() {
        double[] x={0,100},y={.2,1}; var p=params(1,.3);
        var in=new ProjectSuperchargerPreparedDriver.Inputs(2,5.2,250,null,.04,x,y);
        var d=new ProjectSuperchargerPreparedDriver(state(3000,true),p,in);
        double before=d.targetPressurePSI(6000,1);x[1]=0;y[1]=0;
        assertEquals(before,d.targetPressurePSI(6000,1));assertEquals(.02,p.dynamicFriction());
        assertTrue(before>0);
        assertThrows(IllegalArgumentException.class,()->inputs(-1));
        assertThrows(IllegalArgumentException.class,()->new ProjectSuperchargerPreparedDriver.Inputs(2,5,250,0.,.04,new double[]{0,100},new double[]{.2,1}));
        assertThrows(IllegalArgumentException.class,()->d.targetPressurePSI(6001,1));
    }

    @Test void analyticTorqueScaleAndLossDiscreteStep() throws Exception {
        var s=state(3000,true);var d=new ProjectSuperchargerPreparedDriver(s,params(1,.3),inputs(.04));
        double dt=.0005;
        // A deliberately RPM-clamped synthetic bench, distinct from the free trajectories.
        for(int i=0;i<400;i++){s.angularVelocity=3000*C;d.step(dt,1,false,0,1);}
        double q=5.2*6*(1-.35*Math.pow(6000./16000,2));
        assertEquals(q,d.pressurePSI(),1e-10);
        assertEquals(400*ProjectSuperchargerPreparedDriver.combustionGain(q),s.combustionTorque,1e-9);
        assertTrue(ProjectSuperchargerPreparedDriver.combustionGain(q)<1+q*(6894.757293168/101325));
        assertTrue(s.combustionTorque>800);
        assertTrue(s.combustionTorque-10-(.02+d.driveDamping())*s.angularVelocity>750);
        Files.writeString(outputDirectory().resolve("analytic.json"),String.format(Locale.ROOT,
                "{\"synthetic\":true,\"pressurePSI\":%.17g,\"grossNm\":%.17g,\"netBeforeExternalLoadNm\":%.17g,\"driveDamping\":%.17g}%n",
                q,s.combustionTorque,s.combustionTorque-10-(.02+d.driveDamping())*s.angularVelocity,d.driveDamping()),StandardOpenOption.CREATE_NEW);
        assertEquals(.04*400*30/(Math.PI*1000),d.driveDamping(),1e-12);
        s.angularVelocity=3000*C;
        d.step(dt,.5,false,123,.5);
        double combustion=100*ProjectSuperchargerPreparedDriver.combustionGain(q);
        double expected=(3000*C+dt*(combustion-123)/.3-dt*10/.3)/(1+dt*(.02+d.driveDamping())/.3);
        assertEquals(combustion,s.combustionTorque,1e-9);assertEquals(expected,s.angularVelocity,1e-12);
        assertEquals(d.driveDamping()*s.angularVelocity,d.lastDriveTorque());
    }

    @Test void zeroPressureZeroLossOneStepIsBitwiseNaAndStarterNotBoosted() {
        var a=state(3000,true);var b=state(3000,true);var p=params(1,.3);
        var d=new ProjectSuperchargerPreparedDriver(a,p,inputs(0));
        d.step(.0005,.5,false,123,.5);NaturallyAspiratedEngineSolver.step(b,p,.0005,.5,false,123,.5);
        assertEquals(Double.doubleToRawLongBits(b.angularVelocity),Double.doubleToRawLongBits(a.angularVelocity));
        assertEquals(b.combustionTorque,a.combustionTorque);
        var start=state(0,false);var starter=new ProjectSuperchargerPreparedDriver(start,p,inputs(.04));
        starter.step(.0005,1,true,0,1);assertEquals(0,start.combustionTorque);
        assertEquals((.0005*100/.3)/(1+.0005*(.02+starter.driveDamping())/.3)-(.0005*10/.3)/(1+.0005*(.02+starter.driveDamping())/.3),start.angularVelocity,1e-12);
    }

    @Test void domainRecoveryCutResetReleaseAndRejectedStepAreExplicit() {
        var s=state(3000,true);var d=new ProjectSuperchargerPreparedDriver(s,params(1,.3),inputs(.04));
        for(int i=0;i<400;i++){s.angularVelocity=3000*C;d.step(.0005,1,false,0,1);}
        double before=d.pressurePSI();s.angularVelocity=7000*C;d.step(.0005,1,false,0,1);
        assertEquals(ProjectSuperchargerPreparedDriver.combustionGain(before),d.lastCombustionGain());
        assertEquals(before+.125,d.pressurePSI(),1e-10,"forward overspeed holds the curve endpoint instead of venting");
        assertFalse(d.diagnostic().isEmpty());s.angularVelocity=3000*C;
        d.step(.0005,1,false,0,0);assertEquals(0,s.combustionTorque);assertTrue(d.diagnostic().isEmpty());
        double omega=s.angularVelocity,q=d.pressurePSI();long count=d.advancedSteps();
        assertThrows(IllegalArgumentException.class,()->d.step(.0005,Double.NaN,false,0,1));
        assertEquals(omega,s.angularVelocity);assertEquals(q,d.pressurePSI());assertEquals(count,d.advancedSteps());
        s.angularVelocity=-100;d.step(.0005,1,false,0,1);assertEquals(1,d.lastCombustionGain());
        assertTrue(d.lastDriveTorque()*s.angularVelocity>=0);
        d.reset();assertEquals(0,d.pressurePSI());assertEquals(0,d.advancedSteps());
        d.clear();assertThrows(IllegalStateException.class,()->d.step(.0005,1,false,0,1));
    }

    private record Summary(double rpm,double q,double rpmRange,double qRange,boolean started,boolean limited,boolean stopped,boolean restarted) {}
    private static final List<String> MANIFEST=new ArrayList<>();

    private Summary trajectory(String name,double scale,double inertia,double loss,double dt,boolean sc,boolean life) throws Exception {
        var p=params(scale,inertia);var s=state(life?0:3000,!life);
        var d=sc?new ProjectSuperchargerPreparedDriver(s,p,inputs(loss)):null;
        double seconds=life?25:20,tailRpm=0,tailQ=0,weight=0,minRpm=Double.POSITIVE_INFINITY,maxRpm=0,minQ=Double.POSITIVE_INFINITY,maxQ=0;
        int steps=(int)Math.round(seconds/dt),stride=(int)Math.round(.01/dt),rows=0;
        boolean started=false,limited=false,stopped=false,restarted=false;
        Path csv=outputDirectory().resolve(name+".csv");
        try(var w=Files.newBufferedWriter(csv,StandardOpenOption.CREATE_NEW)) {
            w.write("time,rpm,pressure,combustion,gain,dragTorque,running,limiter\n");
            for(int i=0;i<steps;i++) {
                double t=i*dt,u=1,load=1.5*scale*Math.max(s.angularVelocity,0),factor=1;
                boolean starter=false;
                if(life) {
                    if(i==(int)Math.round(14/dt))s.running=false;
                    if(t<1 || (t>=18 && t<19)){u=0;load=0;starter=true;}
                    else if(t<7 || t>=19)u=1;
                    else if(t<10){u=1;load=0;}
                    else {u=0;if(t<14 && t>=12)factor=0;if(t>=14)load=2*Math.max(s.angularVelocity,0);}
                }
                double oldQ=sc?d.pressurePSI():0;
                if(sc)d.step(dt,u,starter,load,factor);else NaturallyAspiratedEngineSolver.step(s,p,dt,u,starter,load,factor);
                double q=sc?d.pressurePSI():0,gain=sc?d.lastCombustionGain():1,drag=sc?d.lastDriveTorque():0;
                double rpm=s.angularVelocity/C,end=(i+1)*dt;
                assertTrue(Double.isFinite(rpm)&&Double.isFinite(q)&&Double.isFinite(s.combustionTorque));
                assertTrue(q>=0);assertTrue(Math.abs(q-oldQ)<=250*dt+1e-10);assertTrue(drag*s.angularVelocity>=0);
                if(life && t>=12 && t<18)assertEquals(0,s.combustionTorque);
                started|=t<1 && s.running;limited|=s.limiterActive;stopped|=t>=17 && t<18 && s.angularVelocity==0;
                restarted|=t>=19 && s.running;
                if(end>seconds-2+1e-9){weight+=dt;tailRpm+=rpm*dt;tailQ+=q*dt;minRpm=Math.min(minRpm,rpm);maxRpm=Math.max(maxRpm,rpm);minQ=Math.min(minQ,q);maxQ=Math.max(maxQ,q);}
                if((i+1)%stride==0) {rows++;w.write(String.format(Locale.ROOT,"%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%d%n",end,rpm,q,s.combustionTorque,gain,drag,s.running?1:0,s.limiterActive?1:0));}
            }
        }
        String hash=HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(Files.readAllBytes(csv)));
        MANIFEST.add(String.format(Locale.ROOT,"{\"name\":\"%s\",\"scale\":%.17g,\"inertia\":%.17g,\"rawLoss\":%.17g,\"dt\":%.17g,\"seconds\":%.17g,\"sc\":%s,\"protocol\":\"%s\",\"csv\":\"%s.csv\",\"rows\":%d,\"sha256\":\"%s\"}",name,scale,inertia,loss,dt,seconds,sc,life?"lifecycle":"loaded",name,rows,hash));
        return new Summary(tailRpm/weight,tailQ/weight,maxRpm-minRpm,maxQ-minQ,started,limited,stopped,restarted);
    }

    @Test void boundedFreeEngineExperimentsAndPortableRawEvidence() throws Exception {
        Path out=outputDirectory();MANIFEST.clear();
        try {
            double[] scales={.75,1,1.25},inertias={.2,.3,.45},losses={.02,.04,.06};
            for(int i=0;i<3;i++) {
                Summary[] boosted=new Summary[2],na=new Summary[2];
                for(int fine=0;fine<2;fine++) {
                    double dt=fine==0?.0005:.00025;String suffix=fine==0?"coarse":"fine";
                    boosted[fine]=trajectory("load_"+i+"_sc_"+suffix,scales[i],inertias[i],losses[i],dt,true,false);
                    na[fine]=trajectory("load_"+i+"_na_"+suffix,scales[i],inertias[i],losses[i],dt,false,false);
                    assertTrue(boosted[fine].rpm>=1.05*na[fine].rpm);
                    assertTrue(boosted[fine].rpmRange<=60);assertTrue(boosted[fine].qRange<=.2);
                }
                assertEquals(boosted[0].rpm,boosted[1].rpm,60);assertEquals(boosted[0].q,boosted[1].q,.2);
            }
            for(int fine=0;fine<2;fine++) {
                var s=trajectory("lifecycle_"+(fine==0?"coarse":"fine"),1,.3,.04,fine==0?.0005:.00025,true,true);
                assertTrue(s.started&&s.limited&&s.stopped&&s.restarted,s.toString());
            }
        } finally {
            Files.writeString(out.resolve("manifest.json"),"{\"traces\":["+String.join(",",MANIFEST)+"]}\n",StandardOpenOption.CREATE_NEW);
        }
    }
}
