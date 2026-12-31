// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.StringJoiner;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic end-to-end observation seam checks over existing project-owned device graphs. */
class TurboObservationRuntimeTest {
    private static final float DT=.0005f;
    private static final double PI=Math.PI;
    private record Branch(String id,List<Device> devices,boolean dct) {}
    private record Pair(SoftBodyVehicle plain,SoftBodyVehicle observed) {}

    private static List<Device> axleLsdDevices() {
        var rows=new ArrayList<Device>();
        rows.add(new Device("combustionEngine","engine","dummy",0,Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100)));
        rows.add(new Device("frictionClutch","clutch","engine",1,Map.of("clutchTorque",200)));
        rows.add(new Device("manualGearbox","box","clutch",1,Map.of("gearRatios",List.of(-2,0,2))));
        rows.add(new Device("differential","diff","box",1,Map.of("diffType","lsd","gearRatio",3,"lsdPreload",20,"lsdLockCoef",.2)));
        rows.add(new Device("shaft","left","diff",1,Map.of("connectedWheel","W0","gearRatio",1)));
        rows.add(new Device("shaft","right","diff",2,Map.of("connectedWheel","W1","gearRatio",1)));
        return rows;
    }
    private static List<Device> ordinaryOpenDevices() {
        return List.of(
                new Device("combustionEngine","engine","dummy",0,Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100)),
                new Device("frictionClutch","clutch","engine",1,Map.of("clutchTorque",200)),
                new Device("manualGearbox","box","clutch",1,Map.of("gearRatios",List.of(-2,0,2))),
                new Device("differential","diff","box",1,Map.of("diffType","open","gearRatio",3)),
                new Device("shaft","left","diff",1,Map.of("connectedWheel","W0","gearRatio",1)),
                new Device("shaft","right","diff",2,Map.of("connectedWheel","W1","gearRatio",1)));
    }
    private static List<Device> hydraulicDevices() {
        var rows=new ArrayList<>(CenterPowertrainTest.devices(Map.of("diffType","open"),false,1,1));
        rows.set(1,new Device("torqueConverter","clutch","engine",1,OtherTransmissionPowertrainTest.FLUID));
        rows.set(2,new Device("automaticGearbox","box","clutch",1,OtherTransmissionPowertrainTest.DIRECTIONS));return rows;
    }
    private static List<Branch> branches() {
        return List.of(
                new Branch("ordinary-open",ordinaryOpenDevices(),false),
                new Branch("axle-lsd",axleLsdDevices(),false),
                new Branch("axle-center",CenterPowertrainTest.devices(CenterPowertrainTest.parameters(15,50,1.8,.5),false,1,1),false),
                new Branch("dct-ordinary",DualClutchPowertrainTest.rows(false,false),true),
                new Branch("hydraulic",hydraulicDevices(),false));
    }
    private static Map<String,Object> turbo(boolean malformed) {
        var t=new LinkedHashMap<String,Object>();t.put("inertia",malformed?-1.1:1.1);t.put("frictionCoef",15.5);t.put("backPressureCoef",2e-6);t.put("maxExhaustPower",5000);
        t.put("pressurePSI",List.of(List.of(0,-3.5),List.of(24000,-1.5),List.of(60000,22),List.of(90000,30),List.of(150000,34),List.of(200000,39),List.of(250000,45)));
        t.put("engineDef",List.of(List.of(0,0,.1),List.of(3000,1,1),List.of(6000,1,1)));
        t.put("wastegateStart",List.of(10.3,20)); // Missing limit uses the existing project default.
        return t;
    }
    private static List<Map<String,Object>> selectedParts(List<Device> devices,boolean withTurbo,boolean malformed) {
        List<Object> table=new ArrayList<>();table.add(List.of("type","name","inputName","inputIndex"));
        Map<String,Object> root=new LinkedHashMap<>();
        for(Device d:devices){table.add(List.of(d.type(),d.name(),d.inputName(),d.inputIndex()));Map<String,Object> named=new LinkedHashMap<>(d.parameters());if(d.name().equals("engine")&&withTurbo)named.put("turbocharger","turbocharger");root.put(d.name(),named);}
        root.put("powertrain",table);if(withTurbo)root.put("turbocharger",turbo(malformed));return List.of(root);
    }
    private static SoftBodyVehicle build(List<Device> devices,boolean withTurbo,boolean malformed) {
        SoftBodyVehicle v=SplitPowertrainRuntimeTest.body();me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,selectedParts(devices,withTurbo,malformed),Map.of());v.powertrain.finalizeSetup();
        v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.MECHANICAL,false);
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());return v;
    }
    private static Pair pair(List<Device> devices) {return new Pair(build(devices,false,false),build(devices,true,false));}
    private static void assertBranchKind(Branch branch,SoftBodyVehicle v) {
        var build=BaselinePowertrainCompiler.compile(branch.devices(),v.wheels);
        assertEquals(1,build.drives().size(),branch.id()+" compiler build: "+build.diagnostics());
        var drive=build.drives().getFirst();
        switch(branch.id()) {
            case "ordinary-open", "hydraulic" -> {
                assertNull(drive.lsd(),branch.id()+" must not use LSD");
                assertNull(drive.center(),branch.id()+" must not use center differential");
                assertNull(drive.split(),branch.id()+" must not use split shaft");
            }
            case "dct-ordinary" -> assertEquals("dctGearbox",drive.gearbox().type(),"fixture must compile as a DCT");
            case "axle-lsd" -> { assertNotNull(drive.lsd(),"LSD branch is actually selected"); assertNull(drive.center()); assertNull(drive.split()); }
            case "axle-center" -> { assertNull(drive.lsd()); assertNotNull(drive.center(),"center branch is actually selected"); assertNull(drive.split()); }
            default -> fail("unclassified branch: "+branch.id());
        }
    }
    private static void initialEngine(SoftBodyVehicle v) {var e=v.powertrain.engineState(0);e.angularVelocity=1500*PI/30;e.combustionTorque=0;e.actualThrottle=0;e.running=true;e.limiterActive=false;}
    private static void selectForwardTwo(SoftBodyVehicle v) {v.powertrain.selectGear(0,2);}
    private static void clearForces(SoftBodyVehicle v) {SplitPowertrainRuntimeTest.clearForces(v);}
    private static long bits(double x){return Double.doubleToRawLongBits(x);}
    private static void assertEngineEqual(SoftBodyVehicle a,SoftBodyVehicle b,String label) {
        var x=a.powertrain.engineState(0);var y=b.powertrain.engineState(0);
        assertEquals(bits(x.angularVelocity),bits(y.angularVelocity),label+" engine omega");
        assertEquals(bits(x.combustionTorque),bits(y.combustionTorque),label+" combustion torque");
        assertEquals(bits(x.actualThrottle),bits(y.actualThrottle),label+" actual throttle");
        assertEquals(x.running,y.running,label+" running");assertEquals(x.limiterActive,y.limiterActive,label+" limiter");
    }
    private static void assertForcesEqual(SoftBodyVehicle a,SoftBodyVehicle b,String label) {
        for(int i=0;i<a.nodes.count;i++) {
            assertEquals(Float.floatToRawIntBits(a.nodes.forceX[i]),Float.floatToRawIntBits(b.nodes.forceX[i]),label+" forceX node="+i);
            assertEquals(Float.floatToRawIntBits(a.nodes.forceY[i]),Float.floatToRawIntBits(b.nodes.forceY[i]),label+" forceY node="+i);
            assertEquals(Float.floatToRawIntBits(a.nodes.forceZ[i]),Float.floatToRawIntBits(b.nodes.forceZ[i]),label+" forceZ node="+i);
        }
    }
    private static void assertHubsEqual(SoftBodyVehicle a,SoftBodyVehicle b,String label) {
        assertEquals(a.wheels.count,b.wheels.count);
        for(int w=0;w<a.wheels.count;w++)assertEquals(Float.floatToRawIntBits(a.wheels.getAngularVelocity(w)),Float.floatToRawIntBits(b.wheels.getAngularVelocity(w)),label+" hub="+w);
    }
    private static void assertDynamicsEqual(SoftBodyVehicle a,SoftBodyVehicle b,String label) {
        assertEngineEqual(a,b,label);assertForcesEqual(a,b,label);assertHubsEqual(a,b,label);
        assertEquals(bits(a.powertrain.transmittedTorque(0)),bits(b.powertrain.transmittedTorque(0)),label+" transmitted torque");
        assertEquals(Float.floatToRawIntBits(a.powertrain.debugActiveRatio()),Float.floatToRawIntBits(b.powertrain.debugActiveRatio()),label+" active ratio");
    }
    private static void integrateBoth(Pair p) {LsdPowertrainRuntimeTest.integrate(p.plain,DT);LsdPowertrainRuntimeTest.integrate(p.observed,DT);assertHubsEqual(p.plain,p.observed,"post integration");for(int i=0;i<p.plain.nodes.count;i++){assertEquals(Float.floatToRawIntBits(p.plain.nodes.velX[i]),Float.floatToRawIntBits(p.observed.nodes.velX[i]),"post integration node velX="+i);assertEquals(Float.floatToRawIntBits(p.plain.nodes.velY[i]),Float.floatToRawIntBits(p.observed.nodes.velY[i]),"post integration node velY="+i);assertEquals(Float.floatToRawIntBits(p.plain.nodes.velZ[i]),Float.floatToRawIntBits(p.observed.nodes.velZ[i]),"post integration node velZ="+i);}}
    private static String csvRow(long frame,double time,SoftBodyVehicle v) {
        StringJoiner j=new StringJoiner(",");var e=v.powertrain.engineState(0);double[] values={frame,time,v.powertrain.turboObservedSteps(0),v.powertrain.turboObservedAngularVelocity(0),v.powertrain.turboObservedPower(0),e.angularVelocity,e.combustionTorque,v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(1),v.wheels.getAngularVelocity(2),v.wheels.getAngularVelocity(3),v.powertrain.transmittedTorque(0),v.powertrain.debugActiveRatio()};for(double x:values)j.add(Double.toString(x));return j+"\n";
    }
    private static BufferedWriter evidenceWriter(String branch)throws IOException {
        String root=System.getProperty("tawami.turboEvidenceDir");if(root==null||root.isBlank()||!branch.equals("ordinary-open"))return null;
        Path dir=Path.of(root).toAbsolutePath();Files.createDirectories(dir);Path file=dir.resolve("manual.csv");BufferedWriter w=Files.newBufferedWriter(file,StandardCharsets.UTF_8,StandardOpenOption.CREATE_NEW,StandardOpenOption.WRITE);
        w.write("frame,time_s,observed_steps,observed_omega_rad_s,observed_power_w,engine_omega_rad_s,combustion_torque_nm,hub0_omega_rad_s,hub1_omega_rad_s,hub2_omega_rad_s,hub3_omega_rad_s,transmitted_torque_nm,active_ratio\n");return w;
    }
    private static void configurePair(Pair p,boolean dct) {
        for(SoftBodyVehicle v:List.of(p.plain,p.observed)){initialEngine(v);selectForwardTwo(v);v.powertrain.setControls(.7f,0);v.powertrain.setEngineTorqueFactor(0,1);}
    }
    private static void runPairedBranch(Branch branch)throws Exception {
        Pair p=pair(branch.devices());assertBranchKind(branch,p.plain);assertBranchKind(branch,p.observed);configurePair(p,branch.dct());assertFalse(p.plain.powertrain.turboObservationActive(0));assertTrue(p.observed.powertrain.turboObservationActive(0),branch.id()+" admission: "+p.observed.powertrain.turboObservationDiagnostic(0));
        if(branch.id().equals("dct-ordinary")){assertTrue(p.plain.powertrain.hasDualClutch(0));assertTrue(p.observed.powertrain.hasDualClutch(0));}
        if(branch.id().equals("hydraulic")){assertTrue(p.plain.powertrain.hasConverter(0));assertTrue(p.observed.powertrain.hasConverter(0));}
        BufferedWriter evidence=evidenceWriter(branch.id());try {
            if(evidence!=null)evidence.write(csvRow(0,0,p.observed));
            for(int frame=0;frame<200;frame++) {
                float throttle=frame<100?.7f:.2f;double factor=frame<100?1:.3;
                for(SoftBodyVehicle v:List.of(p.plain,p.observed)){clearForces(v);v.powertrain.setControls(throttle,0);v.powertrain.setEngineTorqueFactor(0,factor);}
                double beginOmega=p.observed.powertrain.engineState(0).angularVelocity;
                p.plain.powertrain.solve(DT);p.observed.powertrain.solve(DT);
                String at=branch.id()+" frame="+frame;assertDynamicsEqual(p.plain,p.observed,at);
                assertTrue(p.observed.powertrain.turboObservationActive(0),at+" observer remains active: "+p.observed.powertrain.turboObservationDiagnostic(0));
                assertEquals(frame+1,p.observed.powertrain.turboObservedSteps(0),at+" one observer step per owner call");
                double expectedPower=p.observed.powertrain.engineCombustionTorque(0)*Math.max(beginOmega,0);
                assertEquals(bits(expectedPower),bits(p.observed.powertrain.turboObservedPower(0)),at+" held beginning combustion power");
                assertTrue(Double.isFinite(p.observed.powertrain.turboObservedAngularVelocity(0))&&p.observed.powertrain.turboObservedAngularVelocity(0)>=0,at+" finite observer axis");
                double target=p.observed.powertrain.turboObservedPressureTargetPSI(0);
                assertTrue(Double.isFinite(target)&&target>=0&&target<=45,at+" diagnostic target domain");
                double signedQ=p.observed.powertrain.turboObservedSignedCurvePSI(0);
                assertTrue(Double.isFinite(signedQ)&&signedQ>=-3.5&&signedQ<=45,at+" raw signed Q curve domain");
                assertEquals(Float.floatToRawIntBits((float)target),Float.floatToRawIntBits(p.observed.powertrain.debugTurboPressureTargetPSI()),at+" published target");
                assertEquals(Float.floatToRawIntBits((float)signedQ),Float.floatToRawIntBits(p.observed.powertrain.debugTurboSignedCurvePSI()),at+" published signed Q curve");
                assertTrue(p.observed.powertrain.debugTurboActive(),at+" published observer active");
                assertFalse(p.plain.powertrain.debugTurboActive(),at+" NA-only has no active turbo");
                assertEquals(0,p.plain.powertrain.turboObservedPressureTargetPSI(0),at+" NA-only has no pressure target");
                assertEquals(0,p.plain.powertrain.turboObservedSignedCurvePSI(0),at+" NA-only has no signed Q curve");
                assertEquals(Float.floatToRawIntBits((float)p.observed.powertrain.turboObservedAngularVelocity(0)),Float.floatToRawIntBits(p.observed.powertrain.debugTurboAngularVelocity()),at+" published observer axis");
                integrateBoth(p);
                if(evidence!=null)evidence.write(csvRow(frame+1,(frame+1)*(double)DT,p.observed));
            }
        } finally {if(evidence!=null)evidence.close();}
        assertEquals(200,p.observed.powertrain.turboObservedSteps(0));assertTrue(p.observed.powertrain.turboObservedPower(0)>0);
    }

    @Test void observationMatchesOrdinaryNAAndHubForcesAcrossFiveDeviceGraphs()throws Exception {
        int pairedFrames=0;for(Branch branch:branches()){runPairedBranch(branch);pairedFrames+=400;}
        assertTrue(pairedFrames<=5000,"bounded paired owner frames");
    }
    @Test void malformedAdmissionLeavesOrdinaryNAAndForcesUnchanged() {
        List<Device> devices=ordinaryOpenDevices();SoftBodyVehicle plain=build(devices,false,false),bad=build(devices,true,true);
        assertFalse(bad.powertrain.turboObservationActive(0));assertFalse(bad.powertrain.debugTurboActive());assertTrue(bad.powertrain.turboObservationDiagnostic(0).contains("INVALID_INPUT"));
        assertEquals(0,bad.powertrain.debugTurboPressureTargetPSI());
        assertEquals(0,bad.powertrain.debugTurboSignedCurvePSI());
        for(SoftBodyVehicle v:List.of(plain,bad)){initialEngine(v);selectForwardTwo(v);v.powertrain.setControls(.7f,0);clearForces(v);}
        plain.powertrain.solve(DT);bad.powertrain.solve(DT);assertDynamicsEqual(plain,bad,"malformed admission fallback");assertEquals(0,bad.powertrain.turboObservedSteps(0));
    }
    private static void assertFallbackPair(SoftBodyVehicle plain,SoftBodyVehicle observed,float dt,double rpm,boolean externalDct,String label) {
        initialEngine(plain);initialEngine(observed);if(rpm!=1500){plain.powertrain.engineState(0).angularVelocity=observed.powertrain.engineState(0).angularVelocity=rpm*PI/30;}
        if(externalDct){plain.powertrain.setDualClutchChannel(0,0,2,.6);plain.powertrain.setDualClutchChannel(0,1,3,.4);observed.powertrain.setDualClutchChannel(0,0,2,.6);observed.powertrain.setDualClutchChannel(0,1,3,.4);}else{selectForwardTwo(plain);selectForwardTwo(observed);}
        for(SoftBodyVehicle v:List.of(plain,observed)){v.powertrain.setControls(.7f,0);clearForces(v);}
        plain.powertrain.solve(dt);observed.powertrain.solve(dt);assertDynamicsEqual(plain,observed,label);
        assertFalse(observed.powertrain.turboObservationActive(0),label+" disables only the observer");assertFalse(observed.powertrain.debugTurboActive(),label+" published observer inactive");assertEquals(1,observed.powertrain.turboObservedSteps(0),label+" consumes one NA owner step");
        assertEquals(0,observed.powertrain.turboObservedPressureTargetPSI(0),label+" disabled target defaults to zero");
        assertEquals(0,observed.powertrain.turboObservedSignedCurvePSI(0),label+" disabled signed Q defaults to zero");
        assertEquals(0,observed.powertrain.debugTurboPressureTargetPSI(),label+" published disabled target defaults to zero");
        assertEquals(0,observed.powertrain.debugTurboSignedCurvePSI(),label+" published disabled signed Q defaults to zero");
    }
    @Test void unsupportedOwnerDurationAndExternalDctDisableOnlyObserver() {
        List<Device> open=ordinaryOpenDevices();Pair duration=pair(open);assertFallbackPair(duration.plain,duration.observed,.001f,1500,false,"oversize owner dt");
        Pair dct=pair(DualClutchPowertrainTest.rows(false,false));assertFallbackPair(dct.plain,dct.observed,DT,1500,true,"externally controlled DCT");
    }
    @Test void stalledReverseJitterCoastsAndRestartResumesWithoutReset() {
        var devices=new ArrayList<>(ordinaryOpenDevices());
        devices.set(0,new Device("combustionEngine","engine","dummy",0,Map.of(
                "inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100,
                "friction",0,"dynamicFriction",0,"starterTorque",1000,"starterMaxRPM",1000,"crankingRPM",200)));
        Pair p=pair(devices);
        for(var v:List.of(p.plain,p.observed)){initialEngine(v);selectForwardTwo(v);v.powertrain.setControls(1,1);v.powertrain.solve(DT);}
        double warm=p.observed.powertrain.turboObservedAngularVelocity(0);
        assertTrue(warm>0);
        // One explicit stall injection into both owners; all subsequent RPM comes from NA.
        for(var v:List.of(p.plain,p.observed)){v.powertrain.engineState(0).angularVelocity=-.01;v.powertrain.engineState(0).running=false;}
        boolean resumed=false;
        for(int frame=0;frame<640;frame++) {
            boolean starter=frame>=40;
            for(var v:List.of(p.plain,p.observed)){clearForces(v);v.powertrain.setControls(starter?1:0,1,starter);}
            p.plain.powertrain.solve(DT);p.observed.powertrain.solve(DT);
            assertDynamicsEqual(p.plain,p.observed,"stall/restart frame="+frame);
            assertTrue(p.observed.powertrain.turboObservationActive(0),p.observed.powertrain.turboObservationDiagnostic(0));
            assertEquals(frame+2,p.observed.powertrain.turboObservedSteps(0));
            if(frame<40)assertEquals(0,p.observed.powertrain.turboObservedPower(0));
            if(frame==0)assertTrue(p.observed.powertrain.turboObservedAngularVelocity(0)<warm);
            resumed|=p.observed.powertrain.turboObservedPower(0)>0;
            integrateBoth(p);
        }
        assertTrue(resumed,"combustion actually resumes, without resetting observer");
        assertTrue(p.observed.powertrain.engineState(0).running);
        assertTrue(p.observed.powertrain.turboObservedAngularVelocity(0)>0);
    }

    @Test void negativeEngineSpeedKeepsPassiveShaftLossesAndDomainGuard() {
        var inputs=me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitTurbo(selectedParts(ordinaryOpenDevices(),true,false),Map.of(),"engine").inputs();
        assertNotNull(inputs);
        var e=new NaturallyAspiratedEngineSolver.State();e.angularVelocity=-.01;
        var parameters=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,0,0,1000,1000,200,new double[]{0,6000},new double[]{100,100});
        var driver=new ProjectTurboPreparedDriver(e,parameters,inputs,new ManualGearboxSolver(new double[]{0,1}),4500);
        double c=12.102414528942916*15.5/1.1,d=28.38325440928861*2e-6/1.1;
        for(int i=0;i<40;i++) {
            driver.step(DT,0,false,0,1,0,false);
            double time=(i+1)*(double)DT;
            double exact=Math.sqrt(c/d)*Math.tan(Math.atan(4500*Math.sqrt(d/c))-Math.sqrt(c*d)*time);
            assertTrue(driver.active(),driver.diagnostic());assertEquals(-.01*30/Math.PI,driver.lastRpm(),1e-15);
            assertEquals(0,driver.lastPower());assertEquals(exact,driver.omega(),.1,"analytic passive solution");
        }
        assertEquals(40,driver.advancedSteps());assertTrue(driver.rhsEvaluations()<20000);
        e.angularVelocity=-7000*Math.PI/30;
        driver.step(DT,0,false,0,1,0,false);
        assertTrue(driver.active(),"finite speed-magnitude excursion coasts without extending the E curve");
        assertTrue(driver.diagnostic().contains("coasting"));assertEquals(0,driver.lastPower());
        var raw=inputs.newSolver(3500);
        assertEquals(6000,raw.maxEngineInputRPM());
        assertTrue(Double.isFinite(raw.supply(raw.maxEngineInputRPM(),1)));
        assertEquals(0,raw.supply(Math.nextUp(raw.maxEngineInputRPM()),1));
        assertDoesNotThrow(()->raw.step(.00025,7000,0));
    }

    @Test void overspeedCoastsAndRecoversInRuntimeWithoutChangingMechanicalOutputs() {
        for(var devices:List.of(ordinaryOpenDevices(),DualClutchPowertrainTest.rows(false,false)))for(int mode:new int[]{0,1}) {
            var p=pair(devices);long frame=0;
            for(var v:List.of(p.plain,p.observed)) {
                selectForwardTwo(v);v.electrics.set(ElectricSignals.THROTTLE_INPUT,1);v.electrics.set(ElectricSignals.CLUTCH_INPUT,1);
                v.powertrain.setTurboReferenceMode(mode==1?ProjectTurboPreparedDriver.SupplyMode.REQUEST:ProjectTurboPreparedDriver.SupplyMode.MECHANICAL,false);
            }
            for(int phase=0;phase<3;phase++) {
                for(var v:List.of(p.plain,p.observed)) {
                    v.powertrain.engineState(0).angularVelocity=(phase==1?10000:3000)*Math.PI/30;
                    v.powertrain.engineState(0).running=true;
                }
                int count=phase==1?20:5;
                for(int step=0;step<count;step++,frame++) {
                    for(var v:List.of(p.plain,p.observed))clearForces(v);
                    double before=p.observed.powertrain.turboObservedAngularVelocity(0);
                    p.plain.powertrain.solve(DT,p.plain.electrics.snapshot());p.observed.powertrain.solve(DT,p.observed.electrics.snapshot());
                    assertDynamicsEqual(p.plain,p.observed,"overspeed phase="+phase+" mode="+mode);
                    assertTrue(p.observed.powertrain.turboObservationActive(0),p.observed.powertrain.turboObservationDiagnostic(0));
                    assertEquals(frame+1,p.observed.powertrain.turboObservedSteps(0));
                    assertTrue(Float.isFinite(p.observed.powertrain.debugTurboSignedCurvePSI()));
                    if(phase==1) {
                        assertTrue(p.observed.powertrain.turboObservedAngularVelocity(0)<before,"live observer coasts instead of freezing");
                        assertEquals(0,p.observed.powertrain.turboObservedPower(0));
                        assertTrue(p.observed.powertrain.debugTurboObservation().contains("coasting"),"active coast diagnostic is published");
                    } else {
                        assertTrue(p.observed.powertrain.turboObservedPower(0)>0,"valid-domain supply resumes without reset");
                        assertFalse(p.observed.powertrain.debugTurboObservation().contains("coasting"));
                    }
                    integrateBoth(p);
                }
            }
        }
    }

    @Test void authoredSoftModeIsAutomaticallyAppliedAndPublishedWithoutNewVehicleFields() {
        var devices=new ArrayList<>(ordinaryOpenDevices());
        devices.set(0,new Device("combustionEngine","engine","dummy",0,Map.of(
                "inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100,"revLimiterType","soft")));
        var v=build(devices,true,false);initialEngine(v);selectForwardTwo(v);
        v.powertrain.engineState(0).angularVelocity=5950*Math.PI/30;
        v.powertrain.setControls(1,1);v.powertrain.solve(DT);
        assertEquals("SOFT",v.powertrain.debugEngineLimiterType());
        assertEquals(1-50.0/180,v.powertrain.engineState(0).limiterCutFraction,1e-12);
        assertEquals((float)v.powertrain.engineState(0).limiterCutFraction,v.powertrain.debugEngineLimiterCutFraction());
        assertTrue(v.powertrain.debugEngineLimiting());assertEquals(1,v.powertrain.debugActualThrottle());
        assertTrue(v.powertrain.turboObservedPower(0)>0,"partial limiting retains some combustion");
        v.electrics.set(ElectricSignals.THROTTLE_INPUT,1);v.electrics.set(ElectricSignals.CLUTCH_INPUT,1);
        v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals("SOFT",v.powertrain.debugEngineLimiterType());
        assertTrue(v.powertrain.debugEngineLimiterCutFraction()>0&&v.powertrain.debugEngineLimiterCutFraction()<1);
        assertEquals(2,v.powertrain.turboObservedSteps(0));assertTrue(v.powertrain.turboObservedAngularVelocity(0)>0);
        v.powertrain.reset();assertEquals(0,v.powertrain.debugEngineLimiterCutFraction());assertEquals("SOFT",v.powertrain.debugEngineLimiterType());
        v.powertrain.clear();assertEquals(0,v.powertrain.debugEngineLimiterCutFraction());assertEquals("HARD",v.powertrain.debugEngineLimiterType());
        devices.set(0,new Device("combustionEngine","engine","dummy",0,Map.of(
                "inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100,"revLimiterType","unknown-test-mode")));
        var fallback=build(devices,true,false);initialEngine(fallback);fallback.powertrain.solve(DT);
        assertEquals("HARD",fallback.powertrain.debugEngineLimiterType());
        assertTrue(fallback.powertrain.configurationDiagnostics().stream().anyMatch(s->s.contains("unsupported revLimiterType")));
    }

    @Test void unsupportedTimeBasedModeFallsBackToHardCutAtRedline() {
        var devices=new ArrayList<>(ordinaryOpenDevices());
        devices.set(0,new Device("combustionEngine","engine","dummy",0,Map.of(
                "inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100,"revLimiterType","timeBased")));
        var v=build(devices,true,false);initialEngine(v);selectForwardTwo(v);
        v.powertrain.engineState(0).angularVelocity=5950*Math.PI/30;
        v.electrics.set(ElectricSignals.THROTTLE_INPUT,1);v.electrics.set(ElectricSignals.CLUTCH_INPUT,1);
        v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals("HARD",v.powertrain.debugEngineLimiterType());assertEquals(0,v.powertrain.debugEngineLimiterCutFraction());

        v.powertrain.engineState(0).angularVelocity=6100*Math.PI/30;
        v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals(1,v.powertrain.debugEngineLimiterCutFraction());
        assertEquals(0,v.powertrain.engineCombustionTorque(0));
        assertEquals(2,v.powertrain.turboObservedSteps(0));

        v.electrics.resetValues();v.powertrain.reset();v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals("HARD",v.powertrain.debugEngineLimiterType());assertEquals(0,v.powertrain.debugEngineLimiterCutFraction());
        assertTrue(v.powertrain.configurationDiagnostics().stream().anyMatch(s->s.contains("revLimiterType='timeBased'")));
    }

    @Test void requestSupplyReferenceModeSwitchesWithoutResetAcrossAllFiveBranches() {
        for(Branch original:branches()) {
            var devices=new ArrayList<Device>();
            for(var d:original.devices()) {
                if(d.type().equals("combustionEngine")) {
                    var params=new LinkedHashMap<>(d.parameters());params.put("maxRPM",5000);
                    devices.add(new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),params));
                } else devices.add(d);
            }
            var branch=new Branch(original.id(),devices,original.dct());var p=pair(devices);
            assertBranchKind(branch,p.observed);assertBranchKind(branch,p.plain);
            for(var v:List.of(p.plain,p.observed)) {
                v.powertrain.engineState(0).angularVelocity=5400*Math.PI/30;v.powertrain.engineState(0).running=true;selectForwardTwo(v);
                v.electrics.set(ElectricSignals.THROTTLE_INPUT,1);v.electrics.set(ElectricSignals.CLUTCH_INPUT,1);
            }
            for(int frame=0;frame<3;frame++) {
                for(var v:List.of(p.plain,p.observed))clearForces(v);
                if(frame==1)p.observed.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,false);
                if(frame==2)p.observed.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.MECHANICAL,false);
                double before=p.observed.powertrain.turboObservedAngularVelocity(0);
                p.plain.powertrain.solve(DT,p.plain.electrics.snapshot());
                p.observed.powertrain.solve(DT,p.observed.electrics.snapshot());
                assertDynamicsEqual(p.plain,p.observed,branch.id()+" supply frame="+frame);
                assertTrue(p.observed.powertrain.turboObservationActive(0),p.observed.powertrain.turboObservationDiagnostic(0));
                assertEquals(frame+1,p.observed.powertrain.turboObservedSteps(0));
                assertEquals(frame==1?"REQUEST":"MECHANICAL",p.observed.powertrain.debugTurboSupplyMode());
                assertEquals(0,p.observed.powertrain.engineCombustionTorque(0),"fixture activates hard mechanical cutoff");
                if(frame==1) {
                    assertTrue(p.observed.powertrain.turboObservedPower(0)>0,branch.id()+" request retains drive under mechanical cut");
                    assertTrue(p.observed.powertrain.turboObservedAngularVelocity(0)>before);
                } else {
                    assertEquals(0,p.observed.powertrain.turboObservedPower(0));
                    if(frame==2)assertTrue(p.observed.powertrain.turboObservedAngularVelocity(0)>0,"switch coasts existing shaft instead of resetting");
                }
                integrateBoth(p);
            }
        }
    }

    @Test void referenceModeCutDisableAndResetRestoreDefaultBehavior() {
        var v=build(ordinaryOpenDevices(),true,false);initialEngine(v);
        v.electrics.set(ElectricSignals.THROTTLE_INPUT,1);v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,false);
        v.powertrain.setEngineTorqueFactor(0,0);v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());assertEquals(0,v.powertrain.turboObservedPower(0));
        v.powertrain.solve(.001f,v.electrics.snapshot());
        assertFalse(v.powertrain.turboObservationActive(0));assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());
        v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.MECHANICAL,false);v.powertrain.solve(DT,v.electrics.snapshot());
        assertFalse(v.powertrain.turboObservationActive(0),"mode switch does not reactivate disabled observer");
        v.electrics.resetValues();v.powertrain.reset(); // Same ordering as whole-vehicle reset.
        assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());assertEquals("ON",v.powertrain.debugTurboTorqueMode());assertEquals(0,v.powertrain.turboObservedAngularVelocity(0));
        assertTrue(v.powertrain.turboObservationActive(0));v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());
        v.powertrain.clear();assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());assertEquals("NA FALLBACK",v.powertrain.debugTurboTorqueMode());assertEquals(0,v.powertrain.driveCount());
        var plain=build(ordinaryOpenDevices(),false,false);initialEngine(plain);
        plain.electrics.set(ElectricSignals.THROTTLE_INPUT,1);
        plain.powertrain.reset();plain.powertrain.solve(DT,plain.electrics.snapshot());assertEquals("REQUEST",plain.powertrain.debugTurboSupplyMode());
        assertFalse(plain.powertrain.turboObservationActive(0));assertFalse(plain.powertrain.debugTurboActive());assertEquals(0,plain.powertrain.turboObservedSignedCurvePSI(0));
    }

    @Test void resetClearRebuildAndLegacyAddSpecsHaveNoObserverLeakage() {
        List<Device> devices=ordinaryOpenDevices();SoftBodyVehicle v=build(devices,true,false);
        assertEquals(-3.5f,v.powertrain.debugTurboSignedCurvePSI(),0,"initial publication uses zero-axis raw Q");
        initialEngine(v);selectForwardTwo(v);v.powertrain.setControls(.7f,0);v.powertrain.solve(DT);
        assertEquals(1,v.powertrain.turboObservedSteps(0));assertTrue(v.powertrain.turboObservedAngularVelocity(0)>0);v.powertrain.reset();
        assertTrue(v.powertrain.turboObservationActive(0));assertEquals(1,v.powertrain.turboObservedSteps(0));assertEquals(0,v.powertrain.turboObservedAngularVelocity(0));assertEquals(800*(PI/30),v.powertrain.engineState(0).angularVelocity,0);
        assertEquals(0,v.powertrain.debugTurboPressureTargetPSI());
        assertEquals(-3.5f,v.powertrain.debugTurboSignedCurvePSI(),0,"reset publishes raw Q at zero shaft speed");
        v.powertrain.clear();assertEquals(0,v.powertrain.driveCount());assertEquals("no turbo observer",v.powertrain.debugTurboObservation());
        assertFalse(v.powertrain.debugTurboActive());
        assertEquals(0,v.powertrain.debugTurboPressureTargetPSI());
        assertEquals(0,v.powertrain.debugTurboSignedCurvePSI());
        assertEquals(0,v.powertrain.turboObservedSignedCurvePSI(0),"empty powertrain reports zero Q curve");
        me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,selectedParts(devices,true,false),Map.of());v.powertrain.finalizeSetup();assertEquals(1,v.powertrain.driveCount());assertTrue(v.powertrain.turboObservationActive(0));assertEquals(0,v.powertrain.turboObservedSteps(0));assertEquals(0,v.powertrain.turboObservedAngularVelocity(0));
        assertEquals(-3.5f,v.powertrain.debugTurboSignedCurvePSI(),0,"rebuilt observer publishes zero-axis raw Q");
        SoftBodyVehicle legacy=SplitPowertrainRuntimeTest.body();legacy.powertrain.addSpecs(devices);legacy.powertrain.finalizeSetup();assertFalse(legacy.powertrain.turboObservationActive(0));legacy.powertrain.selectGear(0,2);legacy.powertrain.setControls(.7f,0);legacy.powertrain.solve(DT);assertEquals(0,legacy.powertrain.turboObservedSteps(0));assertEquals(0,legacy.powertrain.turboObservedAngularVelocity(0));
    }
}
