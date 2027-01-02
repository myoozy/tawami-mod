// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.*;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

/** Four real hub rotors: fluid + lockup + split + two independent finite axle locks. */
class HydraulicSplitNetworkTest {
    private static final float DT=.0005f;
    static List<Device> devices(int primary,boolean mounts, double leftRatio,double rightRatio) {
        var rows=new ArrayList<>(SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",80,
                "defaultClutchRatio",.6,"primaryOutputID",primary),mounts,leftRatio,rightRatio));
        rows.set(1,new Device("torqueConverter","clutch","engine",1,OtherTransmissionPowertrainTest.FLUID));
        rows.set(2,new Device("automaticGearbox","box","clutch",1,OtherTransmissionPowertrainTest.DIRECTIONS));
        for(int i=0;i<rows.size();i++) {
            var d=rows.get(i);
            if(d.name().startsWith("axle")) {
                var p=new LinkedHashMap<>(d.parameters());p.put("diffType","activeLock");p.put("lockTorque",40);
                rows.set(i,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),p));
            }
        }
        return rows;
    }
    static SoftBodyVehicle rig(List<Device> rows) {
        var v=SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(rows);v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        return v;
    }
    static SoftBodyVehicle allocationRig() { return rig(devices(1,false,1,1)); }
    private static void speeds(SoftBodyVehicle v,double... values) {
        for(int i=0;i<4;i++)SplitPowertrainRuntimeTest.speed(v,i,values[i]);
    }
    private static double torque(SoftBodyVehicle v,int w) { return SplitPowertrainRuntimeTest.torque(v,w); }
    private static void solve(SoftBodyVehicle v) { SplitPowertrainRuntimeTest.clearForces(v);v.powertrain.solve(DT); }
    private static void locks(SoftBodyVehicle v,double first,double second) {
        v.powertrain.setDifferentialLockRatio(0,"axle0",first);
        v.powertrain.setDifferentialLockRatio(0,"axle1",second);
    }

    @Test void splitAndNamedLocksRemainIndependentAndResetToTheirOwnDefaults() {
        for(int primary:new int[]{1,2}) {
            var v=rig(devices(primary,false,1,1));var pt=v.powertrain;
            assertTrue(pt.hasConverter(0));assertTrue(pt.hasSplitClutch(0));assertEquals(2,pt.differentialLockCount(0));
            assertEquals(Set.of("axle0","axle1"),Set.of(pt.differentialLockName(0,0),pt.differentialLockName(0,1)));
            assertThrows(IllegalArgumentException.class,()->pt.setDifferentialLockRatio(0,"split",1));
            assertThrows(IllegalArgumentException.class,()->pt.differentialLockCapacity(0,"split"));
            assertThrows(IllegalArgumentException.class,()->pt.setDifferentialLockRatio(0,1));
            assertThrows(IndexOutOfBoundsException.class,()->pt.differentialLockName(0,2));
            pt.setEngineTorqueFactor(0,0);pt.engineState(0).angularVelocity=0;
            pt.setSplitClutchRatio(0,0);speeds(v,30,-10,20,-5);
            locks(v,1,0);solve(v);
            assertEquals(-40,torque(v,0),1e-4);assertEquals(40,torque(v,1),1e-4);
            assertEquals(0,torque(v,2),1e-4);assertEquals(0,torque(v,3),1e-4);
            locks(v,0,1);solve(v);
            assertEquals(0,torque(v,0),1e-4);assertEquals(0,torque(v,1),1e-4);
            assertEquals(-40,torque(v,2),1e-4);assertEquals(40,torque(v,3),1e-4);
            locks(v,0,0);pt.setSplitClutchRatio(0,2);speeds(v,100,100,0,0);solve(v);
            assertEquals(-40,torque(v,0),1e-4);assertEquals(40,torque(v,2),1e-4);
            pt.setSplitClutchRatio(0,-1);solve(v);
            for(int w=0;w<4;w++)assertEquals(0,torque(v,w),1e-4);
            locks(v,1,1);pt.reset();pt.setEngineTorqueFactor(0,0);pt.engineState(0).angularVelocity=0;solve(v);
            assertEquals(0,pt.differentialLockCapacity(0,"axle0"));assertEquals(0,pt.differentialLockCapacity(0,"axle1"));
            assertEquals(-24,torque(v,0),1e-4);assertEquals(24,torque(v,2),1e-4);
        }
    }

    @Test void releasedSplitDrivesOnlyPrimaryForEitherPortEvenWithTwoAxleChannels() {
        for(int primary:new int[]{1,2})for(int gear:new int[]{0,2}) {
            var v=rig(devices(primary,false,1,1));var pt=v.powertrain;
            pt.selectGear(0,gear);pt.setSplitClutchRatio(0,0);locks(v,1,1);
            pt.engineState(0).angularVelocity=200;pt.setEngineTorqueFactor(0,0);pt.setConverterLockup(0,.5);solve(v);
            double total=2*pt.debugActiveRatio()*pt.converterTurbineTorque(0);
            assertNotEquals(0,total);
            for(int w=0;w<4;w++)assertEquals(w/2==primary-1?total/2:0,torque(v,w),1e-3);
        }
    }

    @Test void allFiveRowsObeyTheirEndStepConstitutiveLawsAndTransposeWithSignedGearing() {
        for(int primary:new int[]{1,2})for(int gear:new int[]{0,2})for(double sign:new double[]{-1,1}) {
            var v=rig(devices(primary,false,2*sign,-1));var pt=v.powertrain;
            pt.selectGear(0,gear);pt.setEngineTorqueFactor(0,0);pt.setConverterLockup(0,.5);
            pt.setSplitClutchRatio(0,1);locks(v,1,1);pt.engineState(0).angularVelocity=200;
            speeds(v,30,5,15,-10);solve(v);
            double[] ratio={2*sign,-1},t=new double[4],end=new double[4];
            for(int w=0;w<4;w++){t[w]=torque(v,w);end[w]=v.wheels.predictDriveAngularVelocity(w,DT);}
            int p=primary-1,s=1-p;
            double lambda=(t[2*s]+t[2*s+1])/ratio[s];
            assertEquals(2*pt.debugActiveRatio()*pt.converterTurbineTorque(0)-lambda,
                    (t[2*p]+t[2*p+1])/ratio[p],2e-3);
            double splitSlip=.5*ratio[p]*(end[2*p]+end[2*p+1])-.5*ratio[s]*(end[2*s]+end[2*s+1]);
            coulomb(lambda,splitSlip,80);
            for(int b=0;b<2;b++)coulomb((t[2*b+1]-t[2*b])/2,end[2*b]-end[2*b+1],40);
            double fluid=pt.transmittedTorque(0)-pt.converterLockupTorque(0),lock=pt.converterLockupTorque(0);
            var parameters=pt.hydraulicParameters(0);
            double initialSpeed=pt.debugActiveRatio()*ratio[p]*(p==0?35:5);
            double multiplier=HydrodynamicCouplingSolver.multiplier(200,initialSpeed,parameters);
            double pumpEnd=200-DT*pt.transmittedTorque(0)/1.1;
            double turbineEnd=pt.debugActiveRatio()*ratio[p]*(end[2*p]+end[2*p+1]);
            double fluidSlip=pumpEnd-multiplier*turbineEnd;
            double conductance=parameters.conductance(200,initialSpeed,multiplier);
            assertEquals(Math.clamp(conductance*fluidSlip,
                    -parameters.fluidTorqueCapacity(),parameters.fluidTorqueCapacity()),fluid,3e-3);
            coulomb(lock,pumpEnd-turbineEnd,parameters.lockupTorqueCapacity()*.5);
            double before=HydraulicCoupledPowertrainTest.energy(v);
            // The engine has already advanced; reconstruct its beginning kinetic energy.
            before+=.5*1.1*(200*200-Math.pow(pt.engineAngularVelocity(0),2));
            LsdPowertrainRuntimeTest.integrate(v,DT);
            assertTrue(HydraulicCoupledPowertrainTest.energy(v)<=before+1e-2);
        }
    }
    private static void coulomb(double torque,double endSlip,double capacity) {
        assertTrue(Math.abs(torque)<=capacity+3e-3,"capacity: "+torque+" > "+capacity);
        assertTrue(torque*endSlip>=-3e-3,"passivity: "+torque+" slip="+endSlip);
        if(Math.abs(torque)<capacity-3e-3)assertEquals(0,endSlip,3e-5);
    }

    @Test void mountedReactionsUsePrimaryInputAndLocalSplitTransferAcrossRangeAndNegativeReduction() {
        for(int primary:new int[]{1,2}) {
            var rows=devices(primary,true,2,-1);
            rows.add(new Device("rangeBox","range","box",1,Map.of("gearRatios",List.of(1,2))));
            var up=rows.get(3);rows.set(3,new Device(up.type(),up.name(),"range",1,up.parameters()));
            var v=rig(rows);var pt=v.powertrain;pt.setEngineTorqueFactor(0,0);locks(v,1,1);
            for(int range:new int[]{0,1})for(int gear:new int[]{0,2,3}) {
                pt.setRange(0,0,range);pt.selectGear(0,gear);pt.engineState(0).angularVelocity=180;
                pt.setConverterLockup(0,.6);speeds(v,30,5,15,-10);solve(v);
                double input=2*pt.debugActiveRatio()*pt.converterTurbineTorque(0);
                assertEquals(-input/2,LsdPowertrainRuntimeTest.moment(v,52,54),.03);
                for(int b=0;b<2;b++) {
                    double branchInput=(torque(v,b*2)+torque(v,b*2+1))/(b==0?6:-5);
                    double returned=b==primary-1?input/2:0;
                    assertEquals(-branchInput+returned,LsdPowertrainRuntimeTest.moment(v,55+b*3,57+b*3),.04);
                }
                assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),.08);
            }
        }
    }

    @Test void rollingSecondaryBackdrivesEngineAndNeutralRemainsPassive() {
        var v=rig(devices(1,false,1,1));var pt=v.powertrain;
        pt.setEngineTorqueFactor(0,0);pt.selectGear(0,2);pt.setSplitClutchRatio(0,1);pt.setConverterLockup(0,1);
        pt.engineState(0).angularVelocity=0;speeds(v,0,0,80,80);solve(v);
        assertTrue(pt.transmittedTorque(0)<0);assertTrue(pt.engineAngularVelocity(0)>0);
        pt.selectGear(0,1);locks(v,1,1);speeds(v,30,-10,20,-5);
        double before=HydraulicCoupledPowertrainTest.energy(v);solve(v);
        assertEquals(0,pt.transmittedTorque(0));assertEquals(0,pt.converterTurbineTorque(0));
        LsdPowertrainRuntimeTest.integrate(v,DT);
        assertTrue(HydraulicCoupledPowertrainTest.energy(v)<before);
    }

    @Test void invalidCommandOrHubCommitsNothingAndRecoversToTheUnfailedReference() {
        for(boolean invalidCommand:new boolean[]{false,true}) {
            var v=rig(devices(1,false,1,1));var reference=rig(devices(1,false,1,1));
            for(var body:List.of(v,reference)) {
                body.powertrain.setEngineTorqueFactor(0,0);body.powertrain.selectGear(0,2);
                body.powertrain.engineState(0).angularVelocity=180;locks(body,1,1);speeds(body,30,5,15,-10);
            }
            float[] mass=Arrays.copyOfRange(v.nodes.mass,5,9);
            if(invalidCommand)v.powertrain.setSplitClutchRatio(0,Double.NaN);
            else Arrays.fill(v.nodes.mass,5,9,0);
            solve(v);assertEquals(180,v.powertrain.engineAngularVelocity(0),0);assertEquals(0,v.powertrain.converterTurbineTorque(0));
            for(int i=0;i<v.nodes.count;i++) {
                assertEquals(0,v.nodes.forceX[i]);assertEquals(0,v.nodes.forceY[i]);assertEquals(0,v.nodes.forceZ[i]);
            }
            System.arraycopy(mass,0,v.nodes.mass,5,4);v.powertrain.setSplitClutchRatio(0,.6);
            solve(v);solve(reference);
            assertEquals(reference.powertrain.engineAngularVelocity(0),v.powertrain.engineAngularVelocity(0),1e-10);
            for(int w=0;w<4;w++)assertEquals(torque(reference,w),torque(v,w),1e-4);
        }
    }

    @Test void deviceOrderAndOneReleasedAxleDoNotChangeTheNetwork() {
        var rows=devices(2,false,-2,1);var reverse=new ArrayList<>(rows);Collections.reverse(reverse);
        var shuffled=new ArrayList<>(rows);Collections.shuffle(shuffled,new Random(617));
        double[] expected=null;
        for(var selection:List.of(rows,reverse,shuffled)) {
            var v=rig(selection);v.powertrain.selectGear(0,2);v.powertrain.engineState(0).angularVelocity=180;
            locks(v,1,0);speeds(v,30,5,15,-10);solve(v);
            double[] result={torque(v,0),torque(v,1),torque(v,2),torque(v,3),v.powertrain.transmittedTorque(0)};
            if(expected==null)expected=result;else assertArrayEquals(expected,result,1e-5);
        }
    }

    @Test void releasedLeafChannelsMatchTheExistingSingleSplitSolveAndEitherSingleLeafStillWorks() {
        for(int primary:new int[]{1,2})for(int gear:new int[]{0,2}) {
            var composed=rig(devices(primary,false,-2,1));
            var openRows=devices(primary,false,-2,1);
            for(int i=0;i<openRows.size();i++) {
                var d=openRows.get(i);
                if(d.name().startsWith("axle"))openRows.set(i,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),
                        Map.of("gearRatio",d.parameters().get("gearRatio"),"diffType","open")));
            }
            var original=rig(openRows);
            for(var v:List.of(original,composed)) {
                v.powertrain.selectGear(0,gear);v.powertrain.engineState(0).angularVelocity=180;
                v.powertrain.setEngineTorqueFactor(0,0);v.powertrain.setConverterLockup(0,.5);
                speeds(v,30,5,15,-10);solve(v);
            }
            assertEquals(original.powertrain.transmittedTorque(0),composed.powertrain.transmittedTorque(0),2e-3);
            assertEquals(original.powertrain.engineAngularVelocity(0),composed.powertrain.engineAngularVelocity(0),1e-6);
            for(int w=0;w<4;w++)assertEquals(torque(original,w),torque(composed,w),2e-3);
        }
        for(int openAxle:new int[]{0,1}) {
            var rows=devices(1,false,1,1);
            for(int i=0;i<rows.size();i++) {
                var d=rows.get(i);
                if(d.name().equals("axle"+openAxle))rows.set(i,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),Map.of("diffType","open")));
            }
            var v=rig(rows);var pt=v.powertrain;
            assertEquals(1,pt.differentialLockCount(0));
            assertEquals("axle"+(1-openAxle),pt.differentialLockName(0,0));
            pt.setDifferentialLockRatio(0,1);pt.setSplitClutchRatio(0,0);pt.setEngineTorqueFactor(0,0);
            pt.engineState(0).angularVelocity=0;speeds(v,30,-10,20,-5);solve(v);
            for(int b=0;b<2;b++)assertEquals(b==openAxle?0:-40,torque(v,b*2),1e-4);
        }
    }

    @Test void unsupportedConstitutiveCombinationsStillRejectAccurately() {
        for(String mutation:List.of("viscousSplit","axleLsd","axleViscous")) {
            var rows=devices(1,false,1,1);
            for(int i=0;i<rows.size();i++) {
                var d=rows.get(i);Map<String,Object> p=null;
                if(mutation.equals("viscousSplit")&&d.name().equals("split"))p=Map.of("splitType","viscous","viscousCoef",10,"viscousTorque",80);
                if(d.name().equals("axle0")&&mutation.equals("axleLsd"))p=Map.of("diffType","lsd","lsdPreload",10,"lsdLockCoef",.2);
                if(d.name().equals("axle0")&&mutation.equals("axleViscous"))p=Map.of("diffType","viscous","viscousCoef",10,"viscousTorque",80);
                if(p!=null)rows.set(i,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),p));
            }
            var build=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
            assertTrue(build.drives().isEmpty());assertTrue(build.diagnostics().toString().contains("torqueConverter multi-coupling"));
        }
    }
}
