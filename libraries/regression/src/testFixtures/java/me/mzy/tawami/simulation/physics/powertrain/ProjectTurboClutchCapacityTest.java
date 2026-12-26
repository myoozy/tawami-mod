// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class ProjectTurboClutchCapacityTest {
    @Test void gateEnvelopeUsesAllGearsAndClampsToAuthoredCurve(){
        assertEquals(360,ProjectTurboClutchCapacity.baseDefault(240));
        assertEquals(300,ProjectTurboClutchCapacity.baseDefault(200));
        var gates=ProjectTurboGateSchedule.from(Map.of("wastegateStart",List.of(4,10,6),"wastegateLimit",List.of(5,11,7)),45,new ArrayList<>());
        assertEquals(5,gates.limitForGear(0));assertEquals(11,gates.maximumLimit());
        assertEquals(1.5*240*ProjectTurboTorqueGain.fromSignedCurvePSI(11),ProjectTurboClutchCapacity.derive(240,45,gates.maximumLimit()),1e-10);
        assertEquals(1.5*240*ProjectTurboTorqueGain.fromSignedCurvePSI(8),ProjectTurboClutchCapacity.derive(240,8,11),1e-10);
        assertEquals(360,ProjectTurboClutchCapacity.derive(240,45,0));
        assertThrows(IllegalArgumentException.class,()->ProjectTurboClutchCapacity.derive(1e308,45,11));
        assertThrows(IllegalArgumentException.class,()->ProjectTurboClutchCapacity.derive(200,Double.NaN,11));
    }
    @Test void referenceSelectionAndProductionResetChooseBaseOrBoostForManualAndDCT(){
        for(boolean manual:new boolean[]{false,true}){
            var v=TurboFlareDiagnosticsTest.rig(null,manual);double boosted=ProjectTurboClutchCapacity.derive(200,45,11.3);
            v.powertrain.selectGear(0,7);v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,false);
            v.powertrain.reset();assertEquals(300,v.powertrain.debugClutchNominalCapacity());
            v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            v.powertrain.solve(.0005f,v.electrics.snapshot());assertEquals(boosted,v.powertrain.debugClutchNominalCapacity(),.001);assertEquals("boost reserve default",v.powertrain.debugClutchCapacitySource());
            v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,false);v.powertrain.solve(.0005f,v.electrics.snapshot());assertEquals(300,v.powertrain.debugClutchNominalCapacity());
            v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);v.powertrain.solve(.001f,v.electrics.snapshot());
            assertFalse(v.powertrain.turboObservationActive(0));assertEquals(1,v.powertrain.turboAppliedCombustionGain(0));
            assertEquals(boosted,v.powertrain.debugClutchNominalCapacity(),.001,"current passive transfer used beginning-step capacity");
            v.powertrain.solve(.0005f,v.electrics.snapshot());assertEquals(300,v.powertrain.debugClutchNominalCapacity());
            v.powertrain.reset();assertEquals(300,v.powertrain.debugClutchNominalCapacity());assertEquals("ON",v.powertrain.debugTurboTorqueMode());
            v.powertrain.solve(.0005f,v.electrics.snapshot());assertEquals(boosted,v.powertrain.debugClutchNominalCapacity(),.001);
            v.electrics.resetValues();v.powertrain.reset();assertEquals(300,v.powertrain.debugClutchNominalCapacity());
            v.powertrain.solve(.0005f,v.electrics.snapshot());assertEquals(boosted,v.powertrain.debugClutchNominalCapacity(),.001);
            var noTurbo=new ArrayList<BaselinePowertrainConfig.Device>();
            for(var device:v.powertrain.inputDevices()){
                var parameters=new LinkedHashMap<>(device.parameters());parameters.remove("turbocharger");
                noTurbo.add(new BaselinePowertrainConfig.Device(device.type(),device.name(),device.inputName(),device.inputIndex(),parameters));
            }
            v.powertrain.clear();v.powertrain.addSpecs(noTurbo);v.powertrain.finalizeSetup();
            v.powertrain.solve(.0005f,v.electrics.snapshot());
            assertFalse(v.powertrain.turboObservationActive(0));assertEquals(300,v.powertrain.debugClutchNominalCapacity());assertEquals("NA reserve default",v.powertrain.debugClutchCapacitySource());

        }
    }
    @Test void capacitySelectionPreservesMemoryAndPreviewDoesNotCommit(){
        var a=new FrictionClutchSolver(200,10000,1);var b=new FrictionClutchSolver(200,10000,1);
        for(var c:List.of(a,b)){c.capacityForStep(400);c.solve(.0005f,1,0,.3,2,0,true);c.capacityForStep(600);}
        for(int i=0;i<4;i++)a.predict(.0005f,1,0,.3,2,0,true);
        float memoryTorque=a.solve(.0005f,1,0,.3,2,0,true);
        assertEquals(Float.floatToRawIntBits(b.solve(.0005f,1,0,.3,2,0,true)),Float.floatToRawIntBits(memoryTorque));
        var fresh=new FrictionClutchSolver(600,10000,1);
        assertNotEquals(fresh.solve(.0005f,1,0,.3,2,0,true),memoryTorque,"selecting capacity must not discard elastic history");
        a.reset();assertTrue(Math.abs(a.solve(.0005f,100,0,.3,2,0,true))<=200);
        assertThrows(IllegalArgumentException.class,()->a.capacityForStep(Double.POSITIVE_INFINITY));
    }
}
