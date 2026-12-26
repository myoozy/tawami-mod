// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.assets.jbeam.powertrain.BaselinePowertrainParser;
import com.google.gson.JsonParser;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

class PowertrainExpressionInputTest {
    private static Map<String,Object> part(Map<String,Object> parameters) {
        return Map.of("powertrain",List.of(List.of("type","name","inputName","inputIndex"),
                List.of("manualGearbox","box","clutch",1)),"box",parameters);
    }
    @Test void componentRatiosAndNilFallbackResolveInsideLists() {
        var input=new java.util.LinkedHashMap<>(part(Map.of("gearRatios",List.of(
                "$=$components.ratios.reverse == nil and -2 or $components.ratios.reverse",0,
                "$=$components.ratios.first == nil and 3 or $components.ratios.first"))));
        input.put("components",Map.of("ratios",Map.of("reverse",-4.0,"first",2.5)));
        var p=BaselinePowertrainParser.parsePart(input,Map.of()).getFirst();
        assertEquals(List.of(-4.0,0,2.5),p.parameters().get("gearRatios"));
        input.remove("components");
        assertEquals(List.of(-2.0,0,3.0),BaselinePowertrainParser.parsePart(input,Map.of()).getFirst().parameters().get("gearRatios"));
    }
    @Test void plainAndDollarVariableKeysWorkInExpressionsAndExistingSubstitution() {
        for(String key:List.of("ratio","$ratio")) {
            var p=BaselinePowertrainParser.parsePart(part(Map.of("gearRatios",List.of("$=-$ratio",0,"$ratio"))),
                    Map.of(key,3.0)).getFirst();
            assertEquals(List.of(-3.0,0,3.0),p.parameters().get("gearRatios"));
        }
    }
    @Test void nestedValuesResolveAndEquivalentOverridesDoNotWarn() {
        var input=Map.<String,Object>of("powertrain",List.of(List.of("type","name","inputName","inputIndex"),
                List.of("manualGearbox","box","clutch",1,Map.of("gearRatios",List.of(-2,0,4)))),
                "box",Map.of("gearRatios",List.of("$=-2",0,"$=2*2"),
                        "extra",Map.of("enabled","$=true","name","$='test'","value",List.of("$=3+2"))));
        var p=BaselinePowertrainParser.parsePart(input,Map.of()).getFirst();
        assertTrue(p.inputNotices().isEmpty(),p.inputNotices().toString());
        assertEquals(Map.of("enabled",true,"name","test","value",List.of(5.0)),p.parameters().get("extra"));
    }
    @Test void invalidUnsupportedNilAndNonfiniteExpressionsStayVisibleInsteadOfBecomingDefaults() {
        for(String expression:List.of("$=2+","$=nil","$=1/0","$=vec3(1,2,3)","$=$missing+2")) {
            var p=BaselinePowertrainParser.parsePart(part(Map.of("gearRatios",List.of(-2,0,expression))),Map.of()).getFirst();
            assertEquals(List.of(-2,0,expression),p.parameters().get("gearRatios"));
            assertTrue(p.inputNotices().toString().contains("gearRatios[2]"));
            var devices=SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",1),false,1,1);
            var box=devices.get(2);
            devices.set(2,new BaselinePowertrainConfig.Device(box.type(),box.name(),box.inputName(),box.inputIndex(),p.parameters(),p.inputNotices()));
            var build=BaselinePowertrainCompiler.compile(devices,SplitPowertrainRuntimeTest.body().wheels);
            assertTrue(build.drives().isEmpty());
            assertTrue(build.diagnostics().toString().contains("expression at gearRatios[2]"));
        }
    }
    @Test void precedenceChecksAndFinalResolutionEvaluateEachExpressionOnce() {
        var input=Map.<String,Object>of("powertrain",List.of(List.of("type","name","inputName","inputIndex"),
                List.of("manualGearbox","box","clutch",1,Map.of("gearRatios",List.of(-2,0,"$=$count")))),
                "box",Map.of("gearRatios",List.of(-2,0,"$=$count")));
        int[] calls={0};
        var p=BaselinePowertrainParser.parsePart(input,Map.of(),name -> { calls[0]++; return 3.0; }).getFirst();
        assertEquals(1,calls[0]); assertTrue(p.inputNotices().isEmpty());
        assertEquals(List.of(-2,0,3.0),p.parameters().get("gearRatios"));
    }
    @Test void assemblerPassesComponentsFromAnotherSelectedPartToPowertrain() {
        var root=JsonParser.parseString("""
                {"slots":[["type","default"],["ratios","selected"]],
                 "powertrain":[["type","name","inputName","inputIndex"],
                   ["combustionEngine","engine","dummy",0],["frictionClutch","clutch","engine",1],
                   ["manualGearbox","box","clutch",1],["shaft","endpoint","box",1,{"wheelName":"missing"}]],
                 "engine":{"inertia":1,"idleRPM":800,"maxRPM":6000,"torque":100},
                 "box":{"gearRatios":[-2,0,"$=$components.ratios.first"]}}
                """).getAsJsonObject();
        var ratios=JsonParser.parseString("""
                {"slotType":"ratios","components":{"ratios":{"first":3}}}
                """).getAsJsonObject();
        var v=new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root",Map.of(),Map.of("root",root,"selected",ratios),v));
        String issues=v.powertrain.configurationDiagnostics().toString();
        assertTrue(issues.contains("missing wheel"),issues); // Deliberately no wheel fixture: graph validation got past ratios.
        assertFalse(issues.contains("gearRatios requires"),issues);
        assertFalse(issues.contains("expression at"),issues);
    }
}
