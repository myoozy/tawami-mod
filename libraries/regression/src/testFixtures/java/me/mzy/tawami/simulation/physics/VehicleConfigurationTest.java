// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import com.google.gson.JsonObject;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class VehicleConfigurationTest {
    @TempDir Path root;

    private Map<String, JsonObject> registry = new HashMap<>();

    private VehicleConfiguration load(String pc) throws Exception {
        Path folder = root.resolve("fixture/vehicles/test");
        Files.createDirectories(folder);
        Files.writeString(folder.resolve("test.jbeam"), """
                {"test": {
                  "variables": [["name","type","unit","category","default"],
                    ["$split","range","","",0.65], ["$offset","range","","",1],
                    ["$mass","range","","",4]],
                  "slots": [["type","default"],
                    ["child","child",{"nodeMove":{"x":"$offset"}}]],
                  "powertrain": [["type","name","inputName","inputIndex"],
                    ["differential","transfercase","missing",1,{"diffType":"lsd","diffTorqueSplit":"$split"}]]
                }, "child": {
                  "variables": [["name","type","unit","category","default"],
                    ["$offset","range","","",2], ["$split","range","","",0.7]],
                  "nodes": [["id","posX","posY","posZ"],
                    {"nodeWeight":"$mass"}, ["n","$=$offset*2",0,0]]
                }}
                """);
        Files.writeString(folder.resolve("tuned.pc"), pc);
        registry = new HashMap<>();
        return JBeamLoader.loadConfiguration(List.of(root.toFile()), "test", "TUNED", registry);
    }

    private SoftBodyVehicle assemble(VehicleConfiguration configuration) {
        var vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("test", configuration, registry, vehicle));
        return vehicle;
    }

    @Test void pcOverridesReachSlotTransformsNodesAndPowertrainAndSurviveChildDefaults() throws Exception {
        var configuration = load("""
                {"format":2,"parts":{"child":"child"},
                 "vars":{"$split":0.5,"$offset":3,"$mass":0,"$unused":7}}
                """);
        assertNotNull(configuration);
        assertEquals(Map.of("split",0.5,"offset",3.0,"mass",0.0,"unused",7.0), configuration.variables());
        var vehicle = assemble(configuration);
        int node = vehicle.nodes.nameToIndex.get("n");
        assertEquals(9, vehicle.nodes.baseX[node], 1e-6); // expression 6 + slot move 3
        assertEquals(0, vehicle.nodes.mass[node], 1e-6);
        assertEquals(0.5, vehicle.powertrain.inputDevices().getFirst().parameters().get("diffTorqueSplit"));
        // A second assembly on the same library receives its own configuration, never prior tuning.
        var defaults = assemble(new VehicleConfiguration(configuration.parts(), Map.of()));
        assertEquals((double)(float)0.7, defaults.powertrain.inputDevices().getFirst().parameters().get("diffTorqueSplit"));
        assertEquals(5, defaults.nodes.baseX[defaults.nodes.nameToIndex.get("n")], 1e-6);
        assertEquals(4, defaults.nodes.mass[defaults.nodes.nameToIndex.get("n")], 1e-6);
    }

    @Test void omittedVarsAndLegacyPartsOnlyConfigsRetainDefaults() throws Exception {
        for (String pc : List.of("{\"parts\":{\"child\":\"child\"}}", "{\"child\":\"child\"}")) {
            var configuration = load(pc);
            assertNotNull(configuration);
            assertEquals(Map.of("child","child"), configuration.parts());
            assertTrue(configuration.variables().isEmpty());
            assertEquals(5, assemble(configuration).nodes.baseX[0], 1e-6);
        }
    }

    @Test void invalidTuningFailsConfigurationInsteadOfSilentlyUsingDefaults() throws Exception {
        for (String value : List.of("null", "true", "\"0.5\"", "[]", "{}", "1e999"))
            assertNull(load("{\"parts\":{},\"vars\":{\"$split\":"+value+"}}"), value);
        assertNull(load("{\"parts\":{},\"vars\":[]}"));
        assertNull(load("{\"parts\":{},\"vars\":{\"split\":1,\"$split\":2}}"));
    }

    @Test void configurationsAreImmutableAndNormalizePlainAndDollarNames() {
        var parts = new HashMap<>(Map.of("body","selected"));
        var vars = new HashMap<>(Map.of("$ratio",2.0,"offset",-1.0));
        var configuration = new VehicleConfiguration(parts, vars);
        parts.clear(); vars.clear();
        assertEquals(Map.of("body","selected"),configuration.parts());
        assertEquals(Map.of("ratio",2.0,"offset",-1.0),configuration.variables());
        assertThrows(UnsupportedOperationException.class, () -> configuration.variables().put("ratio",3.0));
        assertThrows(IllegalArgumentException.class, () -> new VehicleConfiguration(Map.of(),Map.of("$bad",Double.NaN)));
    }

    @Test void missingAndNoPcDoNotReusePreviousTuning() throws Exception {
        assertFalse(load("{\"parts\":{},\"vars\":{\"$split\":0.5}}").variables().isEmpty());
        assertNull(JBeamLoader.loadConfiguration(List.of(root.toFile()),"test","missing",registry));
        var defaults = JBeamLoader.loadConfiguration(List.of(root.toFile()),"test",null,registry);
        assertNotNull(defaults);
        assertTrue(defaults.parts().isEmpty()); assertTrue(defaults.variables().isEmpty());
    }


}
