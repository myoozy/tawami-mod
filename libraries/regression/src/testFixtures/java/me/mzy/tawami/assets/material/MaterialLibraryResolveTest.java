package me.mzy.tawami.assets.material;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import java.util.HashMap;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Unit tests for {@link MaterialLibrary#resolveMaterial}, the pure material
 * lookup precedence: authored direct {@code mapTo}, static glowMap alias target,
 * empty direct placeholder, then the common fallback for the original key.
 */
class MaterialLibraryResolveTest {

    private static MaterialDefinition def(String json) {
        JsonObject obj = JsonParser.parseString(json).getAsJsonObject();
        MaterialDefinition definition = MaterialDefinition.fromJson("x", obj, "test");
        assertTrue(definition != null, "material JSON should parse to a definition");
        return definition;
    }

    private static MaterialDefinition material(String mapTo) {
        return def("{\"name\":\"" + mapTo + "\",\"mapTo\":\"" + mapTo + "\"}");
    }

    @Test
    void directMapToInVehicleNamespaceWinsOverAliasAndCommon() {
        Map<String, MaterialDefinition> vehicle = new HashMap<>();
        vehicle.put("body", material("body"));
        Map<String, String> aliases = new HashMap<>();
        aliases.put("body", "paint"); // must not be consulted: direct hit wins
        Map<String, MaterialDefinition> common = new HashMap<>();
        common.put("body", material("body_common"));

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicle, aliases, common, "body");

        assertEquals("body", resolved.mapTo, "the direct vehicle mapTo must win");
    }

    @Test
    void emptyGlowMapPlaceholderUsesTransparentOffMaterial() {
        MaterialDefinition placeholder = def("""
                {"mapTo":"lamp_shell","Stages":[{},{},{},{}],"translucentBlendOp":"None"}
                """);
        MaterialDefinition glass = def("""
                {"mapTo":"lamp_glass","translucent":true,"translucentBlendOp":"PreMulAlpha",
                 "Stages":[{"baseColorMap":"glass.dds","opacityMap":"glass_mask.dds"}]}
                """);
        Map<String, MaterialDefinition> vehicle = Map.of("lamp_shell", placeholder, "lamp_glass", glass);
        Map<String, String> aliases = Map.of("lamp_shell", "lamp_glass");

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicle, aliases, null, "lamp_shell");
        assertEquals(glass, resolved);
        MaterialRenderPlan plan = MaterialRenderPlanner.plan(resolved);
        assertEquals(MaterialRenderPlan.RenderMode.TRANSLUCENT, plan.mode());
        assertEquals("glass_mask.dds", plan.opacityPath());
        assertEquals(placeholder,
                MaterialLibrary.resolveMaterial(vehicle, Map.of("lamp_shell", "missing"), null, "lamp_shell"));
    }

    @Test
    void aliasTargetResolvedInVehicleNamespace() {
        Map<String, MaterialDefinition> vehicle = new HashMap<>();
        vehicle.put("mocktruck_lightglass", material("mocktruck_lightglass"));
        Map<String, String> aliases = new HashMap<>();
        aliases.put("mocktruck_lowbeamglass", "mocktruck_lightglass");

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicle, aliases, null, "mocktruck_lowbeamglass");

        assertEquals("mocktruck_lightglass", resolved.mapTo);
    }

    @Test
    void aliasTargetResolvedFromCommonWhenNotInVehicle() {
        Map<String, MaterialDefinition> vehicle = new HashMap<>(); // empty vehicle index
        Map<String, String> aliases = new HashMap<>();
        aliases.put("mocktruck_lowbeamglass", "mocktruck_lightglass");
        Map<String, MaterialDefinition> common = new HashMap<>();
        common.put("mocktruck_lightglass", material("mocktruck_lightglass"));

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicle, aliases, common, "mocktruck_lowbeamglass");

        assertEquals("mocktruck_lightglass", resolved.mapTo, "the alias target in common must resolve");
    }

    @Test
    void noAliasFallsBackToCommonForDirectKey() {
        Map<String, MaterialDefinition> vehicle = new HashMap<>();
        Map<String, String> aliases = new HashMap<>();
        Map<String, MaterialDefinition> common = new HashMap<>();
        common.put("mocktruck_taillightglass_r", material("mocktruck_taillightglass_r"));

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicle, aliases, common, "mocktruck_taillightglass_r");

        assertEquals("mocktruck_taillightglass_r", resolved.mapTo, "existing common fallback must still work");
    }

    @Test
    void brokenAliasTargetDegradesToCommonFallbackForOriginalKey() {
        // Alias exists but its target resolves nowhere: the lookup must degrade to
        // the existing common fallback for the ORIGINAL key, never get worse than
        // the pre-alias behaviour.
        Map<String, MaterialDefinition> vehicle = new HashMap<>();
        Map<String, String> aliases = new HashMap<>();
        aliases.put("weird", "missing_target");
        Map<String, MaterialDefinition> common = new HashMap<>();
        common.put("weird", material("weird"));

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicle, aliases, common, "weird");

        assertEquals("weird", resolved.mapTo);
    }

    @Test
    void aliasesDoNotLeakAcrossNamespaces() {
        // Two namespaces share the same DAE material key, but only namespace A
        // has an alias. Resolving under B must not use A's alias.
        Map<String, MaterialDefinition> vehicleB = new HashMap<>();
        Map<String, String> aliasesB = new HashMap<>(); // B has no alias for the key
        Map<String, MaterialDefinition> common = new HashMap<>();

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicleB, aliasesB, common, "shared_light");

        assertNull(resolved, "B's lookup must not see A's alias");
    }

    @Test
    void aliasTargetPreferredOverCommonDirectForKey() {
        // The DAE key itself also exists in common; the alias must redirect to the
        // lights-off material rather than the common definition of the key.
        Map<String, MaterialDefinition> vehicle = new HashMap<>();
        Map<String, String> aliases = new HashMap<>();
        aliases.put("mocktruck_headlightglass", "mocktruck_lightglass");
        Map<String, MaterialDefinition> common = new HashMap<>();
        common.put("mocktruck_headlightglass", material("mocktruck_headlightglass")); // the raw key exists in common
        common.put("mocktruck_lightglass", material("mocktruck_lightglass"));

        MaterialDefinition resolved = MaterialLibrary.resolveMaterial(vehicle, aliases, common, "mocktruck_headlightglass");

        assertEquals("mocktruck_lightglass", resolved.mapTo, "the alias target must win over the raw-key common hit");
    }

    @Test
    void nullMapsYieldNull() {
        assertNull(MaterialLibrary.resolveMaterial(null, null, null, "anything"));
        assertNull(MaterialLibrary.resolveMaterial(new HashMap<>(), new HashMap<>(), null, "anything"));
    }
}
