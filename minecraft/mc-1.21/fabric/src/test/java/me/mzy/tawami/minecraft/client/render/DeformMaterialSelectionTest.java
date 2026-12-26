package me.mzy.tawami.minecraft.client.render;

import com.google.gson.JsonParser;
import me.mzy.tawami.assets.material.MaterialDefinition;
import me.mzy.tawami.assets.material.MaterialRenderPlan;
import me.mzy.tawami.assets.material.MaterialRenderPlanner;
import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DeformMaterialSelectionTest {

    @Test
    void triggeredGroupSelectsDamagedMaterialOnlyForOwningFlexbody() {
        FlexbodyContainer flex = flexbody(
                "windshield_break", "mockbox_glass", "mockbox_windshield_dmg");

        assertEquals("mockbox_windshield_dmg", PhysicsVehicleRenderer.selectDeformMaterialName(
                flex, 0, "mockbox_glass", material("mockbox_glass", "mockbox_glass"), true));
        assertEquals("mockbox_glass", PhysicsVehicleRenderer.selectDeformMaterialName(
                flex, 0, "mockbox_glass", material("mockbox_glass", "mockbox_glass"), false));
        assertEquals("body", PhysicsVehicleRenderer.selectDeformMaterialName(
                flex, 0, "body", material("body", "body"), true));
    }

    @Test
    void resolvedMapToCanMatchBaseBehindADaeAlias() {
        FlexbodyContainer flex = flexbody(
                "lamp_break", "mockbox_lights", "mockbox_lights_dmg");
        MaterialDefinition resolvedAlias = material("mockbox_lights", "mockbox_lights");

        assertEquals("mockbox_lights_dmg", PhysicsVehicleRenderer.selectDeformMaterialName(
                flex, 0, "mockbox_lowbeam", resolvedAlias, true));
    }

    @Test
    void mockboxDynamicCrackOverlayStaysInvisibleWithoutCubemapSupport() {
        MaterialDefinition invisible = MaterialDefinition.fromJson(
                "glass_invisible", JsonParser.parseString("""
                        {
                          "name":"glass_invisible",
                          "mapTo":"glass_invisible",
                          "Stages":[{"opacityFactor":0}],
                          "translucent":true,
                          "translucentBlendOp":"PreMulAlpha"
                        }
                        """).getAsJsonObject(), "test");
        MaterialRenderPlan invisiblePlan = MaterialRenderPlanner.plan(invisible);

        assertTrue(PhysicsVehicleRenderer.shouldKeepInvisibleGlassFallback(
                "glass_mirror", invisible));
        assertEquals(MaterialRenderPlan.RenderMode.TRANSLUCENT, invisiblePlan.mode());
        assertEquals(0.0f, invisiblePlan.colorFactor().a(), 0.0f);
        assertFalse(PhysicsVehicleRenderer.shouldKeepInvisibleGlassFallback(
                "mockbox_glass_dmg", invisible));
        assertFalse(PhysicsVehicleRenderer.shouldKeepInvisibleGlassFallback(
                "glass_mirror", material("mirror", "mirror")));
    }

    private static FlexbodyContainer flexbody(String group, String base, String damaged) {
        FlexbodyContainer flex = new FlexbodyContainer();
        flex.registerFlexbody("mesh", "mockbox", List.of("body"),
                group, base, damaged,
                0, 0, 0, 0, 0, 0, 1, 1, 1, 1, null);
        return flex;
    }

    private static MaterialDefinition material(String name, String mapTo) {
        return MaterialDefinition.fromJson(name, JsonParser.parseString("""
                {"name":"%s", "mapTo":"%s", "Stages":[]}
                """.formatted(name, mapTo)).getAsJsonObject(), "test");
    }
}
