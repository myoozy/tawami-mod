package me.mzy.tawami.assets.material;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class MaterialEmissivePlanTest {
    private static MaterialDefinition def(String json) {
        JsonObject obj = JsonParser.parseString(json).getAsJsonObject();
        MaterialDefinition definition = MaterialDefinition.fromJson("lamp", obj, "test");
        assertNotNull(definition);
        return definition;
    }

    @Test
    void parsesStageEmissiveFieldsAndBuildsAdditivePlan() {
        MaterialDefinition definition = def("""
                {
                  "mapTo": "lamp",
                  "Stages": [
                    {
                      "baseColorMap": "/vehicles/demo/headlight_d.png",
                      "emissiveMap": "/vehicles/demo/headlight_e.png",
                      "emissiveFactor": [0.8, 0.6, 0.4],
                      "emissiveIntensityNits": 10000
                    }
                  ]
                }
                """);
        assertTrue(definition.hasEmissive());
        assertEquals("/vehicles/demo/headlight_e.png", definition.emissiveMap);
        assertEquals(new RgbaColor(0.8f, 0.6f, 0.4f, 1f), definition.emissiveFactor);
        assertEquals(10000f, definition.emissiveIntensityNits, 1e-3);

        MaterialRenderPlan base = MaterialRenderPlanner.plan(definition);
        assertFalse(base.isEmissive());
        assertTrue(base.hasTexture());
        assertEquals("/vehicles/demo/headlight_d.png", base.diffusePath());

        MaterialRenderPlan emissive = MaterialRenderPlanner.emissivePlan(definition);
        assertNotNull(emissive);
        assertTrue(emissive.isEmissive());
        assertEquals(MaterialRenderPlan.RenderMode.TRANSLUCENT, emissive.mode());
        assertEquals("Additive", emissive.blendOp());
        assertEquals("/vehicles/demo/headlight_e.png", emissive.diffusePath());
        assertEquals(1.6f, emissive.colorFactor().r(), 1e-3);
        assertEquals(1.2f, emissive.colorFactor().g(), 1e-3);
        assertEquals(0.8f, emissive.colorFactor().b(), 1e-3);
        assertEquals(1f, emissive.colorFactor().a(), 1e-3);
    }

    @Test
    void emissiveOnlySheetWithoutColourMapPaintsBlackBase() {
        MaterialDefinition definition = def("""
                {
                  "mapTo": "glow_sheet",
                  "Stages": [
                    { "emissiveMap": "/vehicles/demo/glow_e.png", "emissiveFactor": "1 0.5 0.25" }
                  ]
                }
                """);
        MaterialRenderPlan base = MaterialRenderPlanner.plan(definition);
        assertFalse(base.hasTexture());
        assertEquals(new RgbaColor(0f, 0f, 0f, 1f), base.colorFactor());

        MaterialRenderPlan emissive = MaterialRenderPlanner.emissivePlan(definition);
        assertNotNull(emissive);
        assertEquals(new RgbaColor(1f, 0.5f, 0.25f, 1f), emissive.colorFactor());
    }

    @Test
    void materialWithoutEmissiveMapHasNoEmissivePlan() {
        MaterialDefinition definition = def("""
                {
                  "mapTo": "body",
                  "Stages": [ { "baseColorMap": "/vehicles/demo/body_d.png" } ]
                }
                """);
        assertFalse(definition.hasEmissive());
        assertNull(MaterialRenderPlanner.emissivePlan(definition));
    }
}
