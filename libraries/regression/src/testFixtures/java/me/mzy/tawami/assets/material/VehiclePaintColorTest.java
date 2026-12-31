package me.mzy.tawami.assets.material;

import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehiclePaintColorTest {
    @Test
    void parsesNamedAndHexColors() {
        assertEquals(new RgbaColor(0.86f, 0.08f, 0.08f, 1.0f), VehiclePaintColor.parse("RED"));
        assertEquals(VehiclePaintColor.parse("gray"), VehiclePaintColor.parse("grey"));
        assertEquals(1.0f, VehiclePaintColor.parse("#ff8000").r(), 1e-6f);
        assertEquals(128.0f / 255.0f, VehiclePaintColor.parse("#ff8000").g(), 1e-6f);
        assertEquals(0.0f, VehiclePaintColor.parse("#ff8000").b(), 1e-6f);
        assertEquals(VehiclePaintColor.parse("#ff8000"), VehiclePaintColor.parse("0xFF8000"));
        assertEquals(VehiclePaintColor.parse("#ff8000"), VehiclePaintColor.parse("ff8000"));
        assertEquals(new RgbaColor(1.0f, 1.0f, 1.0f, 1.0f), VehiclePaintColor.parse("#fff"));
        assertNotNull(VehiclePaintColor.parse("gold"));
        assertNull(VehiclePaintColor.parse(""));
        assertNull(VehiclePaintColor.parse("not-a-color"));
        assertNull(VehiclePaintColor.parse("#12345"));
        assertNull(VehiclePaintColor.parse("#gggggg"));
    }

    @Test
    void canonicalizesNamesAndHexForStorage() {
        assertEquals("", VehiclePaintColor.canonical(""));
        assertEquals("", VehiclePaintColor.canonical(null));
        assertEquals("red", VehiclePaintColor.canonical(" Red "));
        assertEquals("#ff8000", VehiclePaintColor.canonical("0xFF8000"));
        assertEquals("#ff8800", VehiclePaintColor.canonical("#F80"));
        assertEquals("#ff0000", VehiclePaintColor.canonical("#f00"));
        assertNull(VehiclePaintColor.canonical("rainbow"));
    }

    @Test
    void paintOverrideTintsFlatPaintPlanAndPreservesOtherFields() {
        MaterialDefinition definition = MaterialDefinition.fromJson("synthetic_body", JsonParser.parseString("""
                {"version":1.5,"activeLayers":2,"Stages":[
                  {"colorPaletteMap":"synthetic_paint_mask.png"},
                  {"baseColorMap":"synthetic_body_diffuse.png","opacityMap":"synthetic_body_opacity.png"}
                ]}
                """).getAsJsonObject(), "test");
        MaterialRenderPlan plan = MaterialRenderPlanner.plan(definition);
        assertNotNull(plan.flatPaint());
        MaterialRenderPlan painted = VehiclePaintColor.applyTo(plan, VehiclePaintColor.parse("#ff0000"));
        assertNotNull(painted.flatPaint());
        assertEquals(new RgbaColor(1.0f, 0.0f, 0.0f, 1.0f), painted.flatPaint().paintColor());
        assertEquals(plan.flatPaint().maskPath(), painted.flatPaint().maskPath());
        assertEquals(plan.flatPaint().textureFactor(), painted.flatPaint().textureFactor());
        assertEquals(plan.flatPaint().paintOnTop(), painted.flatPaint().paintOnTop());
        assertEquals(plan.diffusePath(), painted.diffusePath());
        assertEquals(plan.mode(), painted.mode());
        assertEquals(plan.colorFactor(), painted.colorFactor());
    }

    @Test
    void nonPaintPlanAndNullOverrideAreUnchanged() {
        MaterialDefinition definition = MaterialDefinition.fromJson("synthetic_body", JsonParser.parseString("""
                {"mapTo":"synthetic_body","Stages":[{"baseColorMap":"synthetic_body_diffuse.png"}]}
                """).getAsJsonObject(), "test");
        MaterialRenderPlan plan = MaterialRenderPlanner.plan(definition);
        assertNull(plan.flatPaint());
        assertSame(plan, VehiclePaintColor.applyTo(plan, VehiclePaintColor.parse("blue")));

        MaterialDefinition paintedDef = MaterialDefinition.fromJson("synthetic_body", JsonParser.parseString("""
                {"version":1.5,"activeLayers":2,"Stages":[
                  {"colorPaletteMap":"synthetic_paint_mask.png"},
                  {"baseColorMap":"synthetic_body_diffuse.png","opacityMap":"synthetic_body_opacity.png"}
                ]}
                """).getAsJsonObject(), "test");
        MaterialRenderPlan painted = MaterialRenderPlanner.plan(paintedDef);
        assertSame(painted, VehiclePaintColor.applyTo(painted, null));
    }

    @Test
    void colorNamesAreUniqueNonEmptySuggestions() {
        assertFalse(VehiclePaintColor.colorNames().isEmpty());
        assertTrue(VehiclePaintColor.colorNames().contains("red"));
        assertTrue(VehiclePaintColor.colorNames().contains("silver"));
        assertEquals(VehiclePaintColor.colorNames().size(),
                VehiclePaintColor.colorNames().stream().distinct().count());
    }

    @Test
    void canonicalizesAndParsesThreeSlotPalettes() {
        assertEquals("red,#00ff00,blue", VehiclePaintColor.canonical(" Red , #0f0 , BLUE "));
        assertEquals("red", VehiclePaintColor.canonical("red,,"));
        assertEquals(",blue", VehiclePaintColor.canonical(" , blue , "));
        assertEquals(",,#112233", VehiclePaintColor.canonical(",,#112233"));
        assertEquals("", VehiclePaintColor.canonical(",,"));
        assertNull(VehiclePaintColor.canonical("red,invalid"));
        assertNull(VehiclePaintColor.canonical("red,blue,green,white"));

        assertEquals("red,#00ff00,blue", VehiclePaintColor.canonicalPalette("red", "#0f0", "blue"));
        assertEquals("", VehiclePaintColor.canonicalPalette("", " ", null));
        assertNull(VehiclePaintColor.canonicalPalette("red", "not-a-color", ""));

        VehiclePaintColor.PaintPalette palette = VehiclePaintColor.parsePalette("red,,#0000ff");
        assertEquals(VehiclePaintColor.parse("red"), palette.primary());
        assertNull(palette.secondary());
        assertEquals(new RgbaColor(0.0f, 0.0f, 1.0f, 1.0f), palette.tertiary());
        assertTrue(VehiclePaintColor.parsePalette("").isEmpty());
    }

    @Test
    void paletteOverrideAppliesPerSlotColorsAndRetainsPalettePath() {
        MaterialDefinition definition = MaterialDefinition.fromJson("synthetic_body", JsonParser.parseString("""
                {"version":1.5,"activeLayers":2,"Stages":[
                  {"colorPaletteMap":"synthetic_paint_p.color.png"},
                  {"baseColorMap":"synthetic_body_diffuse.png","opacityMap":"synthetic_body_opacity.png"}
                ]}
                """).getAsJsonObject(), "test");
        MaterialRenderPlan base = MaterialRenderPlanner.plan(definition);
        assertEquals("synthetic_paint_p.color.png", base.flatPaint().palettePath());
        assertFalse(base.flatPaint().usesPaletteMap());

        VehiclePaintColor.PaintPalette palette = VehiclePaintColor.parsePalette("#ff0000,#00ff00,#0000ff");
        MaterialRenderPlan painted = VehiclePaintColor.applyPalette(base, palette);
        assertTrue(painted.flatPaint().usesPaletteMap());
        assertEquals(new RgbaColor(1.0f, 0.0f, 0.0f, 1.0f), painted.flatPaint().paintColor());
        assertEquals(new RgbaColor(0.0f, 1.0f, 0.0f, 1.0f), painted.flatPaint().paintColor2());
        assertEquals(new RgbaColor(0.0f, 0.0f, 1.0f, 1.0f), painted.flatPaint().paintColor3());
        assertEquals(RgbaColor.WHITE, painted.flatPaint().basePaintColor());
    }
}
