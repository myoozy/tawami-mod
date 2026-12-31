package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.client.render.VertexFormatBindingPlan.BindingKind;
import me.mzy.tawami.minecraft.client.render.VertexFormatBindingPlan.SlotBinding;
import net.minecraft.client.render.OverlayTexture;
import net.minecraft.client.render.VertexFormat;
import net.minecraft.client.render.VertexFormatElement;
import net.minecraft.client.render.VertexFormats;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VertexFormatBindingPlanTest {

    @Test
    void mapsVanillaEntityVertexFormatByElementSemantics() {
        VertexFormatBindingPlan plan = VertexFormatBindingPlan.from(
                VertexFormats.POSITION_COLOR_TEXTURE_OVERLAY_LIGHT_NORMAL);

        assertEquals(6, plan.slots().size());
        assertEquals(BindingKind.SKINNED_POSITION, plan.slots().get(0).kind());
        assertEquals(BindingKind.CONSTANT_COLOR, plan.slots().get(1).kind());
        assertEquals(BindingKind.STATIC_UV0, plan.slots().get(2).kind());
        assertEquals(BindingKind.CONSTANT_OVERLAY, plan.slots().get(3).kind());
        assertEquals(BindingKind.DYNAMIC_LIGHT, plan.slots().get(4).kind());
        assertEquals(BindingKind.SKINNED_NORMAL, plan.slots().get(5).kind());

        SlotBinding overlay = plan.slots().get(3);
        assertTrue(overlay.integerAttribute());
        assertEquals(OverlayTexture.DEFAULT_UV & 0xFFFF, (int) overlay.defaultX());
        assertEquals((OverlayTexture.DEFAULT_UV >>> 16) & 0xFFFF, (int) overlay.defaultY());

        assertNotNull(plan.lightSlot());
        assertEquals(4, plan.lightSlot().attributeIndex());
        assertTrue(plan.lightSlot().integerAttribute());
    }

    @Test
    void adaptsToReorderedAndMinimalFormats() {
        VertexFormat reordered = VertexFormat.builder()
                .add("Normal", VertexFormatElement.NORMAL)
                .add("UV0", VertexFormatElement.UV_0)
                .add("Position", VertexFormatElement.POSITION)
                .build();

        VertexFormatBindingPlan plan = VertexFormatBindingPlan.from(reordered);

        assertEquals(3, plan.slots().size());
        assertEquals(BindingKind.SKINNED_NORMAL, plan.slots().get(0).kind());
        assertEquals(0, plan.slots().get(0).attributeIndex());
        assertEquals(BindingKind.STATIC_UV0, plan.slots().get(1).kind());
        assertEquals(1, plan.slots().get(1).attributeIndex());
        assertEquals(BindingKind.SKINNED_POSITION, plan.slots().get(2).kind());
        assertEquals(2, plan.slots().get(2).attributeIndex());
        assertNull(plan.lightSlot());
    }

    @Test
    void assignsSafeConstantFallbacksForModExtendedAttributes() {
        VertexFormatElement midTexCoord = new VertexFormatElement(
                20, 0, VertexFormatElement.ComponentType.FLOAT, VertexFormatElement.Usage.GENERIC, 2);
        VertexFormatElement tangent = new VertexFormatElement(
                21, 0, VertexFormatElement.ComponentType.BYTE, VertexFormatElement.Usage.GENERIC, 4);
        VertexFormatElement entityId = new VertexFormatElement(
                22, 0, VertexFormatElement.ComponentType.SHORT, VertexFormatElement.Usage.GENERIC, 2);

        VertexFormat irisLikeFormat = VertexFormat.builder()
                .add("Position", VertexFormatElement.POSITION)
                .add("Color", VertexFormatElement.COLOR)
                .add("UV0", VertexFormatElement.UV_0)
                .add("UV1", VertexFormatElement.UV_1)
                .add("UV2", VertexFormatElement.UV_2)
                .add("Normal", VertexFormatElement.NORMAL)
                .add("mc_midTexCoord", midTexCoord)
                .add("at_tangent", tangent)
                .add("mc_Entity", entityId)
                .build();

        VertexFormatBindingPlan plan = VertexFormatBindingPlan.from(irisLikeFormat);

        assertEquals(9, plan.slots().size());

        SlotBinding midTexSlot = plan.slots().get(6);
        assertEquals(BindingKind.CONSTANT_FALLBACK_FLOAT, midTexSlot.kind());
        assertFalse(midTexSlot.usesVertexArray());
        assertFalse(midTexSlot.integerAttribute());

        SlotBinding tangentSlot = plan.slots().get(7);
        assertEquals(BindingKind.CONSTANT_FALLBACK_FLOAT, tangentSlot.kind());
        assertFalse(tangentSlot.usesVertexArray());
        assertEquals(1.0f, tangentSlot.defaultX());
        assertEquals(0.0f, tangentSlot.defaultY());
        assertEquals(0.0f, tangentSlot.defaultZ());
        assertEquals(1.0f, tangentSlot.defaultW());

        SlotBinding entitySlot = plan.slots().get(8);
        assertEquals(BindingKind.CONSTANT_FALLBACK_INT, entitySlot.kind());
        assertFalse(entitySlot.usesVertexArray());
        assertTrue(entitySlot.integerAttribute());
    }

    @Test
    void rejectsVertexFormatWithoutPosition() {
        VertexFormat invalid = VertexFormat.builder()
                .add("Color", VertexFormatElement.COLOR)
                .add("UV0", VertexFormatElement.UV_0)
                .build();

        assertThrows(IllegalStateException.class, () -> VertexFormatBindingPlan.from(invalid));
    }
}
