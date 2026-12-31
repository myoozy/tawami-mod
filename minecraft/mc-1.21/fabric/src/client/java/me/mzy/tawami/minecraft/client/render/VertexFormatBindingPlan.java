package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.visuals.render.SkinningVertexLayout;
import net.minecraft.client.render.OverlayTexture;
import net.minecraft.client.render.VertexFormat;
import net.minecraft.client.render.VertexFormatElement;
import org.lwjgl.opengl.GL15;
import org.lwjgl.opengl.GL20;
import org.lwjgl.opengl.GL30;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Objects;

/**
 * Pure, deterministic binding plan derived from a Minecraft {@link VertexFormat}.
 *
 * <p>Rather than hardcoding {@code VertexFormats.POSITION_COLOR_TEXTURE_OVERLAY_LIGHT_NORMAL}
 * or hijacking a Minecraft {@code VertexBuffer}'s private VAO, the skinning pipeline
 * inspects the active {@code ShaderProgram}'s {@link VertexFormat} at draw time and
 * builds/caches one VAO per distinct format using this plan. Unknown or mod-injected
 * attributes (such as Iris's {@code at_tangent}, {@code mc_midTexCoord}, or
 * {@code mc_entity}) are explicitly disabled and given safe constant defaults.</p>
 */
final class VertexFormatBindingPlan {

    enum BindingKind {
        SKINNED_POSITION,
        SKINNED_NORMAL,
        STATIC_UV0,
        CONSTANT_COLOR,
        CONSTANT_OVERLAY,
        DYNAMIC_LIGHT,
        CONSTANT_FALLBACK_FLOAT,
        CONSTANT_FALLBACK_INT
    }

    record SlotBinding(
            int attributeIndex,
            String attributeName,
            VertexFormatElement element,
            BindingKind kind,
            boolean integerAttribute,
            float defaultX,
            float defaultY,
            float defaultZ,
            float defaultW
    ) {
        boolean usesVertexArray() {
            return kind == BindingKind.SKINNED_POSITION
                    || kind == BindingKind.SKINNED_NORMAL
                    || kind == BindingKind.STATIC_UV0;
        }
    }

    private final List<SlotBinding> slots;
    private final SlotBinding lightSlot;

    private VertexFormatBindingPlan(List<SlotBinding> slots, SlotBinding lightSlot) {
        this.slots = List.copyOf(slots);
        this.lightSlot = lightSlot;
    }

    static VertexFormatBindingPlan from(VertexFormat format) {
        Objects.requireNonNull(format, "VertexFormat must not be null");
        List<VertexFormatElement> elements = format.getElements();
        List<String> names = format.getAttributeNames();
        List<SlotBinding> slots = new ArrayList<>(elements.size());

        boolean hasPosition = false;
        SlotBinding lightSlot = null;

        for (int index = 0; index < elements.size(); index++) {
            VertexFormatElement element = elements.get(index);
            String name = index < names.size() ? names.get(index) : "";
            SlotBinding slot = classifySlot(index, name, element);
            slots.add(slot);
            if (slot.kind() == BindingKind.SKINNED_POSITION) {
                hasPosition = true;
            } else if (slot.kind() == BindingKind.DYNAMIC_LIGHT && lightSlot == null) {
                lightSlot = slot;
            }
        }

        if (!hasPosition) {
            throw new IllegalStateException("Shader VertexFormat is missing required POSITION element: " + format);
        }

        return new VertexFormatBindingPlan(slots, lightSlot);
    }

    private static SlotBinding classifySlot(int index, String name, VertexFormatElement element) {
        if (element.equals(VertexFormatElement.POSITION) || element.usage() == VertexFormatElement.Usage.POSITION) {
            return new SlotBinding(index, name, element, BindingKind.SKINNED_POSITION, false, 0, 0, 0, 1);
        }
        if (element.equals(VertexFormatElement.NORMAL) || element.usage() == VertexFormatElement.Usage.NORMAL) {
            return new SlotBinding(index, name, element, BindingKind.SKINNED_NORMAL, false, 0, 1, 0, 0);
        }
        if (element.equals(VertexFormatElement.UV_0)
                || (element.usage() == VertexFormatElement.Usage.UV && element.uvIndex() == 0)) {
            return new SlotBinding(index, name, element, BindingKind.STATIC_UV0, false, 0, 0, 0, 0);
        }
        if (element.equals(VertexFormatElement.COLOR) || element.usage() == VertexFormatElement.Usage.COLOR) {
            return new SlotBinding(index, name, element, BindingKind.CONSTANT_COLOR, false, 1, 1, 1, 1);
        }
        if (element.equals(VertexFormatElement.UV_1)
                || (element.usage() == VertexFormatElement.Usage.UV && element.uvIndex() == 1)) {
            boolean isInt = element.type() != VertexFormatElement.ComponentType.FLOAT;
            int defaultU = OverlayTexture.DEFAULT_UV & 0xFFFF;
            int defaultV = (OverlayTexture.DEFAULT_UV >>> 16) & 0xFFFF;
            return new SlotBinding(index, name, element, BindingKind.CONSTANT_OVERLAY, isInt, defaultU, defaultV, 0, 0);
        }
        if (element.equals(VertexFormatElement.UV_2)
                || (element.usage() == VertexFormatElement.Usage.UV && element.uvIndex() == 2)) {
            boolean isInt = element.type() != VertexFormatElement.ComponentType.FLOAT;
            return new SlotBinding(index, name, element, BindingKind.DYNAMIC_LIGHT, isInt, 0, 0, 0, 0);
        }

        // Unknown / mod-injected attribute (e.g. Iris at_tangent, mc_midTexCoord, mc_entity).
        String lowerName = name == null ? "" : name.toLowerCase(Locale.ROOT);
        if (lowerName.contains("tangent")) {
            return new SlotBinding(index, name, element, BindingKind.CONSTANT_FALLBACK_FLOAT, false, 1, 0, 0, 1);
        }
        boolean isFloatType = element.type() == VertexFormatElement.ComponentType.FLOAT;
        if (isFloatType) {
            return new SlotBinding(index, name, element, BindingKind.CONSTANT_FALLBACK_FLOAT, false, 0, 0, 0, 0);
        }
        return new SlotBinding(index, name, element, BindingKind.CONSTANT_FALLBACK_INT, true, 0, 0, 0, 0);
    }

    List<SlotBinding> slots() {
        return slots;
    }

    SlotBinding lightSlot() {
        return lightSlot;
    }

    /**
     * Configures the currently bound VAO with array bindings for skinned position/normal,
     * static UV0, and the shared element array buffer, while explicitly disabling
     * constant/unknown attribute arrays.
     */
    void configureBoundVao(int skinnedPosNormVbo, int staticUvVbo, int elementBuffer) {
        GL15.glBindBuffer(GL15.GL_ELEMENT_ARRAY_BUFFER, elementBuffer);

        boolean boundPosNorm = false;
        for (SlotBinding slot : slots) {
            if (slot.kind() == BindingKind.SKINNED_POSITION || slot.kind() == BindingKind.SKINNED_NORMAL) {
                if (!boundPosNorm) {
                    GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, skinnedPosNormVbo);
                    boundPosNorm = true;
                }
                String varyingName = slot.kind() == BindingKind.SKINNED_POSITION
                        ? SkinningVertexLayout.VARYING_POSITION
                        : SkinningVertexLayout.VARYING_NORMAL;
                SkinningVertexLayout.TRANSFORM_OUTPUT.bindAttribute(slot.attributeIndex(), varyingName);
            }
        }

        boolean boundUv = false;
        for (SlotBinding slot : slots) {
            if (slot.kind() == BindingKind.STATIC_UV0) {
                if (!boundUv) {
                    GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, staticUvVbo);
                    boundUv = true;
                }
                SkinningVertexLayout.STATIC_UV.bindAttribute(slot.attributeIndex(), SkinningVertexLayout.ATTR_UV0);
            } else if (!slot.usesVertexArray()) {
                GL20.glDisableVertexAttribArray(slot.attributeIndex());
            }
        }

        GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, 0);
    }

    /**
     * Sets generic constant vertex attribute values on the current GL context
     * before issuing a draw call. Generic attribute values are context state
     * (not VAO state), so setting them per draw makes rendering immune to
     * external GL state changes from Minecraft or shader mods.
     */
    void applyConstantAttributes(int packedLight) {
        int blockLight = packedLight & 0xFFFF;
        int skyLight = (packedLight >>> 16) & 0xFFFF;
        for (SlotBinding slot : slots) {
            if (slot.usesVertexArray()) {
                continue;
            }
            int idx = slot.attributeIndex();
            switch (slot.kind()) {
                case CONSTANT_COLOR, CONSTANT_FALLBACK_FLOAT ->
                        GL20.glVertexAttrib4f(idx, slot.defaultX(), slot.defaultY(), slot.defaultZ(), slot.defaultW());
                case CONSTANT_OVERLAY -> {
                    if (slot.integerAttribute()) {
                        GL30.glVertexAttribI2i(idx, (int) slot.defaultX(), (int) slot.defaultY());
                    } else {
                        GL20.glVertexAttrib2f(idx, slot.defaultX(), slot.defaultY());
                    }
                }
                case DYNAMIC_LIGHT -> {
                    if (slot.integerAttribute()) {
                        GL30.glVertexAttribI2i(idx, blockLight, skyLight);
                    } else {
                        GL20.glVertexAttrib2f(idx, blockLight, skyLight);
                    }
                }
                case CONSTANT_FALLBACK_INT -> GL30.glVertexAttribI4i(idx, 0, 0, 0, 0);
                default -> {
                    // Array-backed attributes are handled in configureBoundVao.
                }
            }
        }
    }
}
