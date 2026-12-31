package me.mzy.tawami.visuals.render;

import org.junit.jupiter.api.Test;
import org.lwjgl.opengl.GL11;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

class SkinningVertexLayoutTest {

    @Test
    void rigInputLayoutComputesContiguousOffsetsAndStride() {
        SkinningVertexLayout layout = SkinningVertexLayout.RIG_INPUT;
        assertEquals(52, layout.strideBytes());
        assertEquals(0, layout.attribute(SkinningVertexLayout.ATTR_RIG_WEIGHTS).offsetBytes());
        assertEquals(4, layout.attribute(SkinningVertexLayout.ATTR_RIG_WEIGHTS).components());
        assertEquals(16, layout.attribute(SkinningVertexLayout.ATTR_RIG_NORMALS).offsetBytes());
        assertEquals(32, layout.attribute(SkinningVertexLayout.ATTR_RIG_OFFSETS).offsetBytes());
        assertEquals(48, layout.attribute(SkinningVertexLayout.ATTR_RIG_VZ).offsetBytes());
        assertEquals(1, layout.attribute(SkinningVertexLayout.ATTR_RIG_VZ).components());
    }

    @Test
    void transformOutputLayoutMatchesVaryingsAndInterleavedStride() {
        SkinningVertexLayout layout = SkinningVertexLayout.TRANSFORM_OUTPUT;
        assertEquals(24, layout.strideBytes());
        assertEquals(0, layout.attribute(SkinningVertexLayout.VARYING_POSITION).offsetBytes());
        assertEquals(12, layout.attribute(SkinningVertexLayout.VARYING_NORMAL).offsetBytes());
        assertArrayEquals(
                new String[]{SkinningVertexLayout.VARYING_POSITION, SkinningVertexLayout.VARYING_NORMAL},
                layout.attributeNames()
        );
    }

    @Test
    void staticUvLayoutIsCompactTwoFloats() {
        SkinningVertexLayout layout = SkinningVertexLayout.STATIC_UV;
        assertEquals(8, layout.strideBytes());
        assertEquals(0, layout.attribute(SkinningVertexLayout.ATTR_UV0).offsetBytes());
        assertEquals(2, layout.attribute(SkinningVertexLayout.ATTR_UV0).components());
    }

    @Test
    void validatesBufferSizeOverflowAndInvalidDefinitions() {
        assertEquals(240, SkinningVertexLayout.TRANSFORM_OUTPUT.bufferSizeBytesExact(10));
        assertThrows(ArithmeticException.class,
                () -> SkinningVertexLayout.RIG_INPUT.bufferSizeBytesExact(Integer.MAX_VALUE));
        assertThrows(IllegalArgumentException.class,
                () -> SkinningVertexLayout.RIG_INPUT.bufferSizeBytesExact(-1));
        assertThrows(IllegalArgumentException.class,
                () -> SkinningVertexLayout.RIG_INPUT.attribute("missing"));
        assertThrows(IllegalArgumentException.class, () -> SkinningVertexLayout.builder()
                .floatVec("dup", 3)
                .floatVec("dup", 3));
        assertThrows(IllegalArgumentException.class, () -> SkinningVertexLayout.builder()
                .add("bad", 5, GL11.GL_FLOAT, false));
        assertThrows(IllegalStateException.class, () -> SkinningVertexLayout.builder().build());
    }
}
