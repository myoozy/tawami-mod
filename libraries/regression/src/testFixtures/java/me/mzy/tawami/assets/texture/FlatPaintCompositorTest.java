package me.mzy.tawami.assets.texture;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class FlatPaintCompositorTest {
    private DecodedImage pixels(boolean srgb, int... red) {
        byte[] bytes = new byte[red.length * 4];
        for (int i = 0; i < red.length; i++) {
            bytes[i * 4] = bytes[i * 4 + 1] = bytes[i * 4 + 2] = (byte) red[i];
            bytes[i * 4 + 3] = (byte) 255;
        }
        return DecodedImage.of(red.length, 1, bytes, srgb);
    }

    private DecodedImage compose(DecodedImage texture, DecodedImage mask, boolean onTop) {
        return TextureCompositor.composeFlatPaint(texture, mask, 1, 1, 1, 1, 1, 1, onTop);
    }

    @Test
    void maskRevealsPaintOrTrimAccordingToLayerOrderAndAlwaysStaysOpaque() {
        DecodedImage texture = pixels(false, 40, 40);
        DecodedImage mask = pixels(true, 0, 255);
        assertEquals(0xFFFFFFFF, compose(texture, mask, false).getPixelRgba(0, 0));
        assertEquals(0xFF282828, compose(texture, mask, false).getPixelRgba(1, 0));
        assertEquals(0xFF282828, compose(texture, mask, true).getPixelRgba(0, 0));
        assertEquals(0xFFFFFFFF, compose(texture, mask, true).getPixelRgba(1, 0));
        assertEquals(0xFF282828, texture.getPixelRgba(0, 0));
    }

    @Test
    void halfCoverageBlendsInLinearLightAndTreatsMaskAsData() {
        DecodedImage result = compose(pixels(true, 0), pixels(true, 128), true);
        assertEquals(0xFFBCBCBC, result.getPixelRgba(0, 0));
        assertTrue(result.isSrgb());
    }

    @Test
    void repeatWrapFiltersBothAxesAndPreservesLayerOrder() {
        DecodedImage black = DecodedImage.of(4, 4, new byte[4 * 4 * 4], false);
        byte[] data = new byte[2 * 2 * 4];
        data[0] = (byte) 255;
        DecodedImage mask = DecodedImage.of(2, 2, data, false);
        DecodedImage result = compose(black, mask, true);
        // The upper left mask texel contributes 3/4 or 1/4 along each axis.
        assertEquals(143, result.getPixelRgba(0, 0) & 255);
        assertEquals(48, result.getPixelRgba(3, 0) & 255);
        assertEquals(48, result.getPixelRgba(0, 3) & 255);
        assertEquals(16, result.getPixelRgba(3, 3) & 255);
        assertEquals(0xffffffff, compose(black, mask, false).getPixelRgba(0, 0));
    }

    @Test
    void oddWidthUsesFilteredMaskTimesTrimAlphaWhenPaintIsUnderneath() {
        byte[] data = new byte[3 * 4];
        data[3] = data[7] = data[11] = (byte) 128;
        DecodedImage trim = DecodedImage.of(3, 1, data, false);
        DecodedImage mask = pixels(true, 0, 255);
        DecodedImage result = compose(trim, mask, false);

        // Repeat wrapping gives coverage 1/6, 1/2, 5/6 before applying trim alpha.
        assertEquals(0xffeaeaea, result.getPixelRgba(0, 0));
        assertEquals(0xffbfbfbf, result.getPixelRgba(1, 0));
        assertEquals(0xff949494, result.getPixelRgba(2, 0));
    }

    @Test
    void lowerResolutionMaskUsesNormalizedUvAndLinearFiltering() {
        DecodedImage result = compose(pixels(false, 0, 0, 0, 0), pixels(false, 0, 255), true);
        assertEquals(64, result.getPixelRgba(0, 0) & 255);
        assertEquals(64, result.getPixelRgba(1, 0) & 255);
        assertEquals(191, result.getPixelRgba(2, 0) & 255);
        assertEquals(191, result.getPixelRgba(3, 0) & 255);
    }
}
