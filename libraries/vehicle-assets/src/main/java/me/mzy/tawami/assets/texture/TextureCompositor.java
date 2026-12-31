package me.mzy.tawami.assets.texture;

/**
 * Composes a base-colour RGBA texture with a separate single-channel opacity
 * texture, producing one RGBA image for upload.
 *
 * <p><b>Alpha rule (BeamNG-appropriate)</b>: the opacity texture's meaningful
 * single channel -- the <em>red</em> channel, see the BC4/8-bit decode contract
 * in {@link DdsDecoder} -- <em>multiplies</em> the base image's alpha:
 *
 * <pre>out.a = round(base.a * opacity.r / 255)</pre>
 *
 * <p>Multiplication is chosen because it degenerates to a pure replace when the
 * base has no alpha of its own: a DXT1/BC1 diffuse decodes with alpha 255, so
 * {@code out.a} becomes exactly the opacity value, which is the classic BeamNG
 * cutout behaviour for a BC4 opacity map. When the diffuse does carry baked
 * alpha (BC3/DXT5), it is preserved and scaled rather than discarded.
 *
 * <p>The opacity channel is a mask, not a colour: no color-space conversion is
 * applied to it, and its own {@code srgb} flag is ignored. The result inherits
 * the base image's {@code srgb} flag. Material-level alpha factors are applied
 * later, at render time, not here.
 *
 * <p><b>Dimension mismatch</b>: the two textures must have identical
 * dimensions; otherwise this throws {@link IllegalArgumentException}. BeamNG
 * emits matching diffuse/opacity pairs per stage, and silently scaling one of
 * the pair would misalign cutout geometry, so mismatch is rejected rather than
 * guessed.
 */
public final class TextureCompositor {

    private static final float[] SRGB_TO_LINEAR = new float[256];
    private static final byte[] LINEAR_TO_SRGB = new byte[4097];
    static {
        for (int i = 0; i < SRGB_TO_LINEAR.length; i++) SRGB_TO_LINEAR[i] = srgbToLinear(i / 255f);
        for (int i = 0; i < LINEAR_TO_SRGB.length; i++) {
            LINEAR_TO_SRGB[i] = (byte) Math.round(linearToSrgb(i / 4096f) * 255f);
        }
    }

    private TextureCompositor() {
    }

    /**
     * Flattens a masked diffuse layer and a 3-slot {@code colorPaletteMap} paint layer.
     *
     * <p>Per BeamNG PBR 1.5 public material semantics, the palette map's R, G, B
     * channels weight Paint Slots 1, 2, and 3 respectively, and its Alpha channel
     * controls blend intensity over {@code base} (the layer's native paint factor).
     * When {@code palette} is null, falls back to uniform primary paint.
     */
    public static DecodedImage composeFlatPaint(DecodedImage texture, DecodedImage mask, DecodedImage palette,
                                                float p1R, float p1G, float p1B,
                                                float p2R, float p2G, float p2B,
                                                float p3R, float p3G, float p3B,
                                                float baseR, float baseG, float baseB,
                                                float factorR, float factorG, float factorB,
                                                boolean paintOnTop) {
        if (palette == null) {
            return composeFlatPaint(texture, mask, p1R, p1G, p1B, factorR, factorG, factorB, paintOnTop);
        }
        byte[] pixels = texture.pixelData();
        byte[] masks = mask.pixelData();
        byte[] palettes = palette.pixelData();
        byte[] out = new byte[pixels.length];
        int width = texture.width(), height = texture.height();
        boolean sameSizeMask = width == mask.width() && height == mask.height();
        boolean sameSizePalette = width == palette.width() && height == palette.height();
        boolean srgb = texture.isSrgb();
        MaskSpan maskRows = new MaskSpan(), maskCols = new MaskSpan();
        MaskSpan palRows = new MaskSpan(), palCols = new MaskSpan();
        float[] rgba = new float[4];
        for (int y = 0; y < height; y++) {
            if (!sameSizeMask) maskRows.set(y, height, mask.height());
            if (!sameSizePalette) palRows.set(y, height, palette.height());
            for (int x = 0; x < width; x++) {
                int i = (y * width + x) * 4;
                float coverage;
                if (sameSizeMask) {
                    coverage = (masks[i] & 255) / 255f;
                } else {
                    maskCols.set(x, width, mask.width());
                    coverage = sampleMask(masks, mask.width(), maskCols, maskRows);
                }
                if (!paintOnTop) coverage *= (pixels[i + 3] & 255) / 255f;
                float paintWeight = paintOnTop ? coverage : 1f - coverage;

                float pr, pg, pb, pa;
                if (sameSizePalette) {
                    pr = (palettes[i] & 255) / 255f;
                    pg = (palettes[i + 1] & 255) / 255f;
                    pb = (palettes[i + 2] & 255) / 255f;
                    pa = (palettes[i + 3] & 255) / 255f;
                } else {
                    palCols.set(x, width, palette.width());
                    sampleRgba(palettes, palette.width(), palCols, palRows, rgba);
                    pr = rgba[0];
                    pg = rgba[1];
                    pb = rgba[2];
                    pa = rgba[3];
                }

                float sum = pr + pg + pb;
                float w1, w2, w3, wBase;
                if (sum > 1f) {
                    float inv = 1f / sum;
                    w1 = pr * inv;
                    w2 = pg * inv;
                    w3 = pb * inv;
                    wBase = 0f;
                } else {
                    w1 = pr;
                    w2 = pg;
                    w3 = pb;
                    wBase = 1f - sum;
                }
                float mixedR = w1 * p1R + w2 * p2R + w3 * p3R + wBase * baseR;
                float mixedG = w1 * p1G + w2 * p2G + w3 * p3G + wBase * baseG;
                float mixedB = w1 * p1B + w2 * p2B + w3 * p3B + wBase * baseB;

                float effR = baseR * (1f - pa) + mixedR * pa;
                float effG = baseG * (1f - pa) + mixedG * pa;
                float effB = baseB * (1f - pa) + mixedB * pa;

                out[i] = blend(pixels[i], srgb, effR, factorR, paintWeight);
                out[i + 1] = blend(pixels[i + 1], srgb, effG, factorG, paintWeight);
                out[i + 2] = blend(pixels[i + 2], srgb, effB, factorB, paintWeight);
                out[i + 3] = (byte) 255;
            }
        }
        return DecodedImage.ofOwned(texture.width(), texture.height(), out, texture.isSrgb());
    }

    /** Flatten a masked diffuse layer and opaque flat paint, keeping coverage opaque.
     * Factors and blending are linear; sRGB texture channels are decoded/encoded around the blend.
     * The mask is data and is never gamma corrected. Inputs remain unchanged.
     */
    public static DecodedImage composeFlatPaint(DecodedImage texture, DecodedImage mask,
                                                float paintR, float paintG, float paintB,
                                                float factorR, float factorG, float factorB,
                                                boolean paintOnTop) {
        byte[] pixels = texture.pixelData();
        byte[] masks = mask.pixelData();
        byte[] out = new byte[pixels.length];
        int width = texture.width(), height = texture.height();
        boolean sameSize = width == mask.width() && height == mask.height();
        boolean srgb = texture.isSrgb();
        MaskSpan rows = new MaskSpan(), columns = new MaskSpan();
        for (int y = 0; y < height; y++) {
            if (!sameSize) rows.set(y, height, mask.height());
            for (int x = 0; x < width; x++) {
                int i = (y * width + x) * 4;
                float coverage;
                if (sameSize) {
                    coverage = (masks[i] & 255) / 255f;
                } else {
                    columns.set(x, width, mask.width());
                    coverage = sampleMask(masks, mask.width(), columns, rows);
                }
                if (!paintOnTop) coverage *= (pixels[i + 3] & 255) / 255f;
                float paintWeight = paintOnTop ? coverage : 1f - coverage;
                out[i] = blend(pixels[i], srgb, paintR, factorR, paintWeight);
                out[i + 1] = blend(pixels[i + 1], srgb, paintG, factorG, paintWeight);
                out[i + 2] = blend(pixels[i + 2], srgb, paintB, factorB, paintWeight);
                out[i + 3] = (byte) 255;
            }
        }
        return DecodedImage.ofOwned(texture.width(), texture.height(), out, texture.isSrgb());
    }

    private static float srgbToLinear(float value) {
        return value <= 0.04045f ? value / 12.92f : (float) Math.pow((value + 0.055f) / 1.055f, 2.4);
    }

    private static byte blend(byte channel, boolean srgb, float paint, float factor, float weight) {
        float color = srgb ? SRGB_TO_LINEAR[channel & 255] : (channel & 255) / 255f;
        color = paint * weight + color * factor * (1f - weight);
        color = Math.max(0f, Math.min(1f, color));
        return srgb ? LINEAR_TO_SRGB[Math.round(color * 4096f)] : (byte) Math.round(color * 255f);
    }

    /** Reusable texel neighbors and linear filter weight along one mask axis. */
    private static final class MaskSpan {
        int first, second;
        float fraction;

        void set(int index, int size, int maskSize) {
            // Keep the original normalized-UV rounding and repeat wrap at both edges.
            float coordinate = (index + 0.5f) / size * maskSize - 0.5f;
            int lower = (int) Math.floor(coordinate);
            first = lower >= 0 && lower < maskSize ? lower : Math.floorMod(lower, maskSize);
            second = first + 1 == maskSize ? 0 : first + 1;
            fraction = coordinate - lower;
        }
    }

    private static float sampleMask(byte[] pixels, int width, MaskSpan columns, MaskSpan rows) {
        int topRow = rows.first * width, bottomRow = rows.second * width;
        float fx = columns.fraction, fy = rows.fraction;
        float top = (pixels[(topRow + columns.first) * 4] & 255) * (1f - fx)
                + (pixels[(topRow + columns.second) * 4] & 255) * fx;
        float bottom = (pixels[(bottomRow + columns.first) * 4] & 255) * (1f - fx)
                + (pixels[(bottomRow + columns.second) * 4] & 255) * fx;
        return (top * (1f - fy) + bottom * fy) / 255f;
    }

    private static void sampleRgba(byte[] pixels, int width, MaskSpan columns, MaskSpan rows, float[] out) {
        int topRow = rows.first * width, bottomRow = rows.second * width;
        int i00 = (topRow + columns.first) * 4;
        int i10 = (topRow + columns.second) * 4;
        int i01 = (bottomRow + columns.first) * 4;
        int i11 = (bottomRow + columns.second) * 4;
        float fx = columns.fraction, fy = rows.fraction;
        float invFx = 1f - fx, invFy = 1f - fy;
        for (int c = 0; c < 4; c++) {
            float top = (pixels[i00 + c] & 255) * invFx + (pixels[i10 + c] & 255) * fx;
            float bottom = (pixels[i01 + c] & 255) * invFx + (pixels[i11 + c] & 255) * fx;
            out[c] = (top * invFy + bottom * fy) / 255f;
        }
    }

    private static float linearToSrgb(float value) {
        return value <= 0.0031308f ? value * 12.92f : 1.055f * (float) Math.pow(value, 1.0 / 2.4) - 0.055f;
    }

    /**
     * Composes {@code base} with {@code opacity} into a new RGBA image. The
     * inputs are not modified and may be released by the caller afterwards.
     *
     * @param base    base-colour RGBA texture
     * @param opacity single-channel opacity texture
     * @return a new image with {@code rgb} from {@code base} and
     *         {@code a = round(base.a * opacity.r / 255)}
     * @throws NullPointerException     if either argument is null
     * @throws IllegalArgumentException if the dimensions differ
     */
    public static DecodedImage composeBaseWithOpacity(DecodedImage base, DecodedImage opacity) {
        return composeBaseWithOpacity(base, opacity, false);
    }

    /**
     * As {@link #composeBaseWithOpacity(DecodedImage, DecodedImage)}, optionally
     * premultiplying {@code rgb} by the mask.
     *
     * <p>{@code premultiplyRgb} is for a material whose BeamNG {@code translucentBlendOp}
     * is {@code PreMulAlpha}: that mode blends with {@code (ONE, ONE_MINUS_SRC_ALPHA)},
     * which weights the source rgb by nothing, so the rgb has to arrive already scaled
     * by the effective alpha. Scaling only the alpha would leave the mask's soft parts
     * adding full-strength colour — the mask's antialiased edge would glow.
     *
     * @param premultiplyRgb scale {@code rgb} by the mask as well as the alpha
     */
    public static DecodedImage composeBaseWithOpacity(DecodedImage base, DecodedImage opacity,
                                                      boolean premultiplyRgb) {
        if (base.width() != opacity.width() || base.height() != opacity.height()) {
            throw new IllegalArgumentException("diffuse/opacity dimension mismatch: " + base.width() + "x" + base.height()
                    + " vs " + opacity.width() + "x" + opacity.height());
        }
        byte[] basePixels = base.pixelData();
        byte[] opacityPixels = opacity.pixelData();
        byte[] out = new byte[basePixels.length];
        for (int i = 0; i < basePixels.length; i += 4) {
            int opacityValue = opacityPixels[i] & 0xFF;
            int rgbScale = premultiplyRgb ? opacityValue : 255;
            out[i] = (byte) (((basePixels[i] & 0xFF) * rgbScale + 127) / 255);
            out[i + 1] = (byte) (((basePixels[i + 1] & 0xFF) * rgbScale + 127) / 255);
            out[i + 2] = (byte) (((basePixels[i + 2] & 0xFF) * rgbScale + 127) / 255);
            int baseAlpha = basePixels[i + 3] & 0xFF;
            out[i + 3] = (byte) ((baseAlpha * opacityValue + 127) / 255);
        }
        return DecodedImage.ofOwned(base.width(), base.height(), out, base.isSrgb());
    }

    /**
     * Composes the opacity mask over flat white, for a material that has no
     * base-colour texture at all. BeamNG's stock grille materials are exactly this
     * shape: a flat {@code baseColorFactor} for the colour plus an {@code opacityMap}
     * for the holes, and no {@code baseColorMap} anywhere in the material.
     *
     * <p>White is the identity for the colour, so the plan's factor tints the result
     * unchanged; what matters is that the pattern rides on the <em>alpha</em> the
     * cutout shader tests, exactly as it does for a textured material. Without this
     * there is nothing for that test to read and the part draws as an unbroken panel.
     *
     * @param opacity single-channel opacity texture
     * @return a new image with white {@code rgb} and {@code a = opacity.r}
     */
    public static DecodedImage composeWhiteWithOpacity(DecodedImage opacity) {
        return composeWhiteWithOpacity(opacity, false);
    }

    /**
     * As {@link #composeWhiteWithOpacity(DecodedImage)}, optionally premultiplying the
     * white by the mask — premultiplied white <em>is</em> the mask, so the rgb becomes
     * the mask value rather than 255. See the base-composite overload for why.
     */
    public static DecodedImage composeWhiteWithOpacity(DecodedImage opacity, boolean premultiplyRgb) {
        byte[] opacityPixels = opacity.pixelData();
        byte[] out = new byte[opacityPixels.length];
        for (int i = 0; i < out.length; i += 4) {
            int mask = opacityPixels[i] & 0xFF;
            byte channel = (byte) (premultiplyRgb ? mask : 0xFF);
            out[i] = channel;
            out[i + 1] = channel;
            out[i + 2] = channel;
            // The mask's own srgb flag is ignored, as it is for the base-composite path:
            // the channel is coverage, not colour.
            out[i + 3] = opacityPixels[i];
        }
        return DecodedImage.ofOwned(opacity.width(), opacity.height(), out, opacity.isSrgb());
    }
}
