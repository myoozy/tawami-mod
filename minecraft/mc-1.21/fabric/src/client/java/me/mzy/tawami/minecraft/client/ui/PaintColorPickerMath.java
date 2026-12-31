package me.mzy.tawami.minecraft.client.ui;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pure-Java HSV/RGB conversion and config-list filtering helpers used by
 * {@link VehiclePickerScreen}.
 */
public final class PaintColorPickerMath {
    private PaintColorPickerMath() {
    }

    /**
     * Converts HSV components in {@code [0, 1]} to an opaque {@code 0xFFRRGGBB}
     * ARGB color.
     */
    public static int hsvToArgb(float h, float s, float v) {
        float hue = clamp01(h);
        if (hue >= 1.0f) {
            hue = 0.0f;
        }
        float sat = clamp01(s);
        float val = clamp01(v);

        float sector = hue * 6.0f;
        int i = (int) Math.floor(sector);
        float f = sector - i;
        float p = val * (1.0f - sat);
        float q = val * (1.0f - sat * f);
        float t = val * (1.0f - sat * (1.0f - f));

        float r;
        float g;
        float b;
        switch (i % 6) {
            case 0 -> {
                r = val;
                g = t;
                b = p;
            }
            case 1 -> {
                r = q;
                g = val;
                b = p;
            }
            case 2 -> {
                r = p;
                g = val;
                b = t;
            }
            case 3 -> {
                r = p;
                g = q;
                b = val;
            }
            case 4 -> {
                r = t;
                g = p;
                b = val;
            }
            default -> {
                r = val;
                g = p;
                b = q;
            }
        }
        int ri = Math.round(clamp01(r) * 255.0f);
        int gi = Math.round(clamp01(g) * 255.0f);
        int bi = Math.round(clamp01(b) * 255.0f);
        return 0xFF000000 | (ri << 16) | (gi << 8) | bi;
    }

    /**
     * Converts RGB components in {@code [0, 1]} to {@code [h, s, v]} in
     * {@code [0, 1]}. Preserves {@code fallbackHue} for achromatic colors.
     */
    public static float[] rgbToHsv(float r, float g, float b, float fallbackHue) {
        float cr = clamp01(r);
        float cg = clamp01(g);
        float cb = clamp01(b);
        float max = Math.max(cr, Math.max(cg, cb));
        float min = Math.min(cr, Math.min(cg, cb));
        float delta = max - min;

        float v = max;
        float s = max <= 1e-6f ? 0.0f : delta / max;
        float h;
        if (delta <= 1e-6f) {
            h = clamp01(fallbackHue);
        } else if (max == cr) {
            h = ((cg - cb) / delta) / 6.0f;
            if (h < 0.0f) {
                h += 1.0f;
            }
        } else if (max == cg) {
            h = (((cb - cr) / delta) + 2.0f) / 6.0f;
        } else {
            h = (((cr - cg) / delta) + 4.0f) / 6.0f;
        }
        return new float[] { clamp01(h), clamp01(s), clamp01(v) };
    }

    /** Formats an ARGB integer as lowercase {@code #rrggbb}. */
    public static String toHex(int argb) {
        return String.format(Locale.ROOT, "#%06x", argb & 0xFFFFFF);
    }

    /**
     * Returns the visible configuration list for the vehicle detail screen:
     * only real {@code .pc} entries, omitting any blank synthetic default row.
     */
    public static List<String> visibleConfigs(List<String> pcFiles) {
        if (pcFiles == null || pcFiles.isEmpty()) {
            return List.of();
        }
        List<String> result = new ArrayList<>(pcFiles.size());
        for (String pc : pcFiles) {
            if (pc != null && !pc.isBlank()) {
                result.add(pc);
            }
        }
        return List.copyOf(result);
    }

    private static float clamp01(float value) {
        if (!Float.isFinite(value)) {
            return 0.0f;
        }
        return Math.max(0.0f, Math.min(1.0f, value));
    }
}
