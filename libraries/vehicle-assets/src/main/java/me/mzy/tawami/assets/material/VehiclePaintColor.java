package me.mzy.tawami.assets.material;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Named / hex paint colour selection for a spawned vehicle.
 *
 * <p>The selected color overrides the instance paint layer of two-layer
 * BeamNG paint materials (the {@code colorPaletteMap} stage) while preserving
 * the material's own paint mask, detail texture and layer order.</p>
 */
public final class VehiclePaintColor {
    private static final Map<String, RgbaColor> NAMED;

    static {
        Map<String, RgbaColor> colors = new LinkedHashMap<>();
        colors.put("white", new RgbaColor(1.0f, 1.0f, 1.0f, 1.0f));
        colors.put("black", new RgbaColor(0.04f, 0.04f, 0.04f, 1.0f));
        colors.put("gray", new RgbaColor(0.45f, 0.45f, 0.45f, 1.0f));
        colors.put("grey", colors.get("gray"));
        colors.put("silver", new RgbaColor(0.72f, 0.74f, 0.76f, 1.0f));
        colors.put("light_gray", colors.get("silver"));
        colors.put("lightgray", colors.get("silver"));
        colors.put("dark_gray", new RgbaColor(0.20f, 0.21f, 0.23f, 1.0f));
        colors.put("darkgray", colors.get("dark_gray"));
        colors.put("charcoal", new RgbaColor(0.16f, 0.17f, 0.19f, 1.0f));
        colors.put("red", new RgbaColor(0.86f, 0.08f, 0.08f, 1.0f));
        colors.put("dark_red", new RgbaColor(0.45f, 0.05f, 0.06f, 1.0f));
        colors.put("darkred", colors.get("dark_red"));
        colors.put("maroon", colors.get("dark_red"));
        colors.put("crimson", new RgbaColor(0.72f, 0.06f, 0.18f, 1.0f));
        colors.put("orange", new RgbaColor(0.95f, 0.45f, 0.05f, 1.0f));
        colors.put("gold", new RgbaColor(0.95f, 0.68f, 0.12f, 1.0f));
        colors.put("yellow", new RgbaColor(0.96f, 0.88f, 0.16f, 1.0f));
        colors.put("lime", new RgbaColor(0.50f, 0.84f, 0.16f, 1.0f));
        colors.put("green", new RgbaColor(0.12f, 0.55f, 0.20f, 1.0f));
        colors.put("dark_green", new RgbaColor(0.06f, 0.32f, 0.13f, 1.0f));
        colors.put("darkgreen", colors.get("dark_green"));
        colors.put("olive", new RgbaColor(0.42f, 0.46f, 0.16f, 1.0f));
        colors.put("mint", new RgbaColor(0.55f, 0.90f, 0.72f, 1.0f));
        colors.put("teal", new RgbaColor(0.05f, 0.48f, 0.48f, 1.0f));
        colors.put("turquoise", new RgbaColor(0.15f, 0.72f, 0.72f, 1.0f));
        colors.put("cyan", new RgbaColor(0.10f, 0.72f, 0.85f, 1.0f));
        colors.put("aqua", new RgbaColor(0.20f, 0.80f, 0.85f, 1.0f));
        colors.put("sky_blue", new RgbaColor(0.35f, 0.66f, 0.95f, 1.0f));
        colors.put("skyblue", colors.get("sky_blue"));
        colors.put("light_blue", new RgbaColor(0.42f, 0.62f, 0.95f, 1.0f));
        colors.put("lightblue", colors.get("light_blue"));
        colors.put("blue", new RgbaColor(0.08f, 0.25f, 0.78f, 1.0f));
        colors.put("navy", new RgbaColor(0.05f, 0.10f, 0.32f, 1.0f));
        colors.put("dark_blue", colors.get("navy"));
        colors.put("darkblue", colors.get("navy"));
        colors.put("indigo", new RgbaColor(0.28f, 0.16f, 0.62f, 1.0f));
        colors.put("purple", new RgbaColor(0.48f, 0.16f, 0.66f, 1.0f));
        colors.put("violet", new RgbaColor(0.58f, 0.30f, 0.82f, 1.0f));
        colors.put("lavender", new RgbaColor(0.74f, 0.62f, 0.90f, 1.0f));
        colors.put("magenta", new RgbaColor(0.82f, 0.12f, 0.66f, 1.0f));
        colors.put("pink", new RgbaColor(0.95f, 0.48f, 0.66f, 1.0f));
        colors.put("rose", new RgbaColor(0.86f, 0.34f, 0.48f, 1.0f));
        colors.put("coral", new RgbaColor(0.95f, 0.42f, 0.36f, 1.0f));
        colors.put("brown", new RgbaColor(0.42f, 0.24f, 0.12f, 1.0f));
        colors.put("bronze", new RgbaColor(0.62f, 0.38f, 0.16f, 1.0f));
        colors.put("copper", new RgbaColor(0.72f, 0.36f, 0.20f, 1.0f));
        colors.put("beige", new RgbaColor(0.86f, 0.78f, 0.62f, 1.0f));
        colors.put("cream", new RgbaColor(0.96f, 0.92f, 0.80f, 1.0f));
        colors.put("ivory", new RgbaColor(0.96f, 0.95f, 0.88f, 1.0f));
        colors.put("peach", new RgbaColor(0.96f, 0.68f, 0.50f, 1.0f));
        NAMED = Collections.unmodifiableMap(colors);
    }

    private VehiclePaintColor() {
    }

    /** Stable, user-facing color names for command suggestions. */
    public static List<String> colorNames() {
        return NAMED.keySet().stream().filter(name -> !name.equals("grey") && !name.contains("_")
                && !List.of("lightgray", "darkgray", "darkred", "darkgreen", "darkblue", "lightblue", "skyblue").contains(name))
                .toList();
    }

    /**
     * Parses a named or hex color ({@code #RRGGBB}, {@code #RGB},
     * {@code 0xRRGGBB} or bare {@code RRGGBB}). Returns null for blank or
     * malformed input.
     */
    public static RgbaColor parse(String raw) {
        if (raw == null) {
            return null;
        }
        String text = raw.trim();
        if (text.isEmpty()) {
            return null;
        }
        RgbaColor named = NAMED.get(text.toLowerCase(Locale.ROOT));
        if (named != null) {
            return named;
        }
        String hex = text;
        if (hex.startsWith("#")) {
            hex = hex.substring(1);
        } else if (hex.regionMatches(true, 0, "0x", 0, 2)) {
            hex = hex.substring(2);
        }
        if (hex.length() == 3 && isHex(hex)) {
            hex = "" + hex.charAt(0) + hex.charAt(0)
                    + hex.charAt(1) + hex.charAt(1)
                    + hex.charAt(2) + hex.charAt(2);
        }
        if (hex.length() != 6 || !isHex(hex)) {
            return null;
        }
        int rgb = Integer.parseInt(hex, 16);
        return new RgbaColor(
                ((rgb >> 16) & 0xFF) / 255.0f,
                ((rgb >> 8) & 0xFF) / 255.0f,
                (rgb & 0xFF) / 255.0f,
                1.0f
        );
    }

    /**
     * Canonical storage form: lowercase name for named colors or
     * {@code #rrggbb} for hex colors. Blank input stays blank; invalid input
     * returns null.
     */
    public static String canonical(String raw) {
        if (raw == null || raw.trim().isEmpty()) {
            return "";
        }
        String text = raw.trim();
        String lower = text.toLowerCase(Locale.ROOT);
        if (NAMED.containsKey(lower)) {
            return lower;
        }
        RgbaColor color = parse(text);
        if (color == null) {
            return null;
        }
        return String.format(Locale.ROOT, "#%02x%02x%02x",
                Math.round(color.r() * 255.0f),
                Math.round(color.g() * 255.0f),
                Math.round(color.b() * 255.0f));
    }

    /**
     * Applies an instance paint override to a two-layer flat-paint plan. The
     * override tints the plan's authored paint factor; non-paint plans and
     * null overrides are returned unchanged.
     */
    public static MaterialRenderPlan applyTo(MaterialRenderPlan plan, RgbaColor paintOverride) {
        if (plan == null || paintOverride == null || plan.flatPaint() == null) {
            return plan;
        }
        MaterialRenderPlan.FlatPaint flat = plan.flatPaint();
        RgbaColor base = flat.paintColor() == null ? RgbaColor.WHITE : flat.paintColor();
        RgbaColor tinted = new RgbaColor(
                clamp01(base.r() * paintOverride.r()),
                clamp01(base.g() * paintOverride.g()),
                clamp01(base.b() * paintOverride.b()),
                1.0f
        );
        return plan.withFlatPaint(new MaterialRenderPlan.FlatPaint(
                flat.maskPath(), tinted, flat.textureFactor(), flat.paintOnTop()));
    }

    private static boolean isHex(String value) {
        if (value == null || value.isEmpty()) {
            return false;
        }
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            boolean hex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
            if (!hex) {
                return false;
            }
        }
        return true;
    }

    private static float clamp01(float value) {
        return Float.isFinite(value) ? Math.max(0.0f, Math.min(1.0f, value)) : 0.0f;
    }
}
