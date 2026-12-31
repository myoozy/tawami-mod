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

    /** Three-slot vehicle paint override corresponding to R, G, B channels of {@code colorPaletteMap}. */
    public record PaintPalette(RgbaColor primary, RgbaColor secondary, RgbaColor tertiary) {
        public static final PaintPalette EMPTY = new PaintPalette(null, null, null);

        public static PaintPalette ofPrimary(RgbaColor primary) {
            return primary == null ? EMPTY : new PaintPalette(primary, null, null);
        }

        public boolean isEmpty() {
            return primary == null && secondary == null && tertiary == null;
        }

        public RgbaColor slot(int index) {
            return switch (index) {
                case 0 -> primary;
                case 1 -> secondary;
                case 2 -> tertiary;
                default -> null;
            };
        }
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
     * Canonical storage form for either a single paint color or up to three
     * comma-separated paint slots ({@code slot1[,slot2[,slot3]]}). Each non-blank
     * slot is normalized to a lowercase color name or {@code #rrggbb}. Trailing
     * blank slots are trimmed; blank input stays blank; invalid input returns null.
     */
    public static String canonical(String raw) {
        if (raw == null || raw.trim().isEmpty()) {
            return "";
        }
        String text = raw.trim();
        if (!text.contains(",")) {
            return canonicalSingle(text);
        }
        String[] parts = text.split(",", -1);
        if (parts.length > 3) {
            return null;
        }
        String[] normalized = new String[3];
        for (int i = 0; i < 3; i++) {
            String part = i < parts.length ? parts[i] : "";
            String single = canonicalSingle(part);
            if (single == null) {
                return null;
            }
            normalized[i] = single;
        }
        return joinPaletteSlots(normalized[0], normalized[1], normalized[2]);
    }

    /**
     * Canonicalizes three individual paint slot inputs into the compact storage
     * string ({@code ""}, {@code "c1"}, {@code "c1,c2"}, or {@code "c1,c2,c3"}).
     * Returns null if any slot is invalid.
     */
    public static String canonicalPalette(String slot1, String slot2, String slot3) {
        String c1 = canonicalSingle(slot1);
        String c2 = canonicalSingle(slot2);
        String c3 = canonicalSingle(slot3);
        if (c1 == null || c2 == null || c3 == null) {
            return null;
        }
        return joinPaletteSlots(c1, c2, c3);
    }

    /**
     * Parses a 1-to-3-slot comma-separated paint string into a {@link PaintPalette}.
     * Blank or malformed slots become {@code null} (leaving that slot at default).
     */
    public static PaintPalette parsePalette(String raw) {
        if (raw == null || raw.trim().isEmpty()) {
            return PaintPalette.EMPTY;
        }
        String[] parts = raw.split(",", -1);
        RgbaColor c1 = parts.length > 0 ? parse(parts[0]) : null;
        RgbaColor c2 = parts.length > 1 ? parse(parts[1]) : null;
        RgbaColor c3 = parts.length > 2 ? parse(parts[2]) : null;
        if (c1 == null && c2 == null && c3 == null) {
            return PaintPalette.EMPTY;
        }
        return new PaintPalette(c1, c2, c3);
    }

    private static String canonicalSingle(String raw) {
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

    private static String joinPaletteSlots(String c1, String c2, String c3) {
        if (!c3.isEmpty()) {
            return c1 + "," + c2 + "," + c3;
        }
        if (!c2.isEmpty()) {
            return c1 + "," + c2;
        }
        return c1;
    }

    /**
     * Applies a single-slot (primary) paint override to a two-layer flat-paint plan.
     */
    public static MaterialRenderPlan applyTo(MaterialRenderPlan plan, RgbaColor paintOverride) {
        return applyPalette(plan, PaintPalette.ofPrimary(paintOverride));
    }

    /**
     * Applies a 3-slot instance paint override to a two-layer flat-paint plan.
     * Each non-null slot tints the plan's authored paint factor for that channel;
     * non-paint plans and empty palettes are returned unchanged.
     */
    public static MaterialRenderPlan applyPalette(MaterialRenderPlan plan, PaintPalette palette) {
        if (plan == null || palette == null || palette.isEmpty() || plan.flatPaint() == null) {
            return plan;
        }
        MaterialRenderPlan.FlatPaint flat = plan.flatPaint();
        RgbaColor base = flat.basePaintColor() != null
                ? flat.basePaintColor()
                : (flat.paintColor() != null ? flat.paintColor() : RgbaColor.WHITE);
        RgbaColor c1 = tint(base, palette.primary());
        RgbaColor c2 = tint(base, palette.secondary());
        RgbaColor c3 = tint(base, palette.tertiary());
        return plan.withFlatPaint(new MaterialRenderPlan.FlatPaint(
                flat.maskPath(), flat.palettePath(), c1, c2, c3, base,
                flat.textureFactor(), flat.paintOnTop()));
    }

    private static RgbaColor tint(RgbaColor base, RgbaColor override) {
        if (override == null) {
            return base;
        }
        return new RgbaColor(
                clamp01(base.r() * override.r()),
                clamp01(base.g() * override.g()),
                clamp01(base.b() * override.b()),
                1.0f
        );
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
