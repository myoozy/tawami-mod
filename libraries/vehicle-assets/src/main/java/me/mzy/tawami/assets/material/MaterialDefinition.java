package me.mzy.tawami.assets.material;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Set;

/**
 * Immutable descriptor for one BeamNG material, derived from a
 * {@code *.materials.json} entry. Only the fields needed for a future
 * diffuse/alpha rendering pass are retained; PBR fields are intentionally not
 * captured yet.
 *
 * <p>Fields are keyed by the authoritative {@link #mapTo} in the index (see
 * {@link MaterialLibrary}), but the original name and {@code mapTo} casing are
 * preserved here for diagnostics.
 */
public final class MaterialDefinition {

    private static final Set<String> PLACEHOLDER_FIELDS = Set.of(
            "class", "name", "mapTo", "persistentId", "Stages", "translucentBlendOp");

    /** Material name from the {@code name} field, falling back to the JSON key. */
    public final String name;

    /** {@code mapTo} with original casing; falls back to the material name when absent. */
    public final String mapTo;

    /** {@code activeLayers}; defaults to 1 when absent. */
    public final int activeLayers;

    /** Up to four stages (unmodifiable). */
    public final List<MaterialStage> stages;

    /**
     * Material-level {@code baseColorFactor} or legacy {@code diffuseColor} as
     * an immutable RGBA value, or null when absent/unparseable. When the source
     * only had three components the alpha defaults to 1.
     *
     * <p>Note: in legacy BeamNG files {@code diffuseColor} is usually declared
     * per stage; see {@link MaterialStage#baseColorFactor}.
     */
    public final RgbaColor baseColorFactor;

    /**
     * {@code alphaRef} as a 0-1 render threshold, normalised from BeamNG's byte scale;
     * 0 when absent, which is how the assets say "no cutout".
     */
    public final float alphaRef;

    /**
     * BeamNG writes {@code alphaRef} on a byte scale: the stock grille materials use
     * 127, the ETK800 interior glass 235, and most materials 0 to mean "no cutout at
     * all". Render thresholds here are 0-1, so a value above 1 is read as that scale.
     * Only the number is affected — the "is there a cutout" test is a non-zero check
     * either way, so no material changes pass.
     */
    static float normalizeAlphaRef(float raw) {
        return raw > 1f ? raw / 255f : raw;
    }

    /** {@code translucent}; defaults to false when absent. */
    public final boolean translucent;

    /**
     * {@code doubleSided}; defaults to false when absent. 64 materials in the stock
     * library declare it, and the ones that matter are thin shells — a grille or a
     * vent is a single surface seen from both sides.
     */
    public final boolean doubleSided;

    /**
     * Material-level {@code opacityFactor} (a scalar multiplier for the diffuse
     * alpha), or null when absent. An explicit 0 is preserved (never folded into
     * null). The stage-level value takes precedence for the selected stage; see
     * {@link MaterialStage#opacityFactor} and {@link MaterialRenderPlanner}.
     */
    public final Float opacityFactor;

    /** {@code translucentBlendOp} (e.g. "None", "PreMulAlpha", "Additive"); may be null. */
    public final String translucentBlendOp;

    /** The blend op that reads the source rgb as already scaled by its alpha. */
    public static final String PREMULTIPLIED_BLEND_OP = "PreMulAlpha";

    /**
     * True when {@code blendOp} asks for premultiplied-alpha blending, which weights the
     * source rgb by nothing. One definition, because three places have to agree on it:
     * the blend function, the mask composition, and how the colour factor is scaled —
     * a premultiplied fragment whose rgb was not scaled by its alpha adds full colour.
     */
    public static boolean isPremultipliedBlend(String blendOp) {
        return blendOp != null && blendOp.trim().equalsIgnoreCase(PREMULTIPLIED_BLEND_OP);
    }

    /** {@code version} of the material JSON; 0 when absent. */
    public final float version;

    /** Archive/path diagnostic identifying where this material was defined. */
    public final String source;
    final boolean glowMapPlaceholder;

    /** First stage emissive map within the active layers (or any stage), or null. */
    public final String emissiveMap;

    /** Accompanying {@code emissiveFactor} for {@link #emissiveMap}, or null. */
    public final RgbaColor emissiveFactor;

    /** Highest {@code emissiveIntensityNits} declared by an active stage; 0 when absent. */
    public final float emissiveIntensityNits;

    MaterialDefinition(String name, String mapTo, int activeLayers,
                       List<MaterialStage> stages, RgbaColor baseColorFactor,
                       float alphaRef, boolean translucent, boolean doubleSided, Float opacityFactor,
                       String translucentBlendOp, float version, String source, boolean glowMapPlaceholder,
                       String emissiveMap, RgbaColor emissiveFactor, float emissiveIntensityNits) {
        this.name = name;
        this.mapTo = mapTo;
        this.activeLayers = activeLayers;
        this.stages = stages;
        this.baseColorFactor = baseColorFactor;
        this.alphaRef = alphaRef;
        this.translucent = translucent;
        this.doubleSided = doubleSided;
        this.opacityFactor = opacityFactor;
        this.translucentBlendOp = translucentBlendOp;
        this.version = version;
        this.source = source;
        this.glowMapPlaceholder = glowMapPlaceholder;
        this.emissiveMap = emissiveMap;
        this.emissiveFactor = emissiveFactor;
        this.emissiveIntensityNits = emissiveIntensityNits;
    }

    /** True when a usable emissive/glow map was declared. */
    public boolean hasEmissive() {
        return emissiveMap != null && !emissiveMap.isEmpty();
    }

    /**
     * Parses one material JSON object. Never throws; returns null only when the
     * input is unusable (callers then fail soft). Malformed fields degrade to
     * their defaults rather than rejecting the whole material.
     */
    public static MaterialDefinition fromJson(String materialName, JsonObject json, String source) {
        if (json == null) return null;

        String name = string(json, "name");
        if (name == null || name.isEmpty()) name = materialName;

        String mapTo = string(json, "mapTo");
        if (mapTo == null || mapTo.isEmpty()) mapTo = materialName;
        if (mapTo == null || mapTo.isEmpty()) return null;

        JsonElement stages = json.get("Stages");
        String blendOp = string(json, "translucentBlendOp");
        int activeLayers = integer(json, "activeLayers", 1);
        List<MaterialStage> parsedStages = parseStages(stages);
        return new MaterialDefinition(
                name,
                mapTo,
                activeLayers,
                parsedStages,
                parseColorFactor(json),
                normalizeAlphaRef(number(json, "alphaRef", 0f)),
                bool(json, "translucent", false),
                bool(json, "doubleSided", false),
                parseOpacityFactor(json),
                blendOp,
                number(json, "version", 0f),
                source,
                isGlowMapPlaceholder(json, stages, blendOp),
                findEmissiveMap(parsedStages, activeLayers),
                findEmissiveFactor(parsedStages, activeLayers),
                findEmissiveIntensityNits(parsedStages, activeLayers)
        );
    }

    /** Emissive map lookup: the first active layer with a map wins, then any remaining stage. */
    private static int emissiveStageLimit(List<MaterialStage> stages, int activeLayers) {
        return activeLayers > 0 ? Math.min(activeLayers, stages.size()) : stages.size();
    }

    private static String findEmissiveMap(List<MaterialStage> stages, int activeLayers) {
        int limit = emissiveStageLimit(stages, activeLayers);
        for (int i = 0; i < limit; i++) {
            MaterialStage stage = stages.get(i);
            if (stage != null && stage.emissiveMap != null && !stage.emissiveMap.isEmpty()) {
                return stage.emissiveMap;
            }
        }
        for (MaterialStage stage : stages) {
            if (stage != null && stage.emissiveMap != null && !stage.emissiveMap.isEmpty()) {
                return stage.emissiveMap;
            }
        }
        return null;
    }

    private static RgbaColor findEmissiveFactor(List<MaterialStage> stages, int activeLayers) {
        int limit = emissiveStageLimit(stages, activeLayers);
        for (int i = 0; i < limit; i++) {
            MaterialStage stage = stages.get(i);
            if (stage != null && stage.emissiveFactor != null) {
                return stage.emissiveFactor;
            }
        }
        for (MaterialStage stage : stages) {
            if (stage != null && stage.emissiveFactor != null) {
                return stage.emissiveFactor;
            }
        }
        return null;
    }

    private static float findEmissiveIntensityNits(List<MaterialStage> stages, int activeLayers) {
        int limit = emissiveStageLimit(stages, activeLayers);
        float best = 0f;
        for (int i = 0; i < limit; i++) {
            MaterialStage stage = stages.get(i);
            if (stage != null && stage.emissiveIntensityNits > best) {
                best = stage.emissiveIntensityNits;
            }
        }
        return best;
    }

    private static boolean isGlowMapPlaceholder(JsonObject json, JsonElement stages, String blendOp) {
        // Inspect the original fields so even unsupported render settings count as authored data.
        if (stages == null || !stages.isJsonArray() || stages.getAsJsonArray().isEmpty()
                || !PLACEHOLDER_FIELDS.containsAll(json.keySet())
                || (json.has("translucentBlendOp") && !"None".equalsIgnoreCase(blendOp))) {
            return false;
        }
        for (JsonElement stage : stages.getAsJsonArray()) {
            if (!stage.isJsonObject() || !stage.getAsJsonObject().entrySet().isEmpty()) {
                return false;
            }
        }
        return true;
    }

    private static List<MaterialStage> parseStages(JsonElement stagesElement) {
        if (stagesElement == null || !stagesElement.isJsonArray()) {
            return Collections.emptyList();
        }
        JsonArray array = stagesElement.getAsJsonArray();
        int limit = Math.min(array.size(), 4);
        List<MaterialStage> out = new ArrayList<>(limit);
        for (int i = 0; i < limit; i++) {
            JsonElement stage = array.get(i);
            if (stage == null || !stage.isJsonObject()) {
                continue;
            }
            JsonObject stageObject = stage.getAsJsonObject();
            String baseColorMap = string(stageObject, "baseColorMap");
            if (baseColorMap == null) {
                baseColorMap = string(stageObject, "colorMap"); // legacy name
            }
            String opacityMap = string(stageObject, "opacityMap");
            RgbaColor colorFactor = parseColorFactor(stageObject);
            out.add(new MaterialStage(i, baseColorMap, opacityMap, colorFactor, parseOpacityFactor(stageObject),
                    string(stageObject, "colorPaletteMap"),
                    string(stageObject, "emissiveMap"),
                    parseColor(stageObject, "emissiveFactor"),
                    number(stageObject, "emissiveIntensityNits", 0f)));
        }
        return Collections.unmodifiableList(out);
    }

    /** Parses an arbitrary RGBA colour field; null when absent or unparseable. */
    private static RgbaColor parseColor(JsonObject json, String key) {
        if (json == null || !json.has(key)) {
            return null;
        }
        JsonElement factor = json.get(key);
        if (factor == null || factor.isJsonNull()) {
            return null;
        }
        try {
            float[] rgba = new float[]{0f, 0f, 0f, 1f};
            int components = 0;
            if (factor.isJsonArray()) {
                JsonArray array = factor.getAsJsonArray();
                for (int i = 0; i < array.size() && i < 4; i++) {
                    JsonElement element = array.get(i);
                    if (element == null || element.isJsonNull()) {
                        break;
                    }
                    rgba[i] = element.getAsFloat();
                    components++;
                }
            } else if (factor.isJsonPrimitive() && factor.getAsJsonPrimitive().isString()) {
                String[] parts = factor.getAsString().trim().split("\\s+");
                for (int i = 0; i < parts.length && i < 4; i++) {
                    rgba[i] = Float.parseFloat(parts[i]);
                    components++;
                }
            } else {
                return null;
            }
            if (components == 0) {
                return null;
            }
            if (components == 3) {
                rgba[3] = 1f;
            }
            return new RgbaColor(rgba[0], rgba[1], rgba[2], rgba[3]);
        } catch (Exception e) {
            return null;
        }
    }

    private static RgbaColor parseColorFactor(JsonObject json) {
        JsonElement factor = json.get("baseColorFactor");
        if (factor == null) {
            factor = json.get("diffuseColor"); // legacy name
        }
        if (factor == null || factor.isJsonNull()) {
            return null;
        }
        try {
            float[] rgba = new float[4];
            int components = 0;
            if (factor.isJsonArray()) {
                JsonArray array = factor.getAsJsonArray();
                for (int i = 0; i < array.size() && i < 4; i++) {
                    JsonElement element = array.get(i);
                    if (element == null || element.isJsonNull()) {
                        break;
                    }
                    rgba[i] = element.getAsFloat();
                    components++;
                }
            } else if (factor.isJsonPrimitive() && factor.getAsJsonPrimitive().isString()) {
                String[] parts = factor.getAsString().trim().split("\\s+");
                for (int i = 0; i < parts.length && i < 4; i++) {
                    rgba[i] = Float.parseFloat(parts[i]);
                    components++;
                }
            } else {
                return null;
            }
            if (components == 0) {
                return null;
            }
            if (components == 3) {
                rgba[3] = 1f; // default alpha
            }
            return new RgbaColor(rgba[0], rgba[1], rgba[2], rgba[3]);
        } catch (Exception e) {
            return null;
        }
    }

    /**
     * {@code opacityFactor} as a nullable scalar, or null when absent or
     * malformed. Only genuine JSON numbers are accepted (a stray boolean or
     * array is malformed and must be skipped, not coerced); an explicit 0 is
     * preserved and returned as {@code 0f}, keeping it distinct from absent.
     */
    private static Float parseOpacityFactor(JsonObject object) {
        if (object == null || !object.has("opacityFactor")) {
            return null;
        }
        JsonElement element = object.get("opacityFactor");
        if (element == null || element.isJsonNull() || !element.isJsonPrimitive()
                || !element.getAsJsonPrimitive().isNumber()) {
            return null;
        }
        try {
            float value = element.getAsFloat();
            return Float.isFinite(value) ? value : null;
        } catch (Exception e) {
            return null;
        }
    }

    private static String string(JsonObject object, String key) {
        if (object == null || !object.has(key)) return null;
        JsonElement element = object.get(key);
        if (element == null || element.isJsonNull()) return null;
        try {
            return element.getAsString();
        } catch (Exception e) {
            return null;
        }
    }

    private static int integer(JsonObject object, String key, int defaultValue) {
        if (object == null || !object.has(key)) return defaultValue;
        JsonElement element = object.get(key);
        if (element == null || element.isJsonNull()) return defaultValue;
        try {
            return element.getAsInt();
        } catch (Exception e) {
            return defaultValue;
        }
    }

    private static float number(JsonObject object, String key, float defaultValue) {
        if (object == null || !object.has(key)) return defaultValue;
        JsonElement element = object.get(key);
        if (element == null || element.isJsonNull()) return defaultValue;
        try {
            return element.getAsFloat();
        } catch (Exception e) {
            return defaultValue;
        }
    }

    private static boolean bool(JsonObject object, String key, boolean defaultValue) {
        if (object == null || !object.has(key)) return defaultValue;
        JsonElement element = object.get(key);
        if (element == null || element.isJsonNull()) return defaultValue;
        try {
            return element.getAsBoolean();
        } catch (Exception e) {
            return defaultValue;
        }
    }
}
