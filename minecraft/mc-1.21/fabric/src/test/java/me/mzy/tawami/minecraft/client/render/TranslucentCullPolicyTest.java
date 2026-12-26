package me.mzy.tawami.minecraft.client.render;

import com.google.gson.JsonParser;
import me.mzy.tawami.assets.material.MaterialDefinition;
import me.mzy.tawami.assets.material.MaterialRenderPlanner;
import me.mzy.tawami.minecraft.client.render.ComputeSkinningPipeline.SubMeshRange;
import me.mzy.tawami.minecraft.client.render.PhysicsVehicleRenderer.TranslucentDraw;
import org.joml.Matrix4f;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Unit tests for {@link PhysicsVehicleRenderer#isDoubleSidedTranslucentGlass},
 * the per-range translucent culling policy. A translucent range draws double-sided
 * only when it is actually a glass/lens/windshield material (raw DAE name or the
 * resolved material mentions {@code glass}/{@code windshield}/{@code lens})
 * <em>and</em> has no paired {@code *_int} opposite shell in the same vehicle.
 * Everything else — paired window shells, decals, emissive/additive sheets, lamp
 * housings, screens — keeps default back-face culling. The names below are the
 * actual raw DAE material names and resolved definitions found in the bundled
 * SolaraTest / Mocktruck / DemoCar / MockCoupe / Mockbox / Citybus / common archives. Pure logic;
 * no GL, no Minecraft renderer.
 */
class TranslucentCullPolicyTest {

    @Test
    void depthSortKeepsResolvedMaterialsAndLightWithEachRange() {
        Matrix4f view = new Matrix4f().translate(0, 0, -10).rotateY((float) Math.PI);
        SubMeshRange near = new SubMeshRange("prism_near", 0, 3);
        SubMeshRange far = new SubMeshRange("prism_far", 3, 3);
        SubMeshRange tied = new SubMeshRange("prism_tie", 6, 3);
        SubMeshRange unknown = new SubMeshRange(null, 9, 3);
        near.hasCentroid = far.hasCentroid = tied.hasCentroid = true;
        far.centerZ = tied.centerZ = 5;
        List<SubMeshRange> ranges = List.of(near, far, unknown, tied);
        List<TranslucentDraw> draws = new ArrayList<>();
        for (SubMeshRange range : ranges) {
            MaterialDefinition material = range == unknown ? null : def(range.materialName);
            draws.add(new TranslucentDraw(range, MaterialRenderPlanner.plan(material), material,
                    range == far ? 42 : 7, view));
        }
        var farPlan = draws.get(1).plan();
        TranslucentDraw.sortBackToFront(draws);
        assertEquals(List.of(unknown, far, tied, near), draws.stream().map(TranslucentDraw::range).toList());
        assertEquals(42, draws.get(1).light());
        assertEquals("prism_far", draws.get(1).material().name);
        assertSame(farPlan, draws.get(1).plan());
    }

    @Test
    void pairedShellNamesComeFromThisMeshOnlyAndIgnoreCaseAndNullNames() {
        var outer = new SubMeshRange("Prism_Glass", 0, 3);
        var inner = new SubMeshRange("PRISM_Glass_INT", 3, 3);
        var unnamed = new SubMeshRange(null, 6, 3);
        var pair = ComputeSkinningPipeline.collectMeshMaterialNames(List.of(outer, inner, unnamed));
        var single = ComputeSkinningPipeline.collectMeshMaterialNames(List.of(outer));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass(outer.materialName, pair, null));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass(outer.materialName, single, null));
    }

    private static Set<String> mesh(String... names) {
        Set<String> set = new HashSet<>();
        for (String n : names) {
            set.add(n.toLowerCase(Locale.ROOT));
        }
        return set;
    }

    /** A resolved material definition carrying only {@code mapTo}; enough for the semantic guard. */
    private static MaterialDefinition def(String mapTo) {
        return MaterialDefinition.fromJson(mapTo,
                JsonParser.parseString("{\"mapTo\": \"" + mapTo + "\"}").getAsJsonObject(), "test");
    }

    @Test
    void pairedWindowGlassKeepsCulling() {
        // Exterior window shells pair with their interior *_glass_int shell in the
        // same vehicle's DAE, so both draw culled (each shell once, outward only).
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_glass",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_glass_int",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass_int")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_glass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_glass_int",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_glass_int")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("citybus_glass",
                mesh("citybus_glass", "citybus_glass_int"), def("citybus_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("democar_glass",
                mesh("democar_glass", "democar_glass_int"), def("democar_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockcoupe_glass",
                mesh("mockcoupe_glass", "mockcoupe_glass_int"), def("mockcoupe_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockbox_glass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
    }

    @Test
    void singleShellLampLensesDrawDoubleSided() {
        // Headlight/taillight/signal/fog covers are single shells (no *_int
        // sibling in the vehicle) and must draw double-sided so they never vanish
        // from behind. Their resolved material is the vehicle's glass material
        // (the JBeam glowMap alias target), which still carries "glass".
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_headlightglass",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")),
                "a headlight lens is a single shell and must be double-sided");
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_signalglass_L",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_signalglass_R",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_taillightglass",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_foglightglass",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_reverselightglass",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_headlightglass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_lowbeamglass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_highbeamglass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_taillightglass_L",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_signalglass_R",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_reverselightglass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_foglightglass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_runninglightglass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_runningsignalglass_L",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_sealedbeam_foglightglass",
                mesh("mocktruck_glass", "mocktruck_glass_int"), def("sealedbeam_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("democar_headlightglass",
                mesh("democar_glass", "democar_glass_int"), def("democar_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("democar_signalglass_L_us",
                mesh("democar_glass", "democar_glass_int"), def("democar_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockcoupe_markersignalglass_R",
                mesh("mockcoupe_glass", "mockcoupe_glass_int"), def("mockcoupe_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockbox_brakelightglass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockbox_chmslglass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockbox_markerglass_L",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("citybus_signglass",
                mesh("citybus_glass", "citybus_glass_int"), def("citybus_signglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("citybus_gauges_glass",
                mesh("citybus_glass", "citybus_glass_int"), def("citybus_gauges_glass")));
    }

    @Test
    void sealedbeamGlassIsASingleShellLampLens() {
        // sealedbeam_glass is the single-shell sealed-beam headlamp lens used
        // directly by the democar/mockcoupe/mockbox DAEs. It ends in a bare "_glass" which a
        // suffix heuristic would misread as paired window glass; the data-driven
        // sibling check sees no sealedbeam_glass_int and keeps it double-sided.
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("sealedbeam_glass",
                mesh("sealedbeam_glass", "sealedbeam"), def("sealedbeam_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("sealedbeam_glass_amber",
                mesh("sealedbeam_glass_amber", "sealedbeam"), def("sealedbeam_glass_amber")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("generic_halogen_glass_highbeam",
                mesh("generic_halogen_glass_highbeam", "generic_halogen_highbeam"),
                def("generic_halogen_glass")));
        // But the same name IS a paired window shell when a sibling exists.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("sealedbeam_glass",
                mesh("sealedbeam_glass", "sealedbeam_glass_int"), def("sealedbeam_glass")));
    }

    @Test
    void windshieldWithoutGlassSubstringIsStillDoubleSided() {
        // solaratest2_windshield is a single-shell window-glass mesh whose raw DAE
        // name does not spell "glass" (it carries "windshield") and whose resolved
        // material name is likewise glass-free. The semantic guard must still
        // recognise it as glass so it never vanishes from behind.
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_windshield",
                mesh("solaratest2_windshield", "solaratest2_glass", "solaratest2_glass_int"),
                def("solaratest2_windshield")));
    }

    @Test
    void caseInsensitiveOnRawDaeName() {
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("SolaraTest2_HEADLIGHTGLASS",
                mesh("solaratest2_glass", "solaratest2_glass_int"), def("solaratest2_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("SOLARATEST2_GLASS",
                mesh("SOLARATEST2_GLASS", "SOLARATEST2_GLASS_INT"), def("solaratest2_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("SOLARATEST2_GLASS_INT",
                mesh("SOLARATEST2_GLASS", "SOLARATEST2_GLASS_INT"), def("solaratest2_glass_int")));
    }

    @Test
    void aliasTargetMustNotBeUsedForThePairingDecision() {
        // The SolaraTest lamp covers resolve (via glowMap) to the solaratest2_glass
        // plan, which is a paired window-glass shell. If the pairing check keyed
        // on the resolved name instead of the raw DAE identity, the single-shell
        // lamp covers would be culled and vanish from behind. The mesh set is
        // still the raw provenance: solaratest2_glass has its _int shell, the
        // headlight cover does not.
        Set<String> solaratest = mesh("solaratest2_glass", "solaratest2_glass_int", "solaratest2_headlightglass");
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_headlightglass",
                solaratest, def("solaratest2_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_glass",
                solaratest, def("solaratest2_glass")),
                "the aliased target alone must not decide the pairing");
    }

    @Test
    void rawNameWithoutGlassMarkerResolvesToGlassMaterialAndDrawsDoubleSided() {
        // A lamp lens whose raw DAE name carries no glass marker still resolves
        // (via the JBeam glowMap alias) to a glass-named material. The resolved
        // material provenance — not a loose universal fallback — proves it is
        // glass, so the single shell stays double-sided.
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_lightglass",
                mesh("mocktruck_lightglass"), def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("generic_halogen_highbeam_cover",
                mesh("generic_halogen_highbeam_cover", "generic_halogen_glass_highbeam"),
                def("generic_halogen_glass")));
    }

    @Test
    void singleShellWindowGlassWithoutIntSiblingDrawsDoubleSided() {
        // van_glass (mocktruck's shared rear/side glass) and generic_glass_int have no
        // opposite shell in the same vehicle's DAE; drawing them double-sided is
        // safe (single layer, no white-wash stacking) and keeps them visible from
        // both sides instead of vanishing from the culled direction.
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("van_glass",
                mesh("van_glass", "mocktruck_glass", "mocktruck_glass_int"), def("van_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("generic_glass_int",
                mesh("generic_glass_int", "solaratest2_glass", "solaratest2_glass_int"),
                def("generic_glass_int")));
    }

    @Test
    void nonGlassTranslucentMaterialsKeepDefaultCulling() {
        // THE anti-regression: non-glass translucent ranges must NOT be drawn
        // double-sided just because they have no *_int sibling. The lamp housing
        // sheets (mocktruck_lights + every raw name that resolves to it), the gauge
        // decal, the warning indicators and the gear indicator all stay culled.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_lights",
                mesh("mocktruck_lights", "mocktruck_headlight"), def("mocktruck_lights")),
                "a lamp housing sheet is not glass and keeps back-face culling");
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mocktruck_headlight",
                mesh("mocktruck_lights", "mocktruck_headlight"), def("mocktruck_lights")),
                "a lamp housing that resolves to mocktruck_lights keeps culling");
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("decals_gauges",
                mesh("decals_gauges"), def("decals_gauges")),
                "a gauge-cluster decal keeps default culling");
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("solaratest2_lights",
                mesh("solaratest2_lights", "solaratest2_glass", "solaratest2_glass_int"),
                def("solaratest2_lights")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockcoupe_gearindicator",
                mesh("mockcoupe_gearindicator"), def("mockcoupe_gearindicator")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("mockbox_gauges",
                mesh("mockbox_gauges"), def("mockbox_gauges")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("neon_tube",
                mesh("neon_tube", "neon_tube_glow"), def("neon_tube")));
        // Warning indicators are non-glass translucent sheets on the dash.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("checkengine",
                mesh("checkengine"), def("checkengine")));
    }

    @Test
    void doubleSidedLampLensesGetEqualDepthPolicy() {
        // The DemoCar/Mockbox lamp covers are single-shell double-sided lenses coplanar
        // with their (now opaque) housing reflector. They must draw with LEQUAL
        // so the cover passes depth at the coplanar housing depth instead of
        // being depth-rejected by GL_LESS.
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("democar_headlightglass",
                mesh("democar_glass", "democar_glass_int"), def("democar_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("democar_taillightglass",
                mesh("democar_glass", "democar_glass_int"), def("democar_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("democar_signalglass_L_us",
                mesh("democar_glass", "democar_glass_int"), def("democar_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_headlightglass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_taillightglass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_signalglass_L",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_brakelightglass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_chmslglass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_parkinglightglass",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_markerglass_R",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("sealedbeam_glass",
                mesh("sealedbeam_glass", "sealedbeam"), def("sealedbeam_glass")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("sealedbeam_glass_amber",
                mesh("sealedbeam_glass_amber", "sealedbeam"), def("sealedbeam_glass_amber")));
        assertTrue(PhysicsVehicleRenderer.isDoubleSidedLampLens("generic_halogen_glass_highbeam",
                mesh("generic_halogen_glass_highbeam", "generic_halogen_highbeam"),
                def("generic_halogen_glass")));
    }

    @Test
    void nonLampTranslucentRangesKeepLessDepth() {
        // Paired window shells are culled, not double-sided -> never LEQUAL.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("democar_glass",
                mesh("democar_glass", "democar_glass_int"), def("democar_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_glass_int",
                mesh("mockbox_glass", "mockbox_glass_int"), def("mockbox_glass_int")));
        // Lamp housings are not glass -> never LEQUAL even though their material
        // name mentions lights.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("democar_lights",
                mesh("democar_lights", "democar_headlightglass"), def("democar_lights")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("mockbox_lights",
                mesh("mockbox_lights", "mockbox_headlightglass"), def("mockbox_lights")));
        // The windshield is double-sided single-shell glass but is a window, not
        // a lamp lens: it keeps GL_LESS (it is not coplanar with an opaque
        // housing).
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("solaratest2_windshield",
                mesh("solaratest2_windshield", "solaratest2_glass", "solaratest2_glass_int"),
                def("solaratest2_windshield")));
        // Single-shell window glass (van_glass) and the invisible damage glass
        // are double-sided but not lamp lenses.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("van_glass",
                mesh("van_glass", "mocktruck_glass", "mocktruck_glass_int"), def("van_glass")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("glass_invisible",
                mesh("glass_invisible"), def("glass_invisible")));
        // Non-glass translucent decals keep GL_LESS.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedLampLens("decals_gauges",
                mesh("decals_gauges"), def("decals_gauges")));
    }

    @Test
    void lampLensMarkerCoversTheAffectedVehiclesOnly() {
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("democar_headlightglass", def("democar_glass")));
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("mockbox_taillightglass", def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("mockbox_markerglass_L", def("mockbox_glass")));
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("mockcoupe_markersignalglass_R", def("mockcoupe_glass")));
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("citybus_signglass", def("citybus_signglass")));
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("mocktruck_lowbeamglass", def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("mocktruck_runningsignalglass_L", def("mocktruck_lightglass")));
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("generic_halogen_highbeam_cover", def("generic_halogen_glass")));
        // Resolved-material provenance: a raw name without a marker that resolves
        // to a light-glass material is still a lamp lens.
        assertTrue(PhysicsVehicleRenderer.isLampLensCover("some_mesh", def("mocktruck_lightglass")));
        // Window glass, windshields, invisible glass and null are never lamp lenses.
        assertFalse(PhysicsVehicleRenderer.isLampLensCover("solaratest2_windshield", def("solaratest2_windshield")));
        assertFalse(PhysicsVehicleRenderer.isLampLensCover("glass_invisible", def("glass_invisible")));
        assertFalse(PhysicsVehicleRenderer.isLampLensCover("van_glass", def("van_glass")));
        assertFalse(PhysicsVehicleRenderer.isLampLensCover("democar_glass", def("democar_glass")));
        assertFalse(PhysicsVehicleRenderer.isLampLensCover(null, null));
    }

    @Test
    void nullOrUnknownMaterialIsNeverDoubleSided() {
        // A null raw name is never double-sided; an unresolved material (no
        // definition) cannot be proven glass, so it keeps default culling.
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass(null,
                mesh("solaratest2_lights"), def("solaratest2_lights")));
        assertFalse(PhysicsVehicleRenderer.isDoubleSidedTranslucentGlass("unknown_sheet",
                mesh("unknown_sheet"), null));
    }
}
