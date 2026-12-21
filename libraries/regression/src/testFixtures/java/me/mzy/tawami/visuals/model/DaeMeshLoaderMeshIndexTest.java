package me.mzy.tawami.visuals.model;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import me.mzy.tawami.assets.vehicle.AssetScanner;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashSet;
import java.util.List;
import java.nio.charset.StandardCharsets;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests the cheap name extraction that lets a {@code .dae} be attributed to a mesh
 * without importing it through Assimp.
 *
 * <p>This is the risky half of on-demand mesh loading: if a name is extracted under
 * a different form than Assimp's node name, the provider is never found and the
 * caller falls back to importing the whole namespace — the cost the on-demand path
 * exists to avoid. All names below are fictional parser fixtures; generic Blender suffix
 * patterns are included only to exercise identifier normalization. No mesh data is embedded.
 */
class DaeMeshLoaderMeshIndexTest {

    @Test
    void repeatedMissesSkipCandidatesAndNewLookupsReuseIndex(@TempDir Path root) throws Exception {
        Path folder = Files.createDirectories(root.resolve("vehicles/common"));
        Files.writeString(folder.resolve("fixture.dae"), "<node name=\"fixture_wheel\"/>");
        var state = new DaeMeshLoader.NamespaceState();
        state.candidates = List.copyOf(AssetScanner.INSTANCE.scan(List.of(root.toFile()), "common").entries());
        assertEquals(1, state.candidates.size());
        var missing = new HashSet<>(Set.of("missing_a", "missing_b"));
        DaeMeshLoader.attributeAll("common", missing, state);
        assertEquals(Set.of("missing_a", "missing_b"), missing);
        String key = state.candidates.get(0).entryName();
        var index = state.namesByEntry.get(key);
        assertTrue(index.contains("fixture_wheel"));

        DaeMeshLoader.attributeAll("common", new HashSet<>(Set.of("missing_c")), state);
        org.junit.jupiter.api.Assertions.assertSame(index, state.namesByEntry.get(key));
        state.namesByEntry.clear();
        for (String name : List.of("missing_a", "missing_c")) {
            DaeMeshLoader.attributeAll("common", new HashSet<>(Set.of(name)), state);
        }
        assertTrue(state.namesByEntry.isEmpty());
    }

    private static Set<String> namesOf(String daeText) {
        return DaeMeshLoader.extractMeshNames(daeText.getBytes(StandardCharsets.US_ASCII));
    }

    @Test
    void readsColladaNodeNames() {
        String dae = """
                <?xml version="1.0" encoding="utf-8"?>
                <COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
                  <library_geometries>
                    <geometry id="ember_disc-mesh" name="ember_disc">
                      <mesh/>
                    </geometry>
                  </library_geometries>
                  <library_visual_scenes>
                    <visual_scene id="Scene" name="Scene">
                      <node id="ember_disc" name="ember_disc" type="NODE">
                        <instance_geometry url="#ember_disc-mesh"/>
                      </node>
                    </visual_scene>
                  </library_visual_scenes>
                </COLLADA>
                """;

        assertTrue(namesOf(dae).contains("ember_disc"),
                "the node name the flexbody table references must be extracted");
    }

    @Test
    void stripsTheMeshSuffixAndNumericSuffixes() {
        // COLLADA geometry ids carry a "-mesh" suffix and Blender exports attach
        // ".001" style suffixes; cleanIdentifier normalises both, and the cache keys
        // must match what Assimp reports afterwards.
        Set<String> names = namesOf("""
                <node name="fictional_wheel_04a-mesh"/>
                <node name="Mesh.001"/>
                <node name="Mesh_002-mesh"/>
                """);

        assertTrue(names.contains("fictional_wheel_04a"), "the -mesh suffix must be stripped");
        assertTrue(names.contains("Mesh"), "a numeric suffix must be stripped");
        assertTrue(names.contains("Mesh_002"), "both suffixes together must be stripped");
    }

    @Test
    void preservesCase() {
        // Cache keys are Assimp node names and lookups are case-sensitive, so a
        // lowercased index would never match.
        assertTrue(namesOf("<node name=\"Fictional_Mesh_Name\"/>").contains("Fictional_Mesh_Name"));
    }

    @Test
    void fallsBackToIdsWhenNamesAreAbsent() {
        assertTrue(namesOf("<geometry id=\"fictional_wheel_04a\"/>").contains("fictional_wheel_04a"));
    }

    @Test
    void ignoresEmptyNamesAndUnquotedTrailers() {
        Set<String> names = namesOf("<node name=\"\"/><node id=\"ok\"/><node name=");

        assertEquals(Set.of("ok"), names);
    }

    @Test
    void returnsNothingForTextWithoutNames() {
        assertTrue(namesOf("<COLLADA><library_geometries/>").isEmpty());
    }
}
