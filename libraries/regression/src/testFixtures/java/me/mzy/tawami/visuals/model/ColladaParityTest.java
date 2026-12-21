package me.mzy.tawami.visuals.model;

import me.mzy.tawami.visuals.model.DaeMeshLoader.RawGeometry;
import org.junit.jupiter.api.Test;

import java.io.BufferedInputStream;
import java.nio.file.Path;
import java.util.*;
import java.util.zip.ZipFile;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Opt-in regression test that validates {@link PureJavaColladaLoader} directly
 * against a local BeamNG vehicle corpus specified by {@code TAWAMI_COLLADA_CORPUS}.
 */
class ColladaParityTest {
    @Test
    void validatesVehicleMeshesWithPureJavaLoader() throws Exception {
        String root = System.getenv("TAWAMI_COLLADA_CORPUS");
        assumeTrue(root != null && !root.isBlank());
        for (String model : List.of("etk800", "bx", "pickup", "common/tires/tires")) {
            String archive = model.split("/")[0];
            String entry = "vehicles/" + (model.contains("/") ? model : model + "/" + model) + ".dae";
            Map<String, RawGeometry> loaded;
            try (var zip = new ZipFile(Path.of(root, archive + ".zip").toFile());
                 var input = new BufferedInputStream(
                         Objects.requireNonNull(zip.getInputStream(zip.getEntry(entry)), entry), 65536)) {
                loaded = PureJavaColladaLoader.parse(input, "corpus");
            }
            assertFalse(loaded.isEmpty(), model + " must load meshes");

            var seen = new HashSet<RawGeometry>();
            int totalVertices = 0;
            for (var item : loaded.entrySet()) {
                String name = item.getKey().substring("corpus:".length());
                RawGeometry mesh = item.getValue();
                if (!seen.add(mesh)) continue;
                totalVertices += mesh.vertexCount;
                assertTrue(mesh.vertexCount > 0, model + "/" + name + " vertexCount");
                assertTrue(mesh.indexCount > 0 && mesh.indexCount % 3 == 0, model + "/" + name + " indexCount");
                assertFalse(mesh.subMeshes.isEmpty(), model + "/" + name + " subMeshes");

                int subIndexTotal = 0;
                for (var sub : mesh.subMeshes) {
                    assertNotNull(sub.materialName, model + "/" + name + " materialName");
                    assertTrue(sub.indexCount > 0 && sub.indexCount % 3 == 0, model + "/" + name + " subMesh indexCount");
                    subIndexTotal += sub.indexCount;
                }
                assertEquals(mesh.indexCount, subIndexTotal, model + "/" + name + " subMesh index total");

                assertTrue(Float.isFinite(mesh.originX) && Float.isFinite(mesh.originY) && Float.isFinite(mesh.originZ),
                        model + "/" + name + " origin");
                assertUnitVector(mesh.axisXX, mesh.axisXY, mesh.axisXZ, model + "/" + name + " axisX");
                assertUnitVector(mesh.axisYX, mesh.axisYY, mesh.axisYZ, model + "/" + name + " axisY");
                assertUnitVector(mesh.axisZX, mesh.axisZY, mesh.axisZZ, model + "/" + name + " axisZ");

                for (int i = 0; i < mesh.indexCount; i++) {
                    int v = mesh.indices[i];
                    assertTrue(v >= 0 && v < mesh.vertexCount, model + "/" + name + " index bounds");
                }
                for (int v = 0; v < mesh.vertexCount; v++) {
                    assertTrue(Float.isFinite(mesh.positions[v * 3])
                            && Float.isFinite(mesh.positions[v * 3 + 1])
                            && Float.isFinite(mesh.positions[v * 3 + 2]), model + "/" + name + " position");
                    assertTrue(Float.isFinite(mesh.normals[v * 3])
                            && Float.isFinite(mesh.normals[v * 3 + 1])
                            && Float.isFinite(mesh.normals[v * 3 + 2]), model + "/" + name + " normal");
                    assertTrue(Float.isFinite(mesh.uvs[v * 2])
                            && Float.isFinite(mesh.uvs[v * 2 + 1]), model + "/" + name + " uv");
                }
            }

            if (model.endsWith("/tires")) {
                assertTrue(loaded.containsKey("corpus:tire_02a_315_22.5"),
                        "Decimal tire dimension name must resolve directly");
                assertFalse(loaded.containsKey("corpus:tire_02a_315_22"),
                        "Decimal tire dimension suffix must not be stripped");
            }
            System.out.printf("%s meshes=%d vertices=%d%n", model, seen.size(), totalVertices);
        }
    }

    private static void assertUnitVector(float x, float y, float z, String label) {
        float lenSq = x * x + y * y + z * z;
        assertEquals(1.0f, lenSq, 1e-3f, label);
    }
}
