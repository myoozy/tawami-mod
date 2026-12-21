package me.mzy.tawami.visuals.model;

import me.mzy.tawami.visuals.model.DaeMeshLoader.RawGeometry;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.*;
import java.util.zip.ZipFile;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class ColladaParityTest {
    private static final double EPS = 1e-4;

    @Test
    void compareVehicleMeshes(@TempDir Path temp) throws Exception {
        String root = System.getenv("TAWAMI_COLLADA_CORPUS");
        assumeTrue(root != null && !root.isBlank());
        List<String> differences = new ArrayList<>();
        for (String model : List.of("etk800", "bx", "pickup", "common/tires/tires")) {
            String archive = model.split("/")[0];
            String entry = "vehicles/" + (model.contains("/") ? model : model + "/" + model) + ".dae";
            Path file = temp.resolve(archive + ".dae");
            try (var zip = new ZipFile(Path.of(root, archive + ".zip").toFile());
                 var input = zip.getInputStream(Objects.requireNonNull(zip.getEntry(entry), entry))) {
                Files.copy(input, file);
            }
            try {
                DaeMeshLoader.loadMeshUsingAssimp(file.toString(), "reference");
                Map<String, RawGeometry> actual;
                try (var input = Files.newInputStream(file)) {
                    actual = PureJavaColladaLoader.parse(input, "candidate");
                }
                compare(model, actual, differences);
            } finally {
                DaeMeshLoader.MESH_CACHE.keySet().removeIf(k -> k.startsWith("reference:"));
                Files.delete(file);
            }
        }
        assertTrue(differences.isEmpty(), () -> differences.size() + " differences: " + differences.stream().limit(20).toList());
    }

    private static void compare(String model, Map<String, RawGeometry> actual, List<String> differences) {
        var seen = new HashSet<RawGeometry>();
        var matched = new HashSet<RawGeometry>();
        int before = differences.size(), vertices = 0, javaVertices = 0, larger = 0;
        for (var entry : new TreeMap<>(actual).entrySet()) {
            String name = entry.getKey().substring("candidate:".length());
            RawGeometry b = entry.getValue();
            if (seen.contains(b)) continue;
            RawGeometry a = DaeMeshLoader.MESH_CACHE.get("reference:" + name);
            // Pair exporter IDs for geometry only. Keep spelling differences visible in the report.
            if (a == null) {
                String id = name.replaceAll("(?<=\\d)\\.(?=\\d)|\\.(?=\\d{3}$)", "_");
                a = DaeMeshLoader.MESH_CACHE.get("reference:" + id);
                if (a != null) System.out.printf("%s name=%s id=%s%n", model, name, id);
            }
            if (a == null) continue;
            seen.add(b);
            if (!matched.add(a)) differences.add(model + " duplicate " + name);
            vertices += a.vertexCount;
            javaVertices += b.vertexCount;
            if (b.vertexCount > a.vertexCount * 1.1) larger++;
            String error = difference(a, b);
            if (error != null) differences.add(model + "/" + name + " " + error);
        }
        assertFalse(seen.isEmpty(), model);
        actual.forEach((key, mesh) -> {
            if (!seen.contains(mesh)) differences.add(model + " Java only " + key);
        });
        DaeMeshLoader.MESH_CACHE.forEach((key, mesh) -> {
            if (key.startsWith("reference:") && !matched.contains(mesh)) differences.add(model + " Assimp only " + key);
        });
        System.out.printf("%s matched=%d vertices=%d/%d largerBy10Percent=%d differences=%d%n",
                model, seen.size(), vertices, javaVertices, larger, differences.size() - before);
        differences.subList(before, differences.size()).forEach(System.out::println);
    }

    private static float[] frame(RawGeometry g) {
        return new float[]{g.originX,g.originY,g.originZ,g.axisXX,g.axisXY,g.axisXZ,
                g.axisYX,g.axisYY,g.axisYZ,g.axisZX,g.axisZY,g.axisZZ};
    }

    private static String difference(RawGeometry a, RawGeometry b) {
        if (!close(frame(a), 0, frame(b), 0, 12)) return "transform";
        if (a.indexCount != b.indexCount || a.subMeshes.size() != b.subMeshes.size()) return "counts";
        for (int s = 0; s < a.subMeshes.size(); s++) {
            var x = a.subMeshes.get(s);
            var y = b.subMeshes.get(s);
            if (!Objects.equals(x.materialName, y.materialName) || x.indexCount != y.indexCount) return "material";
            // Index by minimum X to narrow candidates without rounding across tolerance boundaries.
            var pending = new TreeMap<Double, List<Integer>>();
            for (int i = x.startIndex; i < x.startIndex + x.indexCount; i += 3)
                pending.computeIfAbsent(minX(a, i), k -> new ArrayList<>()).add(i);
            for (int j = y.startIndex; j < y.startIndex + y.indexCount; j += 3) {
                double key = minX(b, j);
                boolean found = false;
                search:
                for (var bucket : pending.subMap(key - EPS, true, key + EPS, true).values()) {
                    for (var it = bucket.iterator(); it.hasNext();) {
                        int i = it.next();
                        for (int shift = 0; shift < 3; shift++) {
                            if (matches(a, i, b, j, shift)) {
                                it.remove();
                                found = true;
                                break search;
                            }
                        }
                    }
                }
                if (!found) return "triangle at index " + j;
            }
        }
        return null;
    }

    private static double minX(RawGeometry g, int i) {
        return Math.min(g.positions[3 * g.indices[i]], Math.min(g.positions[3 * g.indices[i + 1]],
                g.positions[3 * g.indices[i + 2]]));
    }

    // Cyclic rotations preserve winding. Each matching triangle is consumed exactly once.
    private static boolean matches(RawGeometry a, int i, RawGeometry b, int j, int shift) {
        for (int k = 0; k < 3; k++) {
            int u = a.indices[i + k], v = b.indices[j + (k + shift) % 3];
            if (!close(a.positions, u, b.positions, v, 3) || !close(a.normals, u, b.normals, v, 3)
                    || !close(a.uvs, u, b.uvs, v, 2)) return false;
        }
        return true;
    }

    private static boolean close(float[] a, int u, float[] b, int v, int width) {
        for (int k = 0; k < width; k++)
            if (!(Math.abs(a[u * width + k] - b[v * width + k]) <= EPS)) return false;
        return true;
    }
}
