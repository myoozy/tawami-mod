package me.mzy.tawami.visuals.model;

import me.mzy.tawami.assets.vehicle.AssetScanner;
import me.mzy.tawami.assets.vehicle.ResolvedEntry;
import me.mzy.tawami.assets.debug.LoadTiming;

import org.joml.Vector3f;

import java.io.BufferedInputStream;
import java.io.File;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.*;
import java.util.concurrent.ConcurrentHashMap;

public class DaeMeshLoader {

    /** The shared library namespace every vehicle resolves against. */
    private static final String COMMON = "common";

    public static class SubMesh {
        public String materialName;
        public int startIndex;
        public int indexCount;

        public SubMesh(String materialName, int startIndex, int indexCount) {
            this.materialName = materialName;
            this.startIndex = startIndex;
            this.indexCount = indexCount;
        }
    }

    public static class RawGeometry {
        public float[] positions;
        public float[] normals;
        public float[] uvs;
        public int[] indices;
        public int vertexCount;
        public int indexCount;
        public List<SubMesh> subMeshes;
        /** DAE object origin after the scene-node transform, used as a rigid-prop pivot. */
        public float originX;
        public float originY;
        public float originZ;
        /** Unit object-local axes after the DAE scene-node transform. */
        public float axisXX = 1.0f, axisXY, axisXZ;
        public float axisYX, axisYY = 1.0f, axisYZ;
        public float axisZX, axisZY, axisZZ = 1.0f;

        // 引用计数器
        public int refCount = 0;
    }

    public static final Map<String, RawGeometry> MESH_CACHE = new HashMap<>();

    // 车型存活实例计数器 (例如: "pickup" -> 2 辆)
    private static final Map<String, Integer> VEHICLE_REF_COUNT = new HashMap<>();

    // ---- On-demand mesh loading ---------------------------------------------
    //
    // A vehicle needs a small slice of the shared library. The stock common.zip
    // holds 167 .dae files totalling 615 MB, while an etk800 touches a handful (one
    // wheel, one tire, the brakes). Parsing all of them eagerly is slow and
    // wasteful, so only the shared-library files that back a requested mesh are
    // imported, and the provider of a mesh is found by scanning candidate DAE text
    // for node names.
    //
    // JBeam cannot say which file a mesh lives in (flexbody and prop tables carry
    // the mesh name) and the file names are not a usable index either —
    // tire_super_modern_sport lives in tires.dae, disc_brake in disc_brakes.dae.
    //
    // Every visible mesh is registered in flex.meshName[], so requireMeshes()
    // primes exactly the set that can ever be requested; resolveMesh() also
    // resolves lazily on a miss, so nothing outside that set can silently vanish.

    /** Cached candidate list and scan state for one namespace. */
    static final class NamespaceState {
        List<ResolvedEntry> candidates;
        final List<ResolvedEntry> binary = new ArrayList<>();
        final Set<String> missing = new HashSet<>();
        /** entryName of every candidate already imported. */
        final Set<String> imported = new HashSet<>();
        /**
         * Node names indexed once per load. Parallel workers populate distinct entries.
         */
        final Map<String, Set<String>> namesByEntry = new ConcurrentHashMap<>();
    }

    /**
     * How many candidates are read and indexed before names are attributed. Each
     * slice is scanned in parallel; the slice boundary is what keeps a vehicle from
     * indexing a library it never touches.
     */
    private static final int HARVEST_SLICE = 32;

    private static final Map<String, NamespaceState> NAMESPACE_STATE = new HashMap<>();
    /** Mesh names of the current require call that no candidate declares. */
    private static final Set<String> unattributed = new LinkedHashSet<>();
    /** Cap on how many unattributed names the report prints, to keep it readable. */
    private static final int MAX_REPORTED_NAMES = 12;
    /** The ATTRIBUTE patterns a COLLADA node or geometry declares its name with. */
    private static final String[] NAME_ATTRIBUTES = {"name=\"", "id=\""};
    /** Roots of the most recent require call, for late resolveMesh misses. */
    private static List<File> activeRoots = List.of();

    public static String cleanIdentifier(String name) {
        if (name == null || name.isEmpty()) return "";
        int dotIdx = name.lastIndexOf('.');
        int suffixLen = name.length() - dotIdx - 1;
        // Strip Blender duplicate suffixes (e.g. ".001", ".0002") without truncating
        // decimal dimensions such as "tire_02a_315_22.5" or "wheel_19x9.25".
        if (dotIdx > 0 && suffixLen >= 3 && suffixLen <= 4) {
            boolean isNumeric = true;
            for (int i = dotIdx + 1; i < name.length(); i++) {
                if (!Character.isDigit(name.charAt(i))) { isNumeric = false; break; }
            }
            if (isNumeric) name = name.substring(0, dotIdx);
        }
        if (name.endsWith("-mesh")) name = name.substring(0, name.length() - 5);
        if (name.endsWith("_mesh")) name = name.substring(0, name.length() - 5);
        return name;
    }

    /**
     * Loads the meshes behind {@code meshNames} for {@code namespace}. The vehicle's
     * own namespace is imported whole; each name is then resolved against the shared
     * library on demand, importing only the {@code .dae} files that declare it.
     *
     * <p>Names that no file declares are fine: they cost only the provider search,
     * and such a mesh never rendered anyway. They are reported rather than chased,
     * because importing the whole shared library to find out costs ~40 s per miss.
     */
    public static void requireMeshes(List<File> assetRoots, String namespace, Collection<String> meshNames) {
        if (!activeRoots.equals(assetRoots)) {
            NAMESPACE_STATE.clear();
        }
        activeRoots = List.copyOf(assetRoots);
        // Retry failed reads on the next load, never once per render lookup.
        NamespaceState common = NAMESPACE_STATE.computeIfAbsent(COMMON, key -> new NamespaceState());
        common.candidates = candidateMeshes(COMMON, common);
        common.missing.clear();
        common.namesByEntry.clear();
        VEHICLE_REF_COUNT.merge(namespace, 1, Integer::sum);

        long started = LoadTiming.start();

        // The vehicle's own namespace is imported whole. It is small (two .dae for an
        // etk800) and nearly all of it is needed, so a provider search would cost more
        // than it saves — and a name the index cannot see would silently drop the body
        // mesh. The waste is all in the shared library, so only that side is on demand.
        if (!COMMON.equals(namespace)) {
            importAllRemaining(namespace);
        }

        // Every wanted name is attributed in one batched pass: it stops as soon as the
        // last name has a provider, instead of walking the candidate list per name.
        Set<String> pending = new LinkedHashSet<>();
        for (String meshName : meshNames) {
            if (meshName != null && !meshName.isEmpty() && !isCached(namespace, meshName)) {
                pending.add(meshName);
            }
        }
        attributeAll(COMMON, pending, common);
        binaryFallback(namespace, pending);

        unattributed.clear();
        unattributed.addAll(pending);
        LoadTiming.log("  [dae] " + namespace + ": " + importedSummary(namespace), started);
        reportUnattributed();
    }

    /**
     * Names with no resolved provider. A visible-mesh table
     * keeps rows for parts whose mesh is simply absent, and those meshes never
     * rendered. It is reported because the other explanation is that the name index
     * reads a name differently than the COLLADA loader does, which would drop a real mesh.
     */
    private static void reportUnattributed() {
        if (unattributed.isEmpty()) {
            return;
        }
        StringBuilder shown = new StringBuilder();
        int printed = 0;
        for (String name : unattributed) {
            if (printed == MAX_REPORTED_NAMES) {
                shown.append(", …");
                break;
            }
            if (printed > 0) {
                shown.append(", ");
            }
            shown.append(name);
            printed++;
        }
        System.err.println("  [mesh] " + unattributed.size() + " mesh name(s) have no usable provider, "
                + "so they will not render: " + shown);
    }

    /** e.g. {@code etk800 imported 1/2, common imported 4/167}. */
    private static String importedSummary(String namespace) {
        StringBuilder summary = new StringBuilder();
        for (String ns : COMMON.equals(namespace) ? List.of(COMMON) : List.of(namespace, COMMON)) {
            NamespaceState state = NAMESPACE_STATE.get(ns);
            if (state == null) {
                continue;
            }
            if (summary.length() > 0) {
                summary.append(", ");
            }
            summary.append(ns).append(" imported ").append(state.imported.size())
                    .append('/').append(state.candidates.size() + state.binary.size());
        }
        return summary.length() == 0 ? "no candidates scanned" : summary.toString();
    }

    /**
     * Maps the shared-library files that declare any of {@code pending}, removing a
     * name from the set once it resolves. The vehicle's own namespace is already
     * imported by the caller, so only the shared library is searched.
     *
     * <p>Candidates are indexed a slice at a time and attributed in path order, so a
     * name provided by several files still goes to the same winner it did when the
     * search ran one name at a time. Inside a slice the scan runs in parallel: the
     * needed files sit across the whole 615 MB of the shared library, so every
     * candidate gets read either way, and the text scan is what costs — reading all
     * 178 of them is 0.5 s against 1.2 s of scanning.
     */
    static void attributeAll(String namespace, Set<String> pending, NamespaceState state) {
        if (state.missing.containsAll(pending)) return;
        for (int from = 0; from < state.candidates.size() && !pending.isEmpty(); from += HARVEST_SLICE) {
            int to = Math.min(from + HARVEST_SLICE, state.candidates.size());
            List<ResolvedEntry> slice = state.candidates.subList(from, to);

            slice.parallelStream()
                    .filter(entry -> !state.imported.contains(entry.entryName())
                            && !state.namesByEntry.containsKey(entry.entryName()))
                    .forEach(entry -> harvest(state, entry));

            for (ResolvedEntry entry : slice) {
                if (pending.isEmpty()) {
                    break;
                }
                if (state.imported.contains(entry.entryName())) {
                    continue;
                }
                Set<String> names = state.namesByEntry.get(entry.entryName());
                if (names == null || Collections.disjoint(names, pending)) {
                    continue;
                }
                importEntry(entry, namespace, state);
                // An import only counts if the geometry really landed: a file that fails
                // to parse must not retire a name it "declared".
                pending.removeIf(name -> MESH_CACHE.containsKey(namespace + ":" + name));
            }
        }
        state.missing.addAll(pending);
    }

    /**
     * Reads a candidate's text into the name index, once. Each entry appears in one
     * slice, so no two threads ever harvest the same file.
     */
    private static void harvest(NamespaceState state, ResolvedEntry entry) {
        state.namesByEntry.put(entry.entryName(), harvestNames(entry));
    }

    /** Resolves one mesh name eagerly, for a caller that is not {@link #requireMeshes}. */
    private static void ensureMesh(String namespace, String meshName) {
        if (isCached(namespace, meshName)) {
            return;
        }
        Set<String> pending = new LinkedHashSet<>();
        pending.add(meshName);
        attributeAll(COMMON, pending, stateFor(COMMON));
        binaryFallback(namespace, pending);
        if (!pending.isEmpty()) {
            unattributed.add(meshName);
        }
    }

    private static boolean isCached(String namespace, String meshName) {
        return MESH_CACHE.containsKey(namespace + ":" + meshName)
                || MESH_CACHE.containsKey(COMMON + ":" + meshName);
    }

    /**
     * Collects the node and geometry names a {@code .dae} declares, without fully
     * parsing its XML. Both {@code name=} and {@code id=} are taken so a provider is
     * found regardless of which attribute carries the mesh name.
     */
    private static Set<String> harvestNames(ResolvedEntry entry) {
        try {
            return extractMeshNames(entry.readBytes());
        } catch (Exception e) {
            System.err.println("Failed to index mesh names in " + entry.sourceAddress());
            return Set.of();
        }
    }

    /**
     * The names a COLLADA document declares on its nodes and geometries. Extracted
     * by scanning raw bytes so a file can be indexed without fully parsing it.
     * Package-private so the extraction is testable without a real mesh archive.
     *
     * <p>Casing is preserved: cache keys are COLLADA node names, and lookups are
     * case-sensitive.
     */
    static Set<String> extractMeshNames(byte[] bytes) {
        Set<String> names = new HashSet<>();
        for (String attribute : NAME_ATTRIBUTES) {
            int from = 0;
            while (true) {
                int at = indexOf(bytes, attribute, from);
                if (at < 0) {
                    break;
                }
                int start = at + attribute.length();
                int end = start;
                while (end < bytes.length && bytes[end] != '"') {
                    end++;
                }
                if (end < bytes.length) {
                    String cleaned = cleanIdentifier(
                            new String(bytes, start, end - start, StandardCharsets.US_ASCII));
                    if (!cleaned.isEmpty()) {
                        names.add(cleaned);
                    }
                }
                from = end + 1;
            }
        }
        return names;
    }

    /** Plain byte search; the needles are ASCII, so no decoding is involved. */
    private static int indexOf(byte[] haystack, String needle, int from) {
        int last = haystack.length - needle.length();
        byte first = (byte) needle.charAt(0);
        outer:
        for (int i = Math.max(0, from); i <= last; i++) {
            if (haystack[i] != first) {
                continue;
            }
            for (int j = 1; j < needle.length(); j++) {
                if (haystack[i + j] != (byte) needle.charAt(j)) {
                    continue outer;
                }
            }
            return i;
        }
        return -1;
    }

    /** Imports every candidate of a namespace that has not been imported yet. */
    private static void importAllRemaining(String namespace) {
        NamespaceState state = stateFor(namespace);
        for (ResolvedEntry entry : state.candidates) {
            if (!state.imported.contains(entry.entryName())) {
                importEntry(entry, namespace, state);
            }
        }
    }

    /** Imports one candidate; marked first so a failure is not retried forever. */
    private static void importEntry(ResolvedEntry entry, String namespace, NamespaceState state) {
        state.imported.add(entry.entryName());
        long fileStart = LoadTiming.start();
        try {
            loadMeshUsingPureJava(entry, namespace);
        } catch (Exception e) {
            System.err.println("Failed to load DAE asset: " + entry.sourceAddress() + " (" + e.getMessage() + ")");
        }
        LoadTiming.log("  [dae] " + entry.logicalPath() + " total", fileStart);
    }

    private static void loadMeshUsingPureJava(ResolvedEntry entry, String namespace) throws Exception {
        try (InputStream in = new BufferedInputStream(entry.open(), 65536)) {
            MESH_CACHE.putAll(PureJavaColladaLoader.parse(in, namespace));
        }
    }

    static void loadMeshUsingPureJava(Path filePath, String namespace) throws Exception {
        MESH_CACHE.putAll(PureJavaColladaLoader.parse(filePath, namespace));
    }

    private static NamespaceState stateFor(String namespace) {
        NamespaceState state = NAMESPACE_STATE.get(namespace);
        if (state == null) {
            state = new NamespaceState();
            state.candidates = candidateMeshes(namespace, state);
            NAMESPACE_STATE.put(namespace, state);
        }
        return state;
    }

    private static List<ResolvedEntry> candidateMeshes(String namespace, NamespaceState state) {
        state.binary.clear();
        List<ResolvedEntry> candidates = new ArrayList<>();
        for (ResolvedEntry entry : AssetScanner.INSTANCE.scan(activeRoots, namespace).entries()) {
            // logicalPath() is the lowercased dedupe key, so this is case-insensitive.
            if (entry.logicalPath().endsWith(".dae")) {
                candidates.add(entry);
            } else if (entry.logicalPath().endsWith(".dts") || entry.logicalPath().endsWith(".cdae")) {
                state.binary.add(entry);
            }
        }
        return candidates;
    }

    // Both DAE scopes get first choice. Only inspect binary headers for actual misses.
    private static void binaryFallback(String namespace, Set<String> pending) {
        if (pending.isEmpty()) return;
        if (!COMMON.equals(namespace)) importBinary(namespace, pending);
        if (!pending.isEmpty()) importBinary(COMMON, pending);
    }

    private static void importBinary(String namespace, Set<String> pending) {
        NamespaceState state = stateFor(namespace);
        for (ResolvedEntry entry : state.binary) {
            if (pending.isEmpty()) return;
            String key = entry.entryName();
            if (state.imported.contains(key)) continue;
            try {
                Set<String> names = state.namesByEntry.get(key);
                if (names == null) {
                    try (InputStream input = entry.open()) {
                        names = BinaryShapeLoader.names(input);
                    }
                    state.namesByEntry.put(key, names);
                }
                if (Collections.disjoint(names, pending)) continue;
                try (InputStream input = entry.open()) {
                    BinaryShapeLoader.parse(input).forEach((name, geometry) -> {
                        if (!isCached(namespace, name)) MESH_CACHE.put(namespace + ":" + name, geometry);
                    });
                }
                state.imported.add(key);
                pending.removeIf(name -> MESH_CACHE.containsKey(namespace + ":" + name));
            } catch (Exception failure) {
                state.namesByEntry.put(key, Set.of());
                System.err.println("Skipping binary shape " + entry.sourceAddress() + " (" + failure.getMessage() + ")");
            }
        }
    }

    /**
     * 当一辆车被从世界移除时调用（触发垃圾回收）
     */
    public static void releaseVehicleModels(String targetVehicleName) {
        int count = VEHICLE_REF_COUNT.getOrDefault(targetVehicleName, 0) - 1;
        if (count <= 0) {
            VEHICLE_REF_COUNT.remove(targetVehicleName);
            System.out.println("Releasing DAE assets for: " + targetVehicleName);

            // 从缓存中安全移除属于该车系的所有网格数据，释放堆内存
            String prefix = targetVehicleName + ":";
            MESH_CACHE.entrySet().removeIf(entry -> entry.getKey().startsWith(prefix));

            // The geometries are gone, so a later spawn of this namespace has to
            // import its providers again.
            NamespaceState state = NAMESPACE_STATE.get(targetVehicleName);
            if (state != null) {
                state.imported.clear();
                state.missing.clear();
                state.namesByEntry.clear();
            }
        } else {
            VEHICLE_REF_COUNT.put(targetVehicleName, count);
        }
    }

    /**
     * Shared scoped lookup: the namespace's own mesh first, then the common library.
     * A miss is resolved on demand so a caller that did not go through
     * {@link #requireMeshes} cannot silently lose a mesh that does exist.
     */
    public static RawGeometry resolveMesh(String namespace, String meshName) {
        RawGeometry geometry = MESH_CACHE.get(namespace + ":" + meshName);
        if (geometry != null) {
            return geometry;
        }
        geometry = MESH_CACHE.get(COMMON + ":" + meshName);
        if (geometry != null || activeRoots.isEmpty()) {
            return geometry;
        }
        // Not primed, or genuinely absent. Search the shared library's providers so a
        // lookup that did not go through requireMeshes still finds its mesh.
        ensureMesh(namespace, meshName);
        geometry = MESH_CACHE.get(namespace + ":" + meshName);
        return geometry != null ? geometry : MESH_CACHE.get(COMMON + ":" + meshName);
    }

    static void orthonormalizeObjectAxes(Vector3f x, Vector3f y, Vector3f authoredZ) {
        if (x.lengthSquared() <= 1.0e-12f || y.lengthSquared() <= 1.0e-12f) {
            x.set(1.0f, 0.0f, 0.0f);
            y.set(0.0f, 1.0f, 0.0f);
            authoredZ.set(0.0f, 0.0f, 1.0f);
            return;
        }
        x.normalize();
        y.fma(-x.dot(y), x);
        if (y.lengthSquared() <= 1.0e-12f) {
            y.set(0.0f, 1.0f, 0.0f);
            if (Math.abs(x.dot(y)) > 0.9f) y.set(0.0f, 0.0f, 1.0f);
            y.fma(-x.dot(y), x);
        }
        y.normalize();
        Vector3f cross = new Vector3f(x).cross(y).normalize();
        if (authoredZ.lengthSquared() > 1.0e-12f && cross.dot(authoredZ) < 0.0f) {
            y.negate();
            cross.negate();
        }
        authoredZ.set(cross);
    }

}
