package me.mzy.tawami.visuals.model;

import me.mzy.tawami.assets.debug.LoadTiming;
import org.joml.Matrix3f;
import org.joml.Matrix4f;
import org.joml.Vector3f;

import javax.xml.stream.XMLInputFactory;
import javax.xml.stream.XMLStreamConstants;
import javax.xml.stream.XMLStreamException;
import javax.xml.stream.XMLStreamReader;
import java.io.BufferedInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Pure-Java streaming COLLADA ({@code .dae}) mesh loader.
 *
 * <p>Produces {@link DaeMeshLoader.RawGeometry} instances: ignores COLLADA
 * {@code <up_axis>} (keeping BeamNG's native Z-up frame), honors
 * {@code <asset><unit meter="..."/>}, bakes hierarchical node transforms into
 * vertex positions/normals, triangulates {@code <triangles>}, {@code <polylist>},
 * and {@code <polygons>}, deduplicates identical vertices by final attribute
 * values, generates smooth normals when absent, flips UV V via {@code 1 - v},
 * and resolves material names through {@code <bind_material>} and
 * {@code <library_materials>}.</p>
 */
final class PureJavaColladaLoader {

    private PureJavaColladaLoader() {
    }

    static Map<String, DaeMeshLoader.RawGeometry> parse(Path filePath, String namespace)
            throws IOException, XMLStreamException {
        try (InputStream in = new BufferedInputStream(Files.newInputStream(filePath), 65536)) {
            return parse(in, namespace);
        }
    }

    static Map<String, DaeMeshLoader.RawGeometry> parse(InputStream in, String namespace)
            throws XMLStreamException {
        long parseStart = LoadTiming.start();
        XMLInputFactory factory = XMLInputFactory.newInstance();
        setPropertyQuietly(factory, XMLInputFactory.SUPPORT_DTD, Boolean.FALSE);
        setPropertyQuietly(factory, XMLInputFactory.IS_SUPPORTING_EXTERNAL_ENTITIES, Boolean.FALSE);
        setPropertyQuietly(factory, XMLInputFactory.IS_COALESCING, Boolean.FALSE);

        ColladaDocument doc = new ColladaDocument();
        XMLStreamReader reader = factory.createXMLStreamReader(in);
        try {
            while (reader.hasNext()) {
                int event = reader.next();
                if (event != XMLStreamConstants.START_ELEMENT) {
                    continue;
                }
                String tag = reader.getLocalName();
                switch (tag) {
                    case "asset" -> parseAsset(reader, doc);
                    case "library_materials" -> parseLibraryMaterials(reader, doc);
                    case "library_geometries" -> parseLibraryGeometries(reader, doc);
                    case "library_nodes" -> parseLibraryNodes(reader, doc);
                    case "library_visual_scenes" -> parseLibraryVisualScenes(reader, doc);
                    case "scene" -> parseScene(reader, doc);
                    default -> {
                        // Keep descending for <COLLADA> root; skip unrelated top-level libraries.
                        if (!"COLLADA".equals(tag)) {
                            skipElement(reader);
                        }
                    }
                }
            }
        } finally {
            reader.close();
        }
        LoadTiming.log("    pure-java dae parse", parseStart);

        long bakeStart = LoadTiming.start();
        Map<String, DaeMeshLoader.RawGeometry> results = new HashMap<>();
        Set<String> exactCleanKeys = new HashSet<>();
        VisualScene activeScene = selectVisualScene(doc);
        if (activeScene != null) {
            Matrix4f rootTransform = new Matrix4f().identity();
            if (Math.abs(doc.unitMeter - 1.0f) > 1.0e-6f && doc.unitMeter > 0.0f) {
                rootTransform.scale(doc.unitMeter);
            }
            for (SceneNode rootNode : activeScene.nodes) {
                bakeNodeRecursively(rootNode, doc, namespace, rootTransform, results, exactCleanKeys, 0);
            }
        }
        LoadTiming.log("    pure-java scene bake", bakeStart);
        return results;
    }

    private static void setPropertyQuietly(XMLInputFactory factory, String name, Object value) {
        try {
            factory.setProperty(name, value);
        } catch (IllegalArgumentException ignored) {
        }
    }

    private static VisualScene selectVisualScene(ColladaDocument doc) {
        if (doc.activeVisualSceneId != null) {
            VisualScene scene = doc.visualScenes.get(doc.activeVisualSceneId);
            if (scene != null) {
                return scene;
            }
        }
        if (!doc.visualScenes.isEmpty()) {
            return doc.visualScenes.values().iterator().next();
        }
        return null;
    }

    // ---- XML section parsers ------------------------------------------------

    private static void parseAsset(XMLStreamReader reader, ColladaDocument doc) throws XMLStreamException {
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
                if ("unit".equals(reader.getLocalName())) {
                    String meter = reader.getAttributeValue(null, "meter");
                    if (meter != null) {
                        try {
                            float parsed = Float.parseFloat(meter.trim());
                            if (Float.isFinite(parsed) && parsed > 0.0f) {
                                doc.unitMeter = parsed;
                            }
                        } catch (NumberFormatException ignored) {
                        }
                    }
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    private static void parseLibraryMaterials(XMLStreamReader reader, ColladaDocument doc) throws XMLStreamException {
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
                if ("material".equals(reader.getLocalName())) {
                    String id = reader.getAttributeValue(null, "id");
                    String name = reader.getAttributeValue(null, "name");
                    if (id != null && !id.isEmpty()) {
                        doc.materials.put(id, (name != null && !name.isEmpty()) ? name : id);
                    }
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    private static void parseLibraryGeometries(XMLStreamReader reader, ColladaDocument doc) throws XMLStreamException {
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                if ("geometry".equals(reader.getLocalName())) {
                    GeometryData geom = parseGeometry(reader);
                    if (geom != null && geom.id != null && !geom.id.isEmpty()) {
                        doc.geometries.put(geom.id, geom);
                    }
                } else {
                    depth++;
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    private static GeometryData parseGeometry(XMLStreamReader reader) throws XMLStreamException {
        GeometryData geom = new GeometryData();
        geom.id = reader.getAttributeValue(null, "id");

        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                String tag = reader.getLocalName();
                switch (tag) {
                    case "source" -> {
                        FloatSource src = parseSource(reader);
                        if (src != null && src.id != null) {
                            geom.sources.put(src.id, src);
                        }
                    }
                    case "vertices" -> parseVertices(reader, geom);
                    case "triangles" -> {
                        PrimitiveData prim = parsePrimitive(reader, PrimitiveKind.TRIANGLES);
                        if (prim != null) {
                            geom.primitives.add(prim);
                        }
                    }
                    case "polylist" -> {
                        PrimitiveData prim = parsePrimitive(reader, PrimitiveKind.POLYLIST);
                        if (prim != null) {
                            geom.primitives.add(prim);
                        }
                    }
                    case "polygons" -> {
                        PrimitiveData prim = parsePrimitive(reader, PrimitiveKind.POLYGONS);
                        if (prim != null) {
                            geom.primitives.add(prim);
                        }
                    }
                    case "mesh" -> depth++;
                    default -> skipElement(reader);
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        return geom;
    }

    private static FloatSource parseSource(XMLStreamReader reader) throws XMLStreamException {
        FloatSource src = new FloatSource();
        src.id = reader.getAttributeValue(null, "id");

        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                String tag = reader.getLocalName();
                if ("float_array".equals(tag)) {
                    int countHint = parseIntAttr(reader, "count", 0);
                    src.values = readFloatArray(reader, countHint);
                } else if ("accessor".equals(tag)) {
                    src.stride = Math.max(1, parseIntAttr(reader, "stride", 1));
                    skipElement(reader);
                } else if ("technique_common".equals(tag)) {
                    depth++;
                } else {
                    skipElement(reader);
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        return src;
    }

    private static void parseVertices(XMLStreamReader reader, GeometryData geom) throws XMLStreamException {
        geom.verticesId = reader.getAttributeValue(null, "id");
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
                if ("input".equals(reader.getLocalName())) {
                    String semantic = reader.getAttributeValue(null, "semantic");
                    String source = stripHash(reader.getAttributeValue(null, "source"));
                    if (semantic != null && source != null) {
                        geom.vertexInputs.put(semantic, source);
                    }
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    private static PrimitiveData parsePrimitive(XMLStreamReader reader, PrimitiveKind kind) throws XMLStreamException {
        PrimitiveData prim = new PrimitiveData();
        prim.kind = kind;
        prim.materialSymbol = reader.getAttributeValue(null, "material");

        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                String tag = reader.getLocalName();
                if ("input".equals(tag)) {
                    String semantic = reader.getAttributeValue(null, "semantic");
                    String source = stripHash(reader.getAttributeValue(null, "source"));
                    int offset = parseIntAttr(reader, "offset", 0);
                    int set = parseIntAttr(reader, "set", -1);
                    if (semantic != null && source != null) {
                        prim.inputs.add(new InputRef(semantic, source, offset, set));
                        prim.maxOffset = Math.max(prim.maxOffset, offset);
                    }
                    skipElement(reader);
                } else if ("vcount".equals(tag)) {
                    prim.vcounts = readIntArray(reader, 64);
                } else if ("p".equals(tag)) {
                    int[] indices = readIntArray(reader, 256);
                    if (kind == PrimitiveKind.POLYGONS) {
                        prim.polygonIndices.add(indices);
                    } else {
                        prim.indices = indices;
                    }
                } else {
                    skipElement(reader);
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        return prim;
    }

    private static void parseLibraryNodes(XMLStreamReader reader, ColladaDocument doc) throws XMLStreamException {
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                if ("node".equals(reader.getLocalName())) {
                    SceneNode node = parseNode(reader);
                    if (node.id != null && !node.id.isEmpty()) {
                        doc.libraryNodes.put(node.id, node);
                    }
                } else {
                    depth++;
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    private static void parseLibraryVisualScenes(XMLStreamReader reader, ColladaDocument doc) throws XMLStreamException {
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                if ("visual_scene".equals(reader.getLocalName())) {
                    VisualScene vs = parseVisualScene(reader);
                    if (vs.id != null && !vs.id.isEmpty()) {
                        doc.visualScenes.put(vs.id, vs);
                    } else {
                        doc.visualScenes.put("__default_" + doc.visualScenes.size(), vs);
                    }
                } else {
                    depth++;
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    private static VisualScene parseVisualScene(XMLStreamReader reader) throws XMLStreamException {
        VisualScene vs = new VisualScene();
        vs.id = reader.getAttributeValue(null, "id");
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                if ("node".equals(reader.getLocalName())) {
                    vs.nodes.add(parseNode(reader));
                } else {
                    skipElement(reader);
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        return vs;
    }

    private static SceneNode parseNode(XMLStreamReader reader) throws XMLStreamException {
        SceneNode node = new SceneNode();
        node.id = reader.getAttributeValue(null, "id");
        node.name = reader.getAttributeValue(null, "name");

        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                String tag = reader.getLocalName();
                switch (tag) {
                    case "matrix" -> {
                        float[] m = readFloatArray(reader, 16);
                        if (m.length >= 16) {
                            // COLLADA <matrix> is row-major; map to JOML column-major constructor.
                            Matrix4f mat = new Matrix4f(
                                    m[0], m[4], m[8], m[12],
                                    m[1], m[5], m[9], m[13],
                                    m[2], m[6], m[10], m[14],
                                    m[3], m[7], m[11], m[15]
                            );
                            node.localTransform.mul(mat);
                        }
                    }
                    case "translate" -> {
                        float[] t = readFloatArray(reader, 3);
                        if (t.length >= 3) {
                            node.localTransform.translate(t[0], t[1], t[2]);
                        }
                    }
                    case "rotate" -> {
                        float[] r = readFloatArray(reader, 4);
                        if (r.length >= 4) {
                            float lenSq = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
                            if (lenSq > 1.0e-12f) {
                                float invLen = (float) (1.0 / Math.sqrt(lenSq));
                                node.localTransform.rotate((float) Math.toRadians(r[3]),
                                        r[0] * invLen, r[1] * invLen, r[2] * invLen);
                            }
                        }
                    }
                    case "scale" -> {
                        float[] s = readFloatArray(reader, 3);
                        if (s.length >= 3) {
                            node.localTransform.scale(s[0], s[1], s[2]);
                        }
                    }
                    case "instance_geometry" -> {
                        GeometryInstance inst = parseInstanceGeometry(reader);
                        if (inst.geometryId != null) {
                            node.geometryInstances.add(inst);
                        }
                    }
                    case "instance_node" -> {
                        String ref = stripHash(reader.getAttributeValue(null, "url"));
                        if (ref != null) {
                            node.instanceNodeIds.add(ref);
                        }
                        skipElement(reader);
                    }
                    case "node" -> node.children.add(parseNode(reader));
                    default -> skipElement(reader);
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        return node;
    }

    private static GeometryInstance parseInstanceGeometry(XMLStreamReader reader) throws XMLStreamException {
        GeometryInstance inst = new GeometryInstance();
        inst.geometryId = stripHash(reader.getAttributeValue(null, "url"));

        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
                if ("instance_material".equals(reader.getLocalName())) {
                    String symbol = reader.getAttributeValue(null, "symbol");
                    String target = stripHash(reader.getAttributeValue(null, "target"));
                    if (symbol != null && target != null) {
                        inst.materialBindings.put(symbol, target);
                    }
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        return inst;
    }

    private static void parseScene(XMLStreamReader reader, ColladaDocument doc) throws XMLStreamException {
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
                if ("instance_visual_scene".equals(reader.getLocalName())) {
                    doc.activeVisualSceneId = stripHash(reader.getAttributeValue(null, "url"));
                }
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    // ---- Scene baking -------------------------------------------------------

    private static void bakeNodeRecursively(
            SceneNode node,
            ColladaDocument doc,
            String namespace,
            Matrix4f parentTransform,
            Map<String, DaeMeshLoader.RawGeometry> results,
            Set<String> exactCleanKeys,
            int recursionDepth
    ) {
        if (node == null || recursionDepth > 64) {
            return;
        }
        Matrix4f globalTransform = new Matrix4f(parentTransform).mul(node.localTransform);
        Matrix3f normalTransform = new Matrix3f(globalTransform);
        if (Math.abs(normalTransform.determinant()) > 1.0e-8f) {
            normalTransform.invert().transpose();
        } else {
            normalTransform.identity();
        }

        String rawNodeName = (node.name != null && !node.name.isEmpty())
                ? node.name
                : (node.id != null ? node.id : "");
        String cleanNodeName = DaeMeshLoader.cleanIdentifier(rawNodeName);

        if (!node.geometryInstances.isEmpty() && !cleanNodeName.isEmpty()) {
            DaeMeshLoader.RawGeometry baked = bakeNodeGeometries(node.geometryInstances, doc, globalTransform, normalTransform);
            if (baked != null) {
                String cleanKey = namespace + ":" + cleanNodeName;
                if (cleanNodeName.equals(rawNodeName)) {
                    exactCleanKeys.add(cleanKey);
                    results.put(cleanKey, baked);
                } else {
                    results.put(namespace + ":" + rawNodeName, baked);
                    if (!exactCleanKeys.contains(cleanKey)) {
                        results.put(cleanKey, baked);
                    }
                }
            }
        }

        for (String refId : node.instanceNodeIds) {
            SceneNode referenced = doc.libraryNodes.get(refId);
            if (referenced != null) {
                bakeNodeRecursively(referenced, doc, namespace, globalTransform, results, exactCleanKeys, recursionDepth + 1);
            }
        }
        for (SceneNode child : node.children) {
            bakeNodeRecursively(child, doc, namespace, globalTransform, results, exactCleanKeys, recursionDepth + 1);
        }
    }

    private static DaeMeshLoader.RawGeometry bakeNodeGeometries(
            List<GeometryInstance> instances,
            ColladaDocument doc,
            Matrix4f globalTransform,
            Matrix3f normalTransform
    ) {
        FloatList positions = new FloatList(256);
        FloatList normals = new FloatList(256);
        FloatList uvs = new FloatList(128);
        IntList indices = new IntList(256);
        List<DaeMeshLoader.SubMesh> subMeshes = new ArrayList<>();

        Vector3f tempPos = new Vector3f();
        Vector3f tempNorm = new Vector3f();

        for (GeometryInstance inst : instances) {
            GeometryData geom = doc.geometries.get(inst.geometryId);
            if (geom == null || geom.primitives.isEmpty()) {
                continue;
            }
            for (PrimitiveData prim : geom.primitives) {
                int subMeshStartIndex = indices.size();
                bakePrimitive(geom, prim, globalTransform, normalTransform, positions, normals, uvs, indices, tempPos, tempNorm);
                int subMeshIndexCount = indices.size() - subMeshStartIndex;
                if (subMeshIndexCount > 0) {
                    String materialName = resolveMaterialName(prim.materialSymbol, inst.materialBindings, doc.materials);
                    subMeshes.add(new DaeMeshLoader.SubMesh(materialName, subMeshStartIndex, subMeshIndexCount));
                }
            }
        }

        if (indices.isEmpty()) {
            return null;
        }

        DaeMeshLoader.RawGeometry raw = new DaeMeshLoader.RawGeometry();
        raw.positions = positions.toArray();
        raw.normals = normals.toArray();
        raw.uvs = uvs.toArray();
        raw.indices = indices.toArray();
        raw.vertexCount = positions.size() / 3;
        raw.indexCount = indices.size();
        raw.subMeshes = subMeshes;

        Vector3f meshOrigin = new Vector3f();
        globalTransform.transformPosition(meshOrigin);
        raw.originX = meshOrigin.x;
        raw.originY = meshOrigin.y;
        raw.originZ = meshOrigin.z;

        Vector3f meshAxisX = new Vector3f(1.0f, 0.0f, 0.0f);
        Vector3f meshAxisY = new Vector3f(0.0f, 1.0f, 0.0f);
        Vector3f meshAxisZ = new Vector3f(0.0f, 0.0f, 1.0f);
        globalTransform.transformDirection(meshAxisX);
        globalTransform.transformDirection(meshAxisY);
        globalTransform.transformDirection(meshAxisZ);
        DaeMeshLoader.orthonormalizeObjectAxes(meshAxisX, meshAxisY, meshAxisZ);
        raw.axisXX = meshAxisX.x;
        raw.axisXY = meshAxisX.y;
        raw.axisXZ = meshAxisX.z;
        raw.axisYX = meshAxisY.x;
        raw.axisYY = meshAxisY.y;
        raw.axisYZ = meshAxisY.z;
        raw.axisZX = meshAxisZ.x;
        raw.axisZY = meshAxisZ.y;
        raw.axisZZ = meshAxisZ.z;
        return raw;
    }

    private static void bakePrimitive(
            GeometryData geom,
            PrimitiveData prim,
            Matrix4f globalTransform,
            Matrix3f normalTransform,
            FloatList outPositions,
            FloatList outNormals,
            FloatList outUvs,
            IntList outIndices,
            Vector3f tempPos,
            Vector3f tempNorm
    ) {
        FloatSource posSource = null;
        int posOffset = -1;
        FloatSource normSource = null;
        int normOffset = -1;
        FloatSource uvSource = null;
        int uvOffset = -1;
        int chosenUvSet = Integer.MAX_VALUE;

        for (InputRef input : prim.inputs) {
            switch (input.semantic) {
                case "VERTEX" -> {
                    if (geom.verticesId != null && geom.verticesId.equals(input.sourceId)) {
                        String posId = geom.vertexInputs.get("POSITION");
                        if (posId != null) {
                            posSource = geom.sources.get(posId);
                            posOffset = input.offset;
                        }
                        if (normSource == null && geom.vertexInputs.containsKey("NORMAL")) {
                            normSource = geom.sources.get(geom.vertexInputs.get("NORMAL"));
                            normOffset = input.offset;
                        }
                        if (uvSource == null && geom.vertexInputs.containsKey("TEXCOORD")) {
                            uvSource = geom.sources.get(geom.vertexInputs.get("TEXCOORD"));
                            uvOffset = input.offset;
                            chosenUvSet = 0;
                        }
                    }
                }
                case "POSITION" -> {
                    if (posSource == null) {
                        posSource = geom.sources.get(input.sourceId);
                        posOffset = input.offset;
                    }
                }
                case "NORMAL" -> {
                    normSource = geom.sources.get(input.sourceId);
                    normOffset = input.offset;
                }
                case "TEXCOORD" -> {
                    int effectiveSet = input.set < 0 ? 0 : input.set;
                    if (uvSource == null || effectiveSet < chosenUvSet) {
                        FloatSource candidate = geom.sources.get(input.sourceId);
                        if (candidate != null) {
                            uvSource = candidate;
                            uvOffset = input.offset;
                            chosenUvSet = effectiveSet;
                        }
                    }
                }
                default -> {
                }
            }
        }

        if (posSource == null || posSource.values == null || posOffset < 0) {
            return;
        }
        int inputStride = prim.maxOffset + 1;
        if (inputStride <= 0) {
            return;
        }

        int baseVertex = outPositions.size() / 3;
        int baseIndex = outIndices.size();
        Map<VertexKey, Integer> vertexMap = new HashMap<>();

        if (prim.kind == PrimitiveKind.TRIANGLES) {
            int[] p = prim.indices;
            if (p == null) return;
            int totalCorners = p.length / inputStride;
            int triCount = totalCorners / 3;
            for (int t = 0; t < triCount; t++) {
                int c0 = t * 3;
                emitTriangle(p, c0, c0 + 1, c0 + 2, inputStride,
                        posSource, posOffset, normSource, normOffset, uvSource, uvOffset,
                        globalTransform, normalTransform, outPositions, outNormals, outUvs, outIndices,
                        vertexMap, tempPos, tempNorm);
            }
        } else if (prim.kind == PrimitiveKind.POLYLIST) {
            int[] p = prim.indices;
            int[] vcounts = prim.vcounts;
            if (p == null || vcounts == null) return;
            int totalCorners = p.length / inputStride;
            int corner = 0;
            for (int n : vcounts) {
                if (n < 0 || corner + n > totalCorners) {
                    break;
                }
                for (int k = 1; k < n - 1; k++) {
                    emitTriangle(p, corner, corner + k, corner + k + 1, inputStride,
                            posSource, posOffset, normSource, normOffset, uvSource, uvOffset,
                            globalTransform, normalTransform, outPositions, outNormals, outUvs, outIndices,
                            vertexMap, tempPos, tempNorm);
                }
                corner += n;
            }
        } else if (prim.kind == PrimitiveKind.POLYGONS) {
            for (int[] p : prim.polygonIndices) {
                if (p == null) continue;
                int n = p.length / inputStride;
                for (int k = 1; k < n - 1; k++) {
                    emitTriangle(p, 0, k, k + 1, inputStride,
                            posSource, posOffset, normSource, normOffset, uvSource, uvOffset,
                            globalTransform, normalTransform, outPositions, outNormals, outUvs, outIndices,
                            vertexMap, tempPos, tempNorm);
                }
            }
        }

        // Generate smooth normals when the COLLADA primitive omits them (matching aiProcess_GenSmoothNormals).
        if (normSource == null && outIndices.size() > baseIndex) {
            generateSmoothNormals(outPositions, outNormals, outIndices, baseVertex, outPositions.size() / 3, baseIndex, outIndices.size());
        }
    }

    private static void emitTriangle(
            int[] p,
            int c0, int c1, int c2,
            int inputStride,
            FloatSource posSource, int posOffset,
            FloatSource normSource, int normOffset,
            FloatSource uvSource, int uvOffset,
            Matrix4f globalTransform,
            Matrix3f normalTransform,
            FloatList outPositions,
            FloatList outNormals,
            FloatList outUvs,
            IntList outIndices,
            Map<VertexKey, Integer> vertexMap,
            Vector3f tempPos,
            Vector3f tempNorm
    ) {
        int i0 = emitCorner(p, c0, inputStride, posSource, posOffset, normSource, normOffset, uvSource, uvOffset,
                globalTransform, normalTransform, outPositions, outNormals, outUvs, vertexMap, tempPos, tempNorm);
        int i1 = emitCorner(p, c1, inputStride, posSource, posOffset, normSource, normOffset, uvSource, uvOffset,
                globalTransform, normalTransform, outPositions, outNormals, outUvs, vertexMap, tempPos, tempNorm);
        int i2 = emitCorner(p, c2, inputStride, posSource, posOffset, normSource, normOffset, uvSource, uvOffset,
                globalTransform, normalTransform, outPositions, outNormals, outUvs, vertexMap, tempPos, tempNorm);
        if (i0 >= 0 && i1 >= 0 && i2 >= 0) {
            outIndices.add(i0);
            outIndices.add(i1);
            outIndices.add(i2);
        }
    }

    private static int emitCorner(
            int[] p,
            int corner,
            int inputStride,
            FloatSource posSource, int posOffset,
            FloatSource normSource, int normOffset,
            FloatSource uvSource, int uvOffset,
            Matrix4f globalTransform,
            Matrix3f normalTransform,
            FloatList outPositions,
            FloatList outNormals,
            FloatList outUvs,
            Map<VertexKey, Integer> vertexMap,
            Vector3f tempPos,
            Vector3f tempNorm
    ) {
        int base = corner * inputStride;
        int posIdx = p[base + posOffset];
        int normIdx = (normSource != null && normOffset >= 0) ? p[base + normOffset] : -1;
        int uvIdx = (uvSource != null && uvOffset >= 0) ? p[base + uvOffset] : -1;

        int posBase = posIdx * posSource.stride;
        if (posIdx < 0 || posBase + 2 >= posSource.values.length) {
            return -1;
        }

        tempPos.set(posSource.values[posBase], posSource.values[posBase + 1], posSource.values[posBase + 2]);
        globalTransform.transformPosition(tempPos);

        float nx = 0.0f, ny = 0.0f, nz = 0.0f;
        if (normSource != null && normSource.values != null && normIdx >= 0
                && normIdx * normSource.stride + 2 < normSource.values.length) {
            int nb = normIdx * normSource.stride;
            tempNorm.set(normSource.values[nb], normSource.values[nb + 1], normSource.values[nb + 2]);
            normalTransform.transform(tempNorm);
            if (tempNorm.lengthSquared() > 1.0e-12f) {
                tempNorm.normalize();
            } else {
                tempNorm.set(0.0f, 0.0f, 1.0f);
            }
            nx = tempNorm.x;
            ny = tempNorm.y;
            nz = tempNorm.z;
        }

        float u = 0.0f, v = 0.0f;
        if (uvSource != null && uvSource.values != null && uvIdx >= 0
                && uvIdx * uvSource.stride + 1 < uvSource.values.length) {
            int ub = uvIdx * uvSource.stride;
            u = uvSource.values[ub];
            v = 1.0f - uvSource.values[ub + 1];
        }

        // Deduplicate by final vertex attribute values (matching aiProcess_JoinIdenticalVertices),
        // because exporters such as Blender often assign unique normal indices per face corner
        // even when the position, normal, and UV values are identical.
        VertexKey key = new VertexKey(
                canonicalFloatBits(tempPos.x), canonicalFloatBits(tempPos.y), canonicalFloatBits(tempPos.z),
                canonicalFloatBits(nx), canonicalFloatBits(ny), canonicalFloatBits(nz),
                canonicalFloatBits(u), canonicalFloatBits(v)
        );
        Integer existing = vertexMap.get(key);
        if (existing != null) {
            return existing;
        }

        int vertexIndex = outPositions.size() / 3;
        vertexMap.put(key, vertexIndex);

        outPositions.add(tempPos.x);
        outPositions.add(tempPos.y);
        outPositions.add(tempPos.z);

        outNormals.add(nx);
        outNormals.add(ny);
        outNormals.add(nz);

        outUvs.add(u);
        outUvs.add(v);

        return vertexIndex;
    }

    private static int canonicalFloatBits(float value) {
        return value == 0.0f ? 0 : Float.floatToRawIntBits(value);
    }

    private static void generateSmoothNormals(
            FloatList positions,
            FloatList normals,
            IntList indices,
            int startVertex,
            int endVertex,
            int startIndex,
            int endIndex
    ) {
        for (int i = startIndex; i + 2 < endIndex; i += 3) {
            int i0 = indices.get(i);
            int i1 = indices.get(i + 1);
            int i2 = indices.get(i + 2);
            float x0 = positions.get(i0 * 3), y0 = positions.get(i0 * 3 + 1), z0 = positions.get(i0 * 3 + 2);
            float e1x = positions.get(i1 * 3) - x0;
            float e1y = positions.get(i1 * 3 + 1) - y0;
            float e1z = positions.get(i1 * 3 + 2) - z0;
            float e2x = positions.get(i2 * 3) - x0;
            float e2y = positions.get(i2 * 3 + 1) - y0;
            float e2z = positions.get(i2 * 3 + 2) - z0;
            float nx = e1y * e2z - e1z * e2y;
            float ny = e1z * e2x - e1x * e2z;
            float nz = e1x * e2y - e1y * e2x;
            addNormal(normals, i0, nx, ny, nz);
            addNormal(normals, i1, nx, ny, nz);
            addNormal(normals, i2, nx, ny, nz);
        }
        for (int v = startVertex; v < endVertex; v++) {
            float nx = normals.get(v * 3);
            float ny = normals.get(v * 3 + 1);
            float nz = normals.get(v * 3 + 2);
            float lenSq = nx * nx + ny * ny + nz * nz;
            if (lenSq > 1.0e-12f) {
                float inv = (float) (1.0 / Math.sqrt(lenSq));
                normals.set(v * 3, nx * inv);
                normals.set(v * 3 + 1, ny * inv);
                normals.set(v * 3 + 2, nz * inv);
            } else {
                normals.set(v * 3, 0.0f);
                normals.set(v * 3 + 1, 0.0f);
                normals.set(v * 3 + 2, 1.0f);
            }
        }
    }

    private static void addNormal(FloatList normals, int vertex, float nx, float ny, float nz) {
        int base = vertex * 3;
        normals.set(base, normals.get(base) + nx);
        normals.set(base + 1, normals.get(base + 1) + ny);
        normals.set(base + 2, normals.get(base + 2) + nz);
    }

    private static String resolveMaterialName(
            String symbol,
            Map<String, String> bindings,
            Map<String, String> materials
    ) {
        if (symbol == null || symbol.isEmpty()) {
            return "default";
        }
        String boundTarget = bindings.get(symbol);
        if (boundTarget != null) {
            String matName = materials.get(boundTarget);
            if (matName != null && !matName.isEmpty()) {
                return matName;
            }
            return boundTarget;
        }
        String direct = materials.get(symbol);
        return (direct != null && !direct.isEmpty()) ? direct : symbol;
    }

    // ---- Streaming primitive array readers ----------------------------------

    private static float[] readFloatArray(XMLStreamReader reader, int countHint) throws XMLStreamException {
        FloatList out = new FloatList(Math.max(16, countHint));
        StringBuilder token = new StringBuilder(32);
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.CHARACTERS || event == XMLStreamConstants.CDATA) {
                char[] chars = reader.getTextCharacters();
                int start = reader.getTextStart();
                int end = start + reader.getTextLength();
                for (int i = start; i < end; i++) {
                    char c = chars[i];
                    if (c <= ' ') {
                        if (token.length() > 0) {
                            out.add(parseFloatToken(token));
                            token.setLength(0);
                        }
                    } else {
                        token.append(c);
                    }
                }
            } else if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        if (token.length() > 0) {
            out.add(parseFloatToken(token));
        }
        return out.toArray();
    }

    private static int[] readIntArray(XMLStreamReader reader, int countHint) throws XMLStreamException {
        IntList out = new IntList(Math.max(16, countHint));
        int current = 0;
        boolean inNumber = false;
        boolean negative = false;
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.CHARACTERS || event == XMLStreamConstants.CDATA) {
                char[] chars = reader.getTextCharacters();
                int start = reader.getTextStart();
                int end = start + reader.getTextLength();
                for (int i = start; i < end; i++) {
                    char c = chars[i];
                    if (c <= ' ') {
                        if (inNumber) {
                            out.add(negative ? -current : current);
                            current = 0;
                            inNumber = false;
                            negative = false;
                        }
                    } else if (c == '-' && !inNumber) {
                        negative = true;
                        inNumber = true;
                    } else if (c >= '0' && c <= '9') {
                        current = current * 10 + (c - '0');
                        inNumber = true;
                    }
                }
            } else if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
        if (inNumber) {
            out.add(negative ? -current : current);
        }
        return out.toArray();
    }

    private static float parseFloatToken(StringBuilder token) {
        try {
            return Float.parseFloat(token.toString());
        } catch (NumberFormatException e) {
            return 0.0f;
        }
    }

    private static int parseIntAttr(XMLStreamReader reader, String attrName, int fallback) {
        String value = reader.getAttributeValue(null, attrName);
        if (value == null || value.isEmpty()) {
            return fallback;
        }
        try {
            return Integer.parseInt(value.trim());
        } catch (NumberFormatException e) {
            return fallback;
        }
    }

    private static String stripHash(String ref) {
        if (ref == null || ref.isEmpty()) {
            return null;
        }
        return ref.charAt(0) == '#' ? ref.substring(1) : ref;
    }

    private static void skipElement(XMLStreamReader reader) throws XMLStreamException {
        int depth = 1;
        while (depth > 0 && reader.hasNext()) {
            int event = reader.next();
            if (event == XMLStreamConstants.START_ELEMENT) {
                depth++;
            } else if (event == XMLStreamConstants.END_ELEMENT) {
                depth--;
            }
        }
    }

    // ---- Internal data structures -------------------------------------------

    private enum PrimitiveKind {
        TRIANGLES,
        POLYLIST,
        POLYGONS
    }

    private static final class ColladaDocument {
        float unitMeter = 1.0f;
        String activeVisualSceneId;
        final Map<String, String> materials = new HashMap<>();
        final Map<String, GeometryData> geometries = new HashMap<>();
        final Map<String, SceneNode> libraryNodes = new HashMap<>();
        final Map<String, VisualScene> visualScenes = new HashMap<>();
    }

    private static final class FloatSource {
        String id;
        float[] values;
        int stride = 1;
    }

    private static final class GeometryData {
        String id;
        String verticesId;
        final Map<String, FloatSource> sources = new HashMap<>();
        final Map<String, String> vertexInputs = new HashMap<>();
        final List<PrimitiveData> primitives = new ArrayList<>();
    }

    private record InputRef(String semantic, String sourceId, int offset, int set) {
    }

    private static final class PrimitiveData {
        PrimitiveKind kind;
        String materialSymbol;
        final List<InputRef> inputs = new ArrayList<>();
        int maxOffset = -1;
        int[] vcounts;
        int[] indices;
        final List<int[]> polygonIndices = new ArrayList<>();
    }

    private static final class VisualScene {
        String id;
        final List<SceneNode> nodes = new ArrayList<>();
    }

    private static final class SceneNode {
        String id;
        String name;
        final Matrix4f localTransform = new Matrix4f().identity();
        final List<GeometryInstance> geometryInstances = new ArrayList<>();
        final List<String> instanceNodeIds = new ArrayList<>();
        final List<SceneNode> children = new ArrayList<>();
    }

    private static final class GeometryInstance {
        String geometryId;
        final Map<String, String> materialBindings = new HashMap<>();
    }

    private record VertexKey(int px, int py, int pz, int nx, int ny, int nz, int u, int v) {
    }

    private static final class FloatList {
        private float[] data;
        private int size;

        FloatList(int initialCapacity) {
            this.data = new float[Math.max(16, initialCapacity)];
        }

        void add(float value) {
            if (size == data.length) {
                data = Arrays.copyOf(data, data.length + (data.length >> 1) + 16);
            }
            data[size++] = value;
        }

        float get(int index) {
            return data[index];
        }

        void set(int index, float value) {
            data[index] = value;
        }

        int size() {
            return size;
        }

        float[] toArray() {
            return Arrays.copyOf(data, size);
        }
    }

    private static final class IntList {
        private int[] data;
        private int size;

        IntList(int initialCapacity) {
            this.data = new int[Math.max(16, initialCapacity)];
        }

        void add(int value) {
            if (size == data.length) {
                data = Arrays.copyOf(data, data.length + (data.length >> 1) + 16);
            }
            data[size++] = value;
        }

        int get(int index) {
            return data[index];
        }

        int size() {
            return size;
        }

        boolean isEmpty() {
            return size == 0;
        }

        int[] toArray() {
            return Arrays.copyOf(data, size);
        }
    }
}
