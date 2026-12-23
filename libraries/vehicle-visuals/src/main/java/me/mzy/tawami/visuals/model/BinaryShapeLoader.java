// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.visuals.model;

import io.airlift.compress.zstd.ZstdInputStream;
import org.msgpack.core.MessagePack;
import org.msgpack.core.MessageUnpacker;

import java.io.*;
import java.nio.*;
import java.util.*;

import static java.nio.ByteOrder.LITTLE_ENDIAN;

/** Local-space static geometry only. Public format: https://documentation.beamng.com/modding/file_formats/cdae/ */
final class BinaryShapeLoader {
    record Part(int start, int count, int material) {}
    record Mesh(String name, int node, float[] positions, float[] normals, float[] uvs,
                int[] indices, List<Part> parts) {}
    record Shape(List<Mesh> meshes, List<String> materials, BinaryShapeFrames frames) {}
    private record Vector(int count, int stride, ByteBuffer bytes) {
        void expect(int n, int width) throws IOException {
            check(count == n && stride == width, "Unexpected vector layout");
        }
        float[] floats(int n, int width) throws IOException {
            expect(n, width * Float.BYTES);
            float[] values = new float[n * width];
            bytes.asFloatBuffer().get(values);
            for (float f : values) check(Float.isFinite(f), "Nonfinite vertex attribute");
            return values;
        }
    }

    private static final int MAX_BODY = 128 << 20;
    private static final int MAX_ITEMS = 100_000;
    private static final MessagePack.UnpackerConfig CONFIG =
            new MessagePack.UnpackerConfig().withStringSizeLimit(64 << 10);
    private final MessageUnpacker in;
    private final int length;

    private BinaryShapeLoader(MessageUnpacker in, int length) {
        this.in = in;
        this.length = length;
    }

    private static void check(boolean valid, String reason) throws IOException {
        if (!valid) throw new IOException(reason);
    }

    private static int bounded(int n, int max) throws IOException {
        check(n >= 0 && n <= max, "Count outside loader limits");
        return n;
    }

    private static Shape read(InputStream source) throws IOException {
        try {
            return decode(source);
        } catch (RuntimeException e) {
            throw new IOException("Invalid shape encoding", e);
        }
    }

    private record Header(boolean compressed, int stored, Set<String> names) {}

    static Set<String> names(InputStream source) throws IOException {
        return header(source).names;
    }

    /** Publish only after all geometry and material references have been validated. */
    static Map<String, DaeMeshLoader.RawGeometry> parse(InputStream input) throws IOException {
        Shape shape = read(input);
        Map<String, DaeMeshLoader.RawGeometry> result = new HashMap<>();
        for (Mesh mesh : shape.meshes) {
            result.put(mesh.name, shape.frames.bake(mesh, shape.materials));
        }
        return result;
    }

    private static Header header(InputStream source) throws IOException {
        byte[] prefix = source.readNBytes(8);
        check(prefix.length == 8 && prefix[0] == 31, "Expected v31");
        int size = bounded(ByteBuffer.wrap(prefix).order(LITTLE_ENDIAN).getInt(4), 4 << 20);
        byte[] header = source.readNBytes(size);
        check(header.length == size, "Truncated header");
        Boolean compressed = null;
        int stored = -1;
        Set<String> declared = new HashSet<>();
        try (var h = CONFIG.newUnpacker(header)) {
            int fields = bounded(h.unpackMapHeader(), 128);
            for (int i = 0; i < fields; i++) {
                switch (h.unpackString()) {
                    case "compression" -> compressed = h.unpackBoolean();
                    case "bodysize" -> stored = bounded(h.unpackInt(), MAX_BODY);
                    case "objectNames" -> {
                        int n = bounded(h.unpackArrayHeader(), MAX_ITEMS);
                        for (int j = 0; j < n; j++) check(declared.add(h.unpackString()), "Duplicate object");
                    }
                    default -> h.skipValue();
                }
            }
            check(!h.hasNext() && compressed != null && stored > 0, "Invalid header");
        }
        return new Header(compressed, stored, declared);
    }

    private static Shape decode(InputStream source) throws IOException {
        Header header = header(source);
        int stored = header.stored;
        byte[] body = source.readNBytes(stored);
        check(body.length == stored && source.read() == -1, "Stored length mismatch");
        if (header.compressed) {
            try (var zstd = new ZstdInputStream(new ByteArrayInputStream(body))) {
                body = zstd.readNBytes(MAX_BODY + 1);
                check(body.length <= MAX_BODY, "Decoded body too large");
            }
        }
        try (var unpacker = CONFIG.newUnpacker(body)) {
            return new BinaryShapeLoader(unpacker, body.length).shape(header.names);
        }
    }

    private Vector vector() throws IOException {
        int n = bounded(in.unpackInt(), MAX_BODY);
        int stride = bounded(in.unpackInt(), 4096);
        int bytes = in.unpackBinaryHeader();
        check(bytes >= 0 && bytes == (long) n * stride && bytes <= length - in.getTotalReadBytes(),
                "Invalid vector size");
        return new Vector(n, stride, ByteBuffer.wrap(in.readPayload(bytes)).order(LITTLE_ENDIAN));
    }

    private Shape shape(Set<String> declared) throws IOException {
        in.skipValue(5);
        check(in.unpackArrayHeader() == 6, "Invalid shape bounds");
        float[] bounds = new float[6];
        for (int i = 0; i < bounds.length; i++) {
            bounds[i] = in.unpackFloat();
            check(Float.isFinite(bounds[i]), "Nonfinite bounds");
        }
        Vector nodes = vector(), objects = vector();
        for (int i = 2; i < 6; i++) vector();
        Vector rotations = vector(), translations = vector();
        bounded(nodes.count, MAX_ITEMS);
        nodes.expect(nodes.count, 20);
        rotations.expect(nodes.count, 8);
        translations.expect(nodes.count, 12);
        BinaryShapeFrames frames = new BinaryShapeFrames(nodes.count, nodes.bytes, rotations.bytes, translations.bytes);
        for (int i = 8; i < 19; i++) vector();
        String[] names = new String[bounded(in.unpackInt(), MAX_ITEMS)];
        for (int i = 0; i < names.length; i++) names[i] = in.unpackString();
        int count = bounded(in.unpackInt(), MAX_ITEMS);
        objects.expect(count, 24);
        List<Mesh> meshes = new ArrayList<>(count);
        for (int i = 0; i < count; i++) {
            int base = 24 * i;
            String name = names[bounded(objects.bytes.getInt(base), names.length - 1)];
            check(declared.remove(name), "Undeclared or repeated object");
            check(objects.bytes.getInt(base + 4) == 1 && objects.bytes.getInt(base + 8) == i,
                    "Expected one ordered mesh per object");
            int node = objects.bytes.getInt(base + 12);
            check(node >= -1 && node < nodes.count, "Invalid node");
            meshes.add(mesh(name, node));
        }
        check(declared.isEmpty() && in.unpackInt() == 0, "Missing objects or animation sequences");
        int numMaterials = bounded(in.unpackInt(), MAX_ITEMS);
        List<String> materials = new ArrayList<>(numMaterials);
        for (int i = 0; i < numMaterials; i++) {
            materials.add(in.unpackString());
            in.skipValue(6);
        }
        for (Mesh mesh : meshes)
            for (Part part : mesh.parts) check(part.material < numMaterials, "Invalid material index");
        check(!in.hasNext(), "Unexpected trailing data");
        return new Shape(List.copyOf(meshes), List.copyOf(materials), frames);
    }

    private Mesh mesh(String name, int node) throws IOException {
        check(in.unpackInt() == 0 && in.unpackInt() == 1 && in.unpackInt() == 1 && in.unpackInt() == -1,
                "Only standalone single-frame standard meshes supported");
        in.skipValue(3);
        Vector vertices = vector(), uv = vector();
        vector(); vector(); // secondary UV and colors
        Vector normals = vector();
        vector(); // encoded normals
        Vector primitives = vector(), indices = vector();
        vector(); // tangents
        int n = vertices.count;
        check(n > 0 && in.unpackInt() == n, "Invalid vertex count");
        in.unpackLong(); // flags
        check(indices.stride == 4 && indices.count > 0 && primitives.stride == 12, "Invalid draw layout");
        int[] elements = new int[indices.count];
        indices.bytes.asIntBuffer().get(elements);
        for (int index : elements) bounded(index, n - 1);
        List<Part> parts = new ArrayList<>();
        int end = 0;
        bounded(primitives.count, MAX_ITEMS);
        for (int i = 0; i < primitives.count; i++) {
            int start = primitives.bytes.getInt(), size = primitives.bytes.getInt(), flags = primitives.bytes.getInt();
            check(start == end && size > 0 && size % 3 == 0 && size <= elements.length - end
                    && (flags >>> 30) == 0, "Invalid triangle range");
            parts.add(new Part(start, size, flags & 0x0fffffff));
            end += size;
        }
        check(end == elements.length, "Incomplete triangle coverage");
        // v31 triangle lists wind opposite to COLLADA for the same positions and
        // normals. Reverse each face once, keeping the material ranges intact.
        for (int i = 0; i < elements.length; i += 3) {
            int second = elements[i + 1];
            elements[i + 1] = elements[i + 2];
            elements[i + 2] = second;
        }
        return new Mesh(name, node, vertices.floats(n, 3), normals.floats(n, 3), uv.floats(n, 2),
                elements, List.copyOf(parts));
    }
}
