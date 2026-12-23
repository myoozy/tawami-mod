// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.visuals.model;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import org.msgpack.core.MessagePack;
import org.msgpack.core.MessagePacker;
import io.airlift.compress.zstd.ZstdCompressor;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import static org.junit.jupiter.api.Assertions.*;

class BinaryShapeFallbackTest {
    static byte[] floats(float... values) {
        var b = ByteBuffer.allocate(values.length * 4).order(ByteOrder.LITTLE_ENDIAN);
        for (float v : values) b.putFloat(v);
        return b.array();
    }
    static byte[] ints(int... values) {
        var b = ByteBuffer.allocate(values.length * 4).order(ByteOrder.LITTLE_ENDIAN);
        for (int v : values) b.putInt(v);
        return b.array();
    }
    static void vector(MessagePacker p, int stride, byte[] raw) throws IOException {
        p.packInt(raw.length / stride).packInt(stride)
                .packBinaryHeader(raw.length).writePayload(raw);
    }
    static void numbers(MessagePacker p, int... n) throws IOException {
        for (int v : n) p.packInt(v);
    }
    static byte[] fixture(int index, int material, boolean compress) throws Exception {
        byte[] body;
        try (var p = MessagePack.newDefaultBufferPacker()) {
            numbers(p, 0, 0, 0, 0);
            p.packArrayHeader(3);
            numbers(p, 0, 0, 0);
            p.packArrayHeader(6);
            for (float value : new float[]{0,0,0,1,1,0}) p.packFloat(value);
            vector(p, 20, ints(0,-1,-1,-1,-1));
            vector(p, 24, ints(0, 1, 0, 0, 0, 0));
            for (int i = 2; i < 19; i++) {
                if (i == 6) vector(p, 8, new byte[]{0,0,0,0,0,0,-1,127});
                else if (i == 7) vector(p, 12, floats(0,0,0));
                else vector(p, 1, new byte[0]);
            }
            p.packInt(1).packString("synthetic_triangle").packInt(1);
            numbers(p, 0, 1, 1, -1);
            p.packArrayHeader(6);
            numbers(p, 0, 0, 0, 1, 1, 0);
            p.packArrayHeader(3);
            numbers(p, 0, 0, 0, 1);
            vector(p, 12, floats(0,0,0, 1,0,0, 0,1,0));
            vector(p, 8, floats(0,0, 1,0, 0,1));
            vector(p, 1, new byte[0]);
            vector(p, 1, new byte[0]);
            vector(p, 12, floats(0,0,1, 0,0,1, 0,0,1));
            vector(p, 1, new byte[0]);
            vector(p, 12, ints(0, 3, material));
            // Clockwise on disk, with an authored +Z normal.
            vector(p, 4, ints(0, index, 1));
            vector(p, 1, new byte[0]);
            p.packInt(3).packInt(0);
            p.packInt(0).packInt(1).packString("synthetic_mat");
            numbers(p, 0, 0, 0, 0, 0, 0);
            body = p.toByteArray();
        }
        if (compress) {
            var compressor = new ZstdCompressor();
            byte[] target = new byte[compressor.maxCompressedLength(body.length)];
            int written = compressor.compress(body, 0, body.length, target, 0, target.length);
            body = Arrays.copyOf(target, written);
        }
        byte[] header;
        try (var p = MessagePack.newDefaultBufferPacker()) {
            p.packMapHeader(3).packString("compression").packBoolean(compress)
                    .packString("bodysize").packInt(body.length)
                    .packString("objectNames").packArrayHeader(1).packString("synthetic_triangle");
            header = p.toByteArray();
        }
        return ByteBuffer.allocate(8 + header.length + body.length).order(ByteOrder.LITTLE_ENDIAN)
                .putInt(31).putInt(header.length).put(header).put(body).array();
    }

    @Test
    void loadsBothBinaryExtensions(@TempDir Path root) throws Exception {
        for (String extension : List.of("dts", "cdae")) {
            String ns = "fixture_" + extension;
            Path dir = Files.createDirectories(root.resolve("vehicles").resolve(ns));
            Files.write(dir.resolve("shape." + extension), fixture(2, 0, true));
            try {
                DaeMeshLoader.requireMeshes(List.of(root.toFile()), ns, List.of("synthetic_triangle"));
                var geometry = DaeMeshLoader.resolveMesh(ns, "synthetic_triangle");
                assertNotNull(geometry, extension);
                assertEquals(3, geometry.indexCount);
                assertArrayEquals(new int[]{0, 1, 2}, geometry.indices);
                assertArrayEquals(new float[]{0,0,1, 0,0,1, 0,0,1}, geometry.normals);
            } finally {
                DaeMeshLoader.releaseVehicleModels(ns);
            }
        }
    }

    @Test
    void retriesAfterReleaseAndRejectsBadGeometry(@TempDir Path root) throws Exception {
        String ns = "fixture_retry";
        var roots = List.of(root.toFile());
        Path file = Files.createDirectories(root.resolve("vehicles").resolve(ns)).resolve("retry.DTS");
        byte[] valid = fixture(2, 0, false);
        for (byte[] bytes : List.of(Arrays.copyOf(valid, 7), fixture(3, 0, true),
                fixture(2, 1, false), fixture(2, 0x40000000, false), valid)) {
            Files.write(file, bytes);
            try {
                DaeMeshLoader.requireMeshes(roots, ns, List.of("synthetic_triangle"));
                var geometry = DaeMeshLoader.resolveMesh(ns, "synthetic_triangle");
                if (bytes == valid) {
                    assertNotNull(geometry);
                    assertEquals("synthetic_mat", geometry.subMeshes.get(0).materialName);
                    assertArrayEquals(new int[]{0,1,2}, geometry.indices);
                    assertArrayEquals(new float[]{0,0,1,0,0,1}, geometry.uvs);
                } else assertNull(geometry);
            } finally {
                DaeMeshLoader.releaseVehicleModels(ns);
            }
        }
    }

    @Test
    void prefersColladaWhenBothProvideTheSameName(@TempDir Path root) throws Exception {
        String ns = "fixture_priority";
        Path dir = Files.createDirectories(root.resolve("vehicles").resolve(ns));
        Files.write(dir.resolve("shape.dts"), fixture(2, 0, false));
        Files.writeString(dir.resolve("shape.dae"), """
            <COLLADA>
              <library_geometries><geometry id="geom" name="synthetic_triangle"><mesh>
                <source id="positions"><float_array id="position_array" count="9">5 0 0 6 0 0 5 1 0</float_array>
                  <technique_common><accessor source="#position_array" count="3" stride="3">
                    <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
                  </accessor></technique_common>
                </source>
                <vertices id="verts"><input semantic="POSITION" source="#positions"/></vertices>
                <triangles count="1"><input semantic="VERTEX" source="#verts" offset="0"/><p>0 1 2</p></triangles>
              </mesh></geometry></library_geometries>
              <library_visual_scenes><visual_scene id="scene"><node id="node" name="synthetic_triangle">
                <instance_geometry url="#geom"/>
              </node></visual_scene></library_visual_scenes>
              <scene><instance_visual_scene url="#scene"/></scene>
            </COLLADA>
            """);
        try {
            DaeMeshLoader.requireMeshes(List.of(root.toFile()), ns, List.of("synthetic_triangle"));
            var geometry = DaeMeshLoader.resolveMesh(ns, "synthetic_triangle");
            assertNotNull(geometry);
            assertEquals(5f, geometry.positions[0], 1e-5f);
        } finally {
            DaeMeshLoader.releaseVehicleModels(ns);
        }
    }
}
