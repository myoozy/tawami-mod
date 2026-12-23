// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.visuals.model;

import java.io.IOException;
import java.nio.ByteBuffer;
import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3f;
import me.mzy.tawami.visuals.model.DaeMeshLoader.RawGeometry;

final class BinaryShapeFrames {
    private final Matrix4f[] world;

    BinaryShapeFrames(int count, ByteBuffer nodes, ByteBuffer rotations, ByteBuffer translations) throws IOException {
        world = new Matrix4f[count];
        int[] parents = new int[count];
        for (int i = 0; i < count; i++) {
            int parent = nodes.getInt(20 * i + 4);
            if (parent < -1 || parent >= count) throw new IOException("Invalid parent");
            parents[i] = parent;
            // Candidate XYZW convention. Nonidentity rotations require independent paired evidence.
            Quaternionf q = new Quaternionf(rotations.getShort(), rotations.getShort(),
                    rotations.getShort(), rotations.getShort());
            if (q.lengthSquared() == 0) throw new IOException("Zero rotation");
            if (q.x != 0 || q.y != 0 || q.z != 0)
                throw new IOException("Nonidentity node rotations are not yet supported");
            Vector3f t = new Vector3f(translations.getFloat(), translations.getFloat(), translations.getFloat());
            if (!t.isFinite()) throw new IOException("Nonfinite translation");
            world[i] = new Matrix4f().translation(t).rotate(q.normalize());
        }
        // Walk each parent chain once, including parents stored after children.
        byte[] state = new byte[count];
        int[] path = new int[count];
        for (int i = 0; i < count; i++) {
            int depth = 0, p = i;
            while (p >= 0 && state[p] == 0) {
                state[p] = 1;
                path[depth++] = p;
                p = parents[p];
            }
            if (p >= 0 && state[p] == 1) throw new IOException("Parent cycle");
            while (depth > 0) {
                int child = path[--depth];
                int parent = parents[child];
                if (parent >= 0) world[parent].mul(world[child], world[child]);
                if (!world[child].isFinite()) throw new IOException("Invalid world transform");
                state[child] = 2;
            }
        }
    }

    RawGeometry bake(BinaryShapeLoader.Mesh m, java.util.List<String> materials) throws IOException {
        Matrix4f frame = m.node() < 0 ? new Matrix4f() : world[m.node()];
        RawGeometry g = new RawGeometry();
        g.positions = m.positions();
        g.normals = m.normals();
        g.uvs = m.uvs();
        g.indices = m.indices();
        g.indexCount = g.indices.length;
        g.vertexCount = g.positions.length / 3;
        g.subMeshes = new java.util.ArrayList<>();
        for (var part : m.parts()) g.subMeshes.add(new DaeMeshLoader.SubMesh(
                materials.get(part.material()), part.start(), part.count()));
        g.originX = frame.m30(); g.originY = frame.m31(); g.originZ = frame.m32();
        g.axisXX = frame.m00(); g.axisXY = frame.m01(); g.axisXZ = frame.m02();
        g.axisYX = frame.m10(); g.axisYY = frame.m11(); g.axisYZ = frame.m12();
        g.axisZX = frame.m20(); g.axisZY = frame.m21(); g.axisZZ = frame.m22();
        Vector3f v = new Vector3f();
        for (int i = 0; i < g.positions.length; i += 3) {
            v.set(g.positions[i], g.positions[i+1], g.positions[i+2]).mulPosition(frame);
            if (!v.isFinite()) throw new IOException("Invalid transformed position");
            g.positions[i] = v.x; g.positions[i+1] = v.y; g.positions[i+2] = v.z;
            v.set(g.normals[i], g.normals[i+1], g.normals[i+2]).mulDirection(frame);
            if (v.lengthSquared() == 0) v.set(0, 0, 1);
            else v.normalize();
            if (!v.isFinite()) throw new IOException("Invalid transformed normal");
            g.normals[i] = v.x; g.normals[i+1] = v.y; g.normals[i+2] = v.z;
        }
        return g;
    }
}
