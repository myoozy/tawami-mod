package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.VehicleCameraData.RefNodes;
import org.joml.Vector3f;

/** All coordinates relative to the interpolated entity origin. */
final class LowBeamFrame {
    static final float RANGE = 16, WIDTH = 0.58f, HEIGHT = 0.30f;
    private float handedness;
    final Vector3f lamp = new Vector3f(), forward = new Vector3f(), up = new Vector3f(), side = new Vector3f();
    private final Vector3f tmp = new Vector3f();
    private NodeContainer mounted;
    private RefNodes refs;
    private float front, lateral, height;

    boolean update(NodeContainer nodes, RefNodes r, float[] x, float[] y, float[] z) {
        if (r == null || !valid(r.ref(), nodes) || !valid(r.back(), nodes) || !valid(r.left(), nodes)) return false;
        int a = r.ref(), b = r.back(), l = r.left();
        return update(nodes, r, x[a], y[a], z[a], x[b], y[b], z[b], x[l], y[l], z[l]);
    }

    boolean update(NodeContainer nodes, RefNodes r,
                   float rx, float ry, float rz,
                   float bx, float by, float bz,
                   float lx, float ly, float lz) {
        if (r == null || !valid(r.ref(), nodes) || !valid(r.back(), nodes) || !valid(r.left(), nodes)) return false;
        if (nodes != mounted || refs != r) {
            handedness = 1;
            int a = r.ref(), b = r.back(), l = r.left();
            if (!basis(nodes.baseX[a], nodes.baseY[a], nodes.baseZ[a],
                    nodes.baseX[b], nodes.baseY[b], nodes.baseZ[b],
                    nodes.baseX[l], nodes.baseY[l], nodes.baseZ[l])) return false;
            if (up.y < 0) {
                handedness = -1;
                up.negate();
                side.negate();
            }
            float min = Float.POSITIVE_INFINITY, max = Float.NEGATIVE_INFINITY;
            front = max;
            height = min;
            for (int i = 0; i < nodes.count; i++) {
                tmp.set(nodes.baseX[i], nodes.baseY[i], nodes.baseZ[i]).sub(lamp);
                front = Math.max(front, tmp.dot(forward));
                height = Math.min(height, tmp.dot(up));
                min = Math.min(min, tmp.dot(side));
                max = Math.max(max, tmp.dot(side));
            }
            lateral = (min + max) * 0.5f;
            mounted = nodes;
            refs = r;
        }
        if (!basis(rx, ry, rz, bx, by, bz, lx, ly, lz)) return false;
        lamp.fma(front + 0.05f, forward).fma(lateral, side).fma(height + 0.75f, up);
        // Aim three degrees below the chassis horizon.
        forward.fma(-0.05241f, up).normalize();
        forward.cross(side, up).normalize();
        return lamp.isFinite() && forward.isFinite() && up.isFinite();
    }

    /** Computes the entity-local axis-aligned bounding box of the projected light cone. */
    void computeBounds(Vector3f lo, Vector3f hi) {
        lo.set(lamp);
        hi.set(lamp);
        for (int i = 0; i < 4; i++) {
            tmp.set(lamp).fma(RANGE, forward)
                    .fma((i % 2 == 0 ? WIDTH : -WIDTH) * RANGE, side)
                    .fma((i < 2 ? HEIGHT : -HEIGHT) * RANGE, up);
            lo.min(tmp);
            hi.max(tmp);
        }
    }

    private boolean valid(int i, NodeContainer n) {
        return i >= 0 && i < n.count;
    }

    private boolean basis(float rx, float ry, float rz,
                          float bx, float by, float bz,
                          float lx, float ly, float lz) {
        lamp.set(rx, ry, rz);
        forward.set(bx, by, bz).sub(lamp).negate();
        side.set(lx, ly, lz).sub(lamp);
        forward.cross(side, up);
        if (forward.lengthSquared() < 1e-8f || up.lengthSquared() < 1e-8f) return false;
        forward.normalize();
        up.normalize().mul(handedness);
        up.cross(forward, side);
        return up.isFinite() && forward.isFinite();
    }
}
