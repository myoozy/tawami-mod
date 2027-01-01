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
        if (nodes != mounted || refs != r) {
            handedness = 1;
            if (!basis(r, nodes.baseX, nodes.baseY, nodes.baseZ)) return false;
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
        if (!basis(r, x, y, z)) return false;
        lamp.fma(front + 0.05f, forward).fma(lateral, side).fma(height + 0.75f, up);
        // Aim three degrees below the chassis horizon.
        forward.fma(-0.05241f, up).normalize();
        forward.cross(side, up).normalize();
        return lamp.isFinite() && forward.isFinite() && up.isFinite();
    }

    private boolean valid(int i, NodeContainer n) {
        return i >= 0 && i < n.count;
    }

    private boolean basis(RefNodes r, float[] x, float[] y, float[] z) {
        int a = r.ref(), b = r.back(), l = r.left();
        lamp.set(x[a], y[a], z[a]);
        forward.set(x[b], y[b], z[b]).sub(lamp).negate();
        side.set(x[l], y[l], z[l]).sub(lamp);
        forward.cross(side, up);
        if (forward.lengthSquared() < 1e-8f || up.lengthSquared() < 1e-8f) return false;
        forward.normalize();
        up.normalize().mul(handedness);
        up.cross(forward, side);
        return up.isFinite() && forward.isFinite();
    }
}
