package me.mzy.tawami.simulation.physics;

import java.util.Arrays;
import java.util.List;

/** Inter-vehicle interior edge contacts, projected serially after the buffered point solve. */
final class EdgeContacts {
    static final boolean ENABLED = !Boolean.getBoolean("tawami.disableEdgeContacts");
    private SoftBodyVehicle[] left = new SoftBodyVehicle[128], right = new SoftBodyVehicle[128];
    private int[] ids = new int[128 * 6];
    int count, dropped, resolved;

    void clear() {
        Arrays.fill(left, 0, count, null);
        Arrays.fill(right, 0, count, null);
        count = dropped = resolved = 0;
    }

    void generate(List<SoftBodyVehicle> vehicles) {
        if (!ENABLED) return;
        for (int i = 0; i < vehicles.size(); i++) {
            for (int j = i + 1; j < vehicles.size(); j++) {
                SoftBodyVehicle a = vehicles.get(i), b = vehicles.get(j);
                if (a != b) a.collisionChunks.appendEdges(b.collisionChunks, this);
            }
        }
    }

    void add(SoftBodyVehicle x, int a, int b, int f, SoftBodyVehicle y, int c, int d, int g) {
        if (count == SoftBodyCollisionManager.MAX_CONTACTS) {
            dropped++;
            return;
        }
        if (count == left.length) {
            left = Arrays.copyOf(left, 2 * count);
            right = Arrays.copyOf(right, 2 * count);
            ids = Arrays.copyOf(ids, 12 * count);
        }
        left[count] = x;
        right[count] = y;
        int k = 6 * count++;
        ids[k] = a;
        ids[k + 1] = b;
        ids[k + 2] = c;
        ids[k + 3] = d;
        ids[k + 4] = f;
        ids[k + 5] = g;
    }

    int solve() {
        resolved = 0;
        for (int i = 0, k = 0; i < count; i++, k += 6) {
            SoftBodyVehicle x = left[i], y = right[i];
            if (x.triangles.broken[ids[k + 4]] || y.triangles.broken[ids[k + 5]]) continue;
            if (project(x, ids[k], ids[k + 1], y, ids[k + 2], ids[k + 3])) resolved++;
        }
        return resolved;
    }

    private static boolean project(SoftBodyVehicle x, int a, int b, SoftBodyVehicle y, int c, int d) {
        NodeContainer p = x.nodes, q = y.nodes;
        double ux = p.posX[b] - p.posX[a], uy = p.posY[b] - p.posY[a], uz = p.posZ[b] - p.posZ[a];
        double vx = q.posX[d] - q.posX[c], vy = q.posY[d] - q.posY[c], vz = q.posZ[d] - q.posZ[c];
        double dx = x.entityX - y.entityX + p.posX[a] - q.posX[c];
        double dy = x.entityY - y.entityY + p.posY[a] - q.posY[c];
        double dz = x.entityZ - y.entityZ + p.posZ[a] - q.posZ[c];
        double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        double n2 = nx * nx + ny * ny + nz * nz;
        double radius = CollisionPipeline.SOFT_CONTACT_THICKNESS;
        double gap = dx * nx + dy * ny + dz * nz;
        if (gap * gap >= radius * radius * n2) return false;
        double uu = ux * ux + uy * uy + uz * uz, vv = vx * vx + vy * vy + vz * vz;
        if (n2 <= 1e-8 * uu * vv) return false;
        double uv = ux * vx + uy * vy + uz * vz;
        double du = dx * ux + dy * uy + dz * uz, dv = dx * vx + dy * vy + dz * vz;
        double s = (uv * dv - vv * du) / n2, t = (uu * dv - uv * du) / n2;
        if (!(s > 0 && s < 1 && t > 0 && t < 1)) return false;

        // Orient from the previous material points, including a small overshoot within the envelope.
        double old = gap + nx * motion(p.prevPosX, p.posX, a, b, s, q.prevPosX, q.posX, c, d, t)
                + ny * motion(p.prevPosY, p.posY, a, b, s, q.prevPosY, q.posY, c, d, t)
                + nz * motion(p.prevPosZ, p.posZ, a, b, s, q.prevPosZ, q.posZ, c, d, t);
        double scale = Math.copySign(1 / Math.sqrt(n2), old == 0 ? gap : old);
        nx *= scale;
        ny *= scale;
        nz *= scale;
        double speed = nx * relative(p.velX, a, b, s, q.velX, c, d, t)
                + ny * relative(p.velY, a, b, s, q.velY, c, d, t)
                + nz * relative(p.velZ, a, b, s, q.velZ, c, d, t);
        double wa = weight(1 - s, p.mass[a]), wb = weight(s, p.mass[b]);
        double wc = weight(1 - t, q.mass[c]), wd = weight(t, q.mass[d]);
        double inv = (1 - s) * wa + s * wb + (1 - t) * wc + t * wd;
        if (!(inv > 0)) return false;
        double push = (radius - gap * scale) / inv, impulse = -Math.min(0, speed) / inv;
        apply(p, a, wa, nx, ny, nz, push, impulse);
        apply(p, b, wb, nx, ny, nz, push, impulse);
        apply(q, c, -wc, nx, ny, nz, push, impulse);
        apply(q, d, -wd, nx, ny, nz, push, impulse);
        return true;
    }

    private static double weight(double w, float mass) {
        return mass > 0 ? w / mass : 0;
    }

    private static double motion(float[] prev, float[] now, int a, int b, double s,
                                 float[] prevQ, float[] nowQ, int c, int d, double t) {
        return relative(prev, a, b, s, prevQ, c, d, t) - relative(now, a, b, s, nowQ, c, d, t);
    }

    private static double relative(float[] p, int a, int b, double s, float[] q, int c, int d, double t) {
        return (1 - s) * p[a] + s * p[b] - (1 - t) * q[c] - t * q[d];
    }

    private static void apply(NodeContainer n, int i, double w, double x, double y, double z,
                              double push, double impulse) {
        n.posX[i] += (float) (x * w * push);
        n.posY[i] += (float) (y * w * push);
        n.posZ[i] += (float) (z * w * push);
        n.velX[i] += (float) (x * w * impulse);
        n.velY[i] += (float) (y * w * impulse);
        n.velZ[i] += (float) (z * w * impulse);
    }
}
