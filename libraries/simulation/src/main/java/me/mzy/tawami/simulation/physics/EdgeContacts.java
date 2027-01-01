package me.mzy.tawami.simulation.physics;

import java.util.Arrays;
import java.util.List;

/**
 * Inter-vehicle interior edge-edge contacts, projected serially after the
 * buffered point-triangle solve.
 */
final class EdgeContacts {
    static final boolean ENABLED = !Boolean.getBoolean("tawami.disableEdgeContacts");
    private static final int INITIAL_CAPACITY = 128;
    private static final int STRIDE = 6;
    private static final double PARALLEL_EPSILON = 1e-8;

    private SoftBodyVehicle[] vehicleA = new SoftBodyVehicle[INITIAL_CAPACITY];
    private SoftBodyVehicle[] vehicleB = new SoftBodyVehicle[INITIAL_CAPACITY];
    // Packed per candidate: [nodeA0, nodeA1, nodeB0, nodeB1, ownerTriA, ownerTriB].
    private int[] indices = new int[INITIAL_CAPACITY * STRIDE];
    int count;
    int dropped;
    int resolved;

    void clear() {
        Arrays.fill(vehicleA, 0, count, null);
        Arrays.fill(vehicleB, 0, count, null);
        count = 0;
        dropped = 0;
        resolved = 0;
    }

    void generate(List<SoftBodyVehicle> vehicles) {
        if (!ENABLED) return;
        int size = vehicles.size();
        for (int i = 0; i < size; i++) {
            SoftBodyVehicle first = vehicles.get(i);
            for (int j = i + 1; j < size; j++) {
                SoftBodyVehicle second = vehicles.get(j);
                if (first != second) {
                    first.collisionChunks.appendEdges(second.collisionChunks, this);
                }
            }
        }
    }

    void add(SoftBodyVehicle vehA, int a0, int a1, int ownerTriA,
             SoftBodyVehicle vehB, int b0, int b1, int ownerTriB) {
        if (count == SoftBodyCollisionManager.MAX_CONTACTS) {
            dropped++;
            return;
        }
        if (count == vehicleA.length) {
            int nextCapacity = count << 1;
            vehicleA = Arrays.copyOf(vehicleA, nextCapacity);
            vehicleB = Arrays.copyOf(vehicleB, nextCapacity);
            indices = Arrays.copyOf(indices, nextCapacity * STRIDE);
        }
        vehicleA[count] = vehA;
        vehicleB[count] = vehB;
        int base = count++ * STRIDE;
        indices[base] = a0;
        indices[base + 1] = a1;
        indices[base + 2] = b0;
        indices[base + 3] = b1;
        indices[base + 4] = ownerTriA;
        indices[base + 5] = ownerTriB;
    }

    int solve() {
        resolved = 0;
        for (int i = 0, base = 0; i < count; i++, base += STRIDE) {
            SoftBodyVehicle vehA = vehicleA[i];
            SoftBodyVehicle vehB = vehicleB[i];
            if (vehA.triangles.broken[indices[base + 4]] || vehB.triangles.broken[indices[base + 5]]) {
                continue;
            }
            if (project(vehA, indices[base], indices[base + 1],
                    vehB, indices[base + 2], indices[base + 3])) {
                resolved++;
            }
        }
        return resolved;
    }

    private static boolean project(SoftBodyVehicle vehA, int a0, int a1,
                                   SoftBodyVehicle vehB, int b0, int b1) {
        NodeContainer nodesA = vehA.nodes;
        NodeContainer nodesB = vehB.nodes;
        double radius = CollisionPipeline.SOFT_CONTACT_THICKNESS;

        // Per-axis current-position AABB reject: any interior closest pair within
        // `radius` must overlap within `radius` on all three axes.
        double a0x = nodesA.posX[a0], a1x = nodesA.posX[a1];
        double b0x = nodesB.posX[b0], b1x = nodesB.posX[b1];
        double ox = vehA.entityX - vehB.entityX;
        double aMinX = Math.min(a0x, a1x) + ox, aMaxX = Math.max(a0x, a1x) + ox;
        if (aMaxX + radius < Math.min(b0x, b1x) || Math.max(b0x, b1x) + radius < aMinX) return false;

        double a0y = nodesA.posY[a0], a1y = nodesA.posY[a1];
        double b0y = nodesB.posY[b0], b1y = nodesB.posY[b1];
        double oy = vehA.entityY - vehB.entityY;
        double aMinY = Math.min(a0y, a1y) + oy, aMaxY = Math.max(a0y, a1y) + oy;
        if (aMaxY + radius < Math.min(b0y, b1y) || Math.max(b0y, b1y) + radius < aMinY) return false;

        double a0z = nodesA.posZ[a0], a1z = nodesA.posZ[a1];
        double b0z = nodesB.posZ[b0], b1z = nodesB.posZ[b1];
        double oz = vehA.entityZ - vehB.entityZ;
        double aMinZ = Math.min(a0z, a1z) + oz, aMaxZ = Math.max(a0z, a1z) + oz;
        if (aMaxZ + radius < Math.min(b0z, b1z) || Math.max(b0z, b1z) + radius < aMinZ) return false;

        double ux = a1x - a0x, uy = a1y - a0y, uz = a1z - a0z;
        double vx = b1x - b0x, vy = b1y - b0y, vz = b1z - b0z;
        double dx = ox + a0x - b0x, dy = oy + a0y - b0y, dz = oz + a0z - b0z;

        double nx = uy * vz - uz * vy;
        double ny = uz * vx - ux * vz;
        double nz = ux * vy - uy * vx;
        double n2 = nx * nx + ny * ny + nz * nz;
        double gap = dx * nx + dy * ny + dz * nz;
        if (gap * gap >= radius * radius * n2) return false;

        double uu = ux * ux + uy * uy + uz * uz;
        double vv = vx * vx + vy * vy + vz * vz;
        if (n2 <= PARALLEL_EPSILON * uu * vv) return false;

        // Defer division until both closest-point parameters are confirmed strictly interior.
        double uv = ux * vx + uy * vy + uz * vz;
        double du = dx * ux + dy * uy + dz * uz;
        double dv = dx * vx + dy * vy + dz * vz;
        double sNum = uv * dv - vv * du;
        if (!(sNum > 0.0 && sNum < n2)) return false;
        double tNum = uu * dv - uv * du;
        if (!(tNum > 0.0 && tNum < n2)) return false;

        double invN2 = 1.0 / n2;
        double s = sNum * invN2;
        double t = tNum * invN2;

        // Orient from the previous material points, including a small overshoot within the envelope.
        double prevGap = gap
                + nx * motion(nodesA.prevPosX, nodesA.posX, a0, a1, s, nodesB.prevPosX, nodesB.posX, b0, b1, t)
                + ny * motion(nodesA.prevPosY, nodesA.posY, a0, a1, s, nodesB.prevPosY, nodesB.posY, b0, b1, t)
                + nz * motion(nodesA.prevPosZ, nodesA.posZ, a0, a1, s, nodesB.prevPosZ, nodesB.posZ, b0, b1, t);
        double scale = Math.copySign(1.0 / Math.sqrt(n2), prevGap == 0.0 ? gap : prevGap);
        nx *= scale;
        ny *= scale;
        nz *= scale;

        double relSpeed = nx * relative(nodesA.velX, a0, a1, s, nodesB.velX, b0, b1, t)
                + ny * relative(nodesA.velY, a0, a1, s, nodesB.velY, b0, b1, t)
                + nz * relative(nodesA.velZ, a0, a1, s, nodesB.velZ, b0, b1, t);
        double wa = weight(1.0 - s, nodesA.mass[a0]);
        double wb = weight(s, nodesA.mass[a1]);
        double wc = weight(1.0 - t, nodesB.mass[b0]);
        double wd = weight(t, nodesB.mass[b1]);
        double invMassSum = (1.0 - s) * wa + s * wb + (1.0 - t) * wc + t * wd;
        if (!(invMassSum > 0.0)) return false;

        double push = (radius - gap * scale) / invMassSum;
        double impulse = -Math.min(0.0, relSpeed) / invMassSum;
        apply(nodesA, a0, wa, nx, ny, nz, push, impulse);
        apply(nodesA, a1, wb, nx, ny, nz, push, impulse);
        apply(nodesB, b0, -wc, nx, ny, nz, push, impulse);
        apply(nodesB, b1, -wd, nx, ny, nz, push, impulse);
        return true;
    }

    private static double weight(double barycentric, float mass) {
        return mass > 0.0f ? barycentric / mass : 0.0;
    }

    private static double motion(float[] prevA, float[] nowA, int a0, int a1, double s,
                                 float[] prevB, float[] nowB, int b0, int b1, double t) {
        return relative(prevA, a0, a1, s, prevB, b0, b1, t)
                - relative(nowA, a0, a1, s, nowB, b0, b1, t);
    }

    private static double relative(float[] arrA, int a0, int a1, double s,
                                   float[] arrB, int b0, int b1, double t) {
        return (1.0 - s) * arrA[a0] + s * arrA[a1] - (1.0 - t) * arrB[b0] - t * arrB[b1];
    }

    private static void apply(NodeContainer nodes, int index, double w,
                              double nx, double ny, double nz, double push, double impulse) {
        nodes.posX[index] += (float) (nx * w * push);
        nodes.posY[index] += (float) (ny * w * push);
        nodes.posZ[index] += (float) (nz * w * push);
        nodes.velX[index] += (float) (nx * w * impulse);
        nodes.velY[index] += (float) (ny * w * impulse);
        nodes.velZ[index] += (float) (nz * w * impulse);
    }
}
