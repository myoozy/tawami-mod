package me.mzy.tawami.simulation.physics;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;

/**
 * Supplemental edge-vs-voxel collision solver that runs after node-vs-voxel
 * {@link CollisionPipeline#solveEnvironmentCollisions}.
 *
 * <p>Catches thin environment obstacles (fences, stone walls, trapdoors,
 * 1x1 pillars, stair lips) that slip between sparse vehicle nodes, while
 * filtering occluded full-block seams and leaving deeply buried edges
 * ("cast in cement") undisturbed.</p>
 */
final class EnvironmentEdgeContacts {
    static final boolean ENABLED = !Boolean.getBoolean("tawami.disableEnvEdgeContacts");

    private static final double MIN_WORLD_Y = -70.0;
    private static final double MAX_WORLD_Y = 320.0;
    /** Cap DDA voxel steps per edge so a wildly stretched crash edge cannot spike a tick. */
    private static final int MAX_DDA_STEPS = 16;
    /** If the previous-substep segment already penetrated deeper than this, treat as buried. */
    private static final double BURIED_PENETRATION_THRESHOLD = 0.015;
    /** Hard cap on single-substep position push to prevent violent beam-strain launches. */
    private static final double MAX_PUSH_DISTANCE = 0.05;
    private static final double BOUNDARY_EPS = 1e-4;
    private static final double PARALLEL_EPS = 1e-12;

    /** Unique collidable surface edges of one vehicle, built once per topology. */
    static final class SurfaceEdges {
        final int builtTriangleCount;
        final int count;
        final int[] nodeA;
        final int[] nodeB;
        final int[] ownerTri1;
        final int[] ownerTri2;

        SurfaceEdges(TriangleContainer triangles) {
            this.builtTriangleCount = triangles.count;
            int cap = triangles.count * 3;
            int[] tmpA = new int[cap], tmpB = new int[cap], tmpT1 = new int[cap], tmpT2 = new int[cap];
            Map<Long, Integer> byEdge = new HashMap<>(Math.max(16, triangles.count * 2));
            int n = 0;
            for (int tri = 0; tri < triangles.count; tri++) {
                if (!triangles.collision[tri]) continue;
                int n1 = triangles.node1[tri], n2 = triangles.node2[tri], n3 = triangles.node3[tri];
                n = addEdge(byEdge, tmpA, tmpB, tmpT1, tmpT2, n, n1, n2, tri);
                n = addEdge(byEdge, tmpA, tmpB, tmpT1, tmpT2, n, n2, n3, tri);
                n = addEdge(byEdge, tmpA, tmpB, tmpT1, tmpT2, n, n3, n1, tri);
            }
            this.count = n;
            this.nodeA = Arrays.copyOf(tmpA, n);
            this.nodeB = Arrays.copyOf(tmpB, n);
            this.ownerTri1 = Arrays.copyOf(tmpT1, n);
            this.ownerTri2 = Arrays.copyOf(tmpT2, n);
        }

        private static int addEdge(Map<Long, Integer> byEdge, int[] a, int[] b, int[] t1, int[] t2,
                                   int count, int u, int v, int tri) {
            if (u == v) return count;
            int lo = Math.min(u, v), hi = Math.max(u, v);
            Integer existing = byEdge.putIfAbsent(((long) lo << 32) | (hi & 0xFFFFFFFFL), count);
            if (existing == null) {
                a[count] = lo; b[count] = hi; t1[count] = tri; t2[count] = -1;
                return count + 1;
            }
            if (t2[existing] < 0) t2[existing] = tri;
            return count;
        }
    }

    /** Small reusable holder for the winning 6-axis SAT separation normal. */
    private static final class SatResult {
        double depth = Double.POSITIVE_INFINITY;
        double nx, ny, nz;
        boolean faceAxis = true;

        void reset() { depth = Double.POSITIVE_INFINITY; faceAxis = true; }

        void consider(double candidateDepth, double cnx, double cny, double cnz, boolean isFace) {
            if (candidateDepth > 0.0 && candidateDepth < depth) {
                depth = candidateDepth;
                nx = cnx; ny = cny; nz = cnz;
                faceAxis = isFace;
            }
        }
    }

    private EnvironmentEdgeContacts() {}

    static int solve(SoftBodyVehicle vehicle, VoxelSnapshot snapshot) {
        if (!ENABLED) return 0;
        int globalMinY = snapshot.solidMinY();
        int globalMaxY = snapshot.solidMaxY();
        if (globalMinY > globalMaxY) return 0;

        SurfaceEdges edges = vehicle.collisionChunks.surfaceEdges();
        if (edges.count == 0) return 0;

        NodeContainer nodes = vehicle.nodes;
        double ex = vehicle.entityX, ey = vehicle.entityY, ez = vehicle.entityZ;

        // Find the tight bounds of solid voxels actually overlapping this vehicle's AABB.
        // Costs ~20 L1 bitset checks per substep and rejects 95%+ of edges even near fences/walls.
        double vehMinX = Double.POSITIVE_INFINITY, vehMinY = Double.POSITIVE_INFINITY, vehMinZ = Double.POSITIVE_INFINITY;
        double vehMaxX = Double.NEGATIVE_INFINITY, vehMaxY = Double.NEGATIVE_INFINITY, vehMaxZ = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < nodes.count; i++) {
            double x = ex + nodes.posX[i], y = ey + nodes.posY[i], z = ez + nodes.posZ[i];
            if (x < vehMinX) vehMinX = x; if (x > vehMaxX) vehMaxX = x;
            if (y < vehMinY) vehMinY = y; if (y > vehMaxY) vehMaxY = y;
            if (z < vehMinZ) vehMinZ = z; if (z > vehMaxZ) vehMaxZ = z;
        }
        int vMinBx = (int) Math.floor(vehMinX), vMaxBx = (int) Math.floor(vehMaxX);
        int vMinBy = Math.max(globalMinY, (int) Math.floor(vehMinY));
        int vMaxBy = Math.min(globalMaxY, (int) Math.floor(vehMaxY));
        int vMinBz = (int) Math.floor(vehMinZ), vMaxBz = (int) Math.floor(vehMaxZ);
        if (vMinBy > vMaxBy) return 0;

        double solidMinX = Double.NEGATIVE_INFINITY, solidMaxX = Double.POSITIVE_INFINITY;
        double solidMinY = Math.max(MIN_WORLD_Y, vMinBy), solidMaxY = Math.min(MAX_WORLD_Y, vMaxBy + 1.0);
        double solidMinZ = Double.NEGATIVE_INFINITY, solidMaxZ = Double.POSITIVE_INFINITY;

        // Only tighten per-cell when the vehicle spans a reasonable block volume (<= 256 cells).
        long spanCells = (long) (vMaxBx - vMinBx + 1) * (vMaxBy - vMinBy + 1) * (vMaxBz - vMinBz + 1);
        if (spanCells <= 256L) {
            int sMinX = Integer.MAX_VALUE, sMaxX = Integer.MIN_VALUE;
            int sMinY = Integer.MAX_VALUE, sMaxY = Integer.MIN_VALUE;
            int sMinZ = Integer.MAX_VALUE, sMaxZ = Integer.MIN_VALUE;
            for (int vx = vMinBx; vx <= vMaxBx; vx++) {
                for (int vy = vMinBy; vy <= vMaxBy; vy++) {
                    for (int vz = vMinBz; vz <= vMaxBz; vz++) {
                        if (!snapshot.mayBeSolid(vx, vy, vz)) continue;
                        if (vx < sMinX) sMinX = vx; if (vx > sMaxX) sMaxX = vx;
                        if (vy < sMinY) sMinY = vy; if (vy > sMaxY) sMaxY = vy;
                        if (vz < sMinZ) sMinZ = vz; if (vz > sMaxZ) sMaxZ = vz;
                    }
                }
            }
            if (sMinX > sMaxX) return 0;
            solidMinX = sMinX; solidMaxX = sMaxX + 1.0;
            solidMinY = Math.max(MIN_WORLD_Y, sMinY); solidMaxY = Math.min(MAX_WORLD_Y, sMaxY + 1.0);
            solidMinZ = sMinZ; solidMaxZ = sMaxZ + 1.0;
        }

        TriangleContainer triangles = vehicle.triangles;
        SatResult sat = new SatResult();
        double[] clip = new double[2];
        int resolved = 0;

        for (int e = 0; e < edges.count; e++) {
            int t1 = edges.ownerTri1[e];
            if (triangles.broken[t1] && (edges.ownerTri2[e] < 0 || triangles.broken[edges.ownerTri2[e]])) continue;

            int a = edges.nodeA[e], b = edges.nodeB[e];
            double ay = ey + nodes.posY[a], by = ey + nodes.posY[b];
            if (Math.min(ay, by) >= solidMaxY || Math.max(ay, by) <= solidMinY) continue;
            double ax = ex + nodes.posX[a], bx = ex + nodes.posX[b];
            if (Math.min(ax, bx) >= solidMaxX || Math.max(ax, bx) <= solidMinX) continue;
            double az = ez + nodes.posZ[a], bz = ez + nodes.posZ[b];
            if (Math.min(az, bz) >= solidMaxZ || Math.max(az, bz) <= solidMinZ) continue;

            int vx0 = (int) Math.floor(ax), vy0 = (int) Math.floor(ay), vz0 = (int) Math.floor(az);
            int vx1 = (int) Math.floor(bx), vy1 = (int) Math.floor(by), vz1 = (int) Math.floor(bz);
            if (vx0 == vx1 && vy0 == vy1 && vz0 == vz1) {
                if (snapshot.mayBeSolid(vx0, vy0, vz0)) {
                    resolved += testCell(nodes, a, b, ex, ey, ez, snapshot, vx0, vy0, vz0, sat, clip);
                }
                continue;
            }

            int minBx = Math.min(vx0, vx1), maxBx = Math.max(vx0, vx1);
            int minBy = Math.min(vy0, vy1), maxBy = Math.max(vy0, vy1);
            int minBz = Math.min(vz0, vz1), maxBz = Math.max(vz0, vz1);

            if (maxBx - minBx <= 1 && maxBy - minBy <= 1 && maxBz - minBz <= 1) {
                for (int vx = minBx; vx <= maxBx; vx++) {
                    for (int vy = minBy; vy <= maxBy; vy++) {
                        for (int vz = minBz; vz <= maxBz; vz++) {
                            if (snapshot.mayBeSolid(vx, vy, vz)) {
                                resolved += testCell(nodes, a, b, ex, ey, ez, snapshot, vx, vy, vz, sat, clip);
                            }
                        }
                    }
                }
                continue;
            }

            // 3D DDA traversal for long/stretched edges: visits only O(L) cells, capped at MAX_DDA_STEPS.
            int vx = vx0, vy = vy0, vz = vz0;
            double dx = bx - ax, dy = by - ay, dz = bz - az;
            int stepX = dx > 0.0 ? 1 : -1, stepY = dy > 0.0 ? 1 : -1, stepZ = dz > 0.0 ? 1 : -1;
            double tDeltaX = dx != 0.0 ? Math.abs(1.0 / dx) : Double.POSITIVE_INFINITY;
            double tDeltaY = dy != 0.0 ? Math.abs(1.0 / dy) : Double.POSITIVE_INFINITY;
            double tDeltaZ = dz != 0.0 ? Math.abs(1.0 / dz) : Double.POSITIVE_INFINITY;
            double tMaxX = dx != 0.0 ? ((dx > 0.0 ? (vx + 1.0 - ax) : (ax - vx)) * tDeltaX) : Double.POSITIVE_INFINITY;
            double tMaxY = dy != 0.0 ? ((dy > 0.0 ? (vy + 1.0 - ay) : (ay - vy)) * tDeltaY) : Double.POSITIVE_INFINITY;
            double tMaxZ = dz != 0.0 ? ((dz > 0.0 ? (vz + 1.0 - az) : (az - vz)) * tDeltaZ) : Double.POSITIVE_INFINITY;

            for (int step = 0; step < MAX_DDA_STEPS; step++) {
                if (snapshot.mayBeSolid(vx, vy, vz)) {
                    resolved += testCell(nodes, a, b, ex, ey, ez, snapshot, vx, vy, vz, sat, clip);
                }
                if (vx == vx1 && vy == vy1 && vz == vz1) break;
                if (tMaxX <= tMaxY && tMaxX <= tMaxZ) {
                    if (tMaxX > 1.0) break;
                    vx += stepX;
                    tMaxX += tDeltaX;
                } else if (tMaxY <= tMaxZ) {
                    if (tMaxY > 1.0) break;
                    vy += stepY;
                    tMaxY += tDeltaY;
                } else {
                    if (tMaxZ > 1.0) break;
                    vz += stepZ;
                    tMaxZ += tDeltaZ;
                }
            }
        }
        return resolved;
    }

    private static int testCell(NodeContainer nodes, int a, int b, double ex, double ey, double ez,
                                VoxelSnapshot snapshot, int vx, int vy, int vz,
                                SatResult sat, double[] clip) {
        VoxelSnapshot.VoxelCell cell = snapshot.cellAt(vx, vy, vz);
        if (cell == null || cell.type == VoxelSnapshot.TYPE_AIR) return 0;
        if (cell.type == VoxelSnapshot.TYPE_FULL) {
            return resolveEdgeBox(nodes, a, b, ex, ey, ez, snapshot, vx, vy, vz, cell.surfaceId,
                    vx, vy, vz, vx + 1.0, vy + 1.0, vz + 1.0, sat, clip) ? 1 : 0;
        }
        int hits = 0;
        float[] aabbs = cell.aabbs;
        for (int i = 0; i < aabbs.length; i += 6) {
            if (resolveEdgeBox(nodes, a, b, ex, ey, ez, snapshot, vx, vy, vz, cell.surfaceId,
                    vx + aabbs[i], vy + aabbs[i + 1], vz + aabbs[i + 2],
                    vx + aabbs[i + 3], vy + aabbs[i + 4], vz + aabbs[i + 5], sat, clip)) {
                hits++;
            }
        }
        return hits;
    }

    private static boolean resolveEdgeBox(
            NodeContainer nodes, int a, int b, double ex, double ey, double ez,
            VoxelSnapshot snapshot, int vx, int vy, int vz, byte surfaceId,
            double minX, double minY, double minZ, double maxX, double maxY, double maxZ,
            SatResult sat, double[] clip) {
        double ax = ex + nodes.posX[a], ay = ey + nodes.posY[a], az = ez + nodes.posZ[a];
        double bx = ex + nodes.posX[b], by = ey + nodes.posY[b], bz = ez + nodes.posZ[b];
        if (!clipSegmentBox(ax, ay, az, bx, by, bz, minX, minY, minZ, maxX, maxY, maxZ, 0.0, false, clip)) {
            return false;
        }
        double tEnter = clip[0], tExit = clip[1];

        // Keep deeply buried edges ("cast in cement") undisturbed when blocks appear suddenly.
        double prevAx = ex + nodes.prevPosX[a], prevAy = ey + nodes.prevPosY[a], prevAz = ez + nodes.prevPosZ[a];
        double prevBx = ex + nodes.prevPosX[b], prevBy = ey + nodes.prevPosY[b], prevBz = ez + nodes.prevPosZ[b];
        if (clipSegmentBox(prevAx, prevAy, prevAz, prevBx, prevBy, prevBz,
                minX, minY, minZ, maxX, maxY, maxZ, BURIED_PENETRATION_THRESHOLD, true, clip)) {
            return false;
        }

        double cx = 0.5 * (minX + maxX), cy = 0.5 * (minY + maxY), cz = 0.5 * (minZ + maxZ);
        double hx = 0.5 * (maxX - minX), hy = 0.5 * (maxY - minY), hz = 0.5 * (maxZ - minZ);
        double px = ax - cx, py = ay - cy, pz = az - cz;
        double qx = bx - cx, qy = by - cy, qz = bz - cz;
        double ux = bx - ax, uy = by - ay, uz = bz - az;

        double sMid = 0.5 * (tEnter + tExit);
        double relX = ((1.0 - sMid) * prevAx + sMid * prevBx) - ((1.0 - sMid) * ax + sMid * bx);
        double relY = ((1.0 - sMid) * prevAy + sMid * prevBy) - ((1.0 - sMid) * ay + sMid * by);
        double relZ = ((1.0 - sMid) * prevAz + sMid * prevBz) - ((1.0 - sMid) * az + sMid * bz);

        boolean occNegX = (minX <= vx + BOUNDARY_EPS) && snapshot.isFullBlock(vx - 1, vy, vz);
        boolean occPosX = (maxX >= vx + 1.0 - BOUNDARY_EPS) && snapshot.isFullBlock(vx + 1, vy, vz);
        boolean occNegY = (minY <= vy + BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy - 1, vz);
        boolean occPosY = (maxY >= vy + 1.0 - BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy + 1, vz);
        boolean occNegZ = (minZ <= vz + BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy, vz - 1);
        boolean occPosZ = (maxZ >= vz + 1.0 - BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy, vz + 1);

        sat.reset();
        // 3 box face axes (+/-X, +/-Y, +/-Z).
        if (!occPosX && relX >= -1e-6) sat.consider(hx - Math.min(px, qx), 1, 0, 0, true);
        if (!occNegX && relX <= 1e-6)  sat.consider(Math.max(px, qx) + hx, -1, 0, 0, true);
        if (!occPosY && relY >= -1e-6) sat.consider(hy - Math.min(py, qy), 0, 1, 0, true);
        if (!occNegY && relY <= 1e-6)  sat.consider(Math.max(py, qy) + hy, 0, -1, 0, true);
        if (!occPosZ && relZ >= -1e-6) sat.consider(hz - Math.min(pz, qz), 0, 0, 1, true);
        if (!occNegZ && relZ <= 1e-6)  sat.consider(Math.max(pz, qz) + hz, 0, 0, -1, true);

        // 3 edge x box-axis cross-product axes (handles diagonal hits on pillars/fences/corners).
        double uLenSq = ux * ux + uy * uy + uz * uz;
        if (uLenSq > PARALLEL_EPS) {
            testCrossAxis(sat, 0, uz, -uy, uLenSq, px, py, pz, hx, hy, hz, relX, relY, relZ,
                    occPosX, occNegX, occPosY, occNegY, occPosZ, occNegZ);
            testCrossAxis(sat, -uz, 0, ux, uLenSq, px, py, pz, hx, hy, hz, relX, relY, relZ,
                    occPosX, occNegX, occPosY, occNegY, occPosZ, occNegZ);
            testCrossAxis(sat, uy, -ux, 0, uLenSq, px, py, pz, hx, hy, hz, relX, relY, relZ,
                    occPosX, occNegX, occPosY, occNegY, occPosZ, occNegZ);
        }
        if (!(sat.depth < Double.POSITIVE_INFINITY)) return false;

        double s = sMid;
        if (sat.faceAxis) {
            double uDotN = ux * sat.nx + uy * sat.ny + uz * sat.nz;
            if (uDotN < -1e-6) s = tExit;
            else if (uDotN > 1e-6) s = tEnter;
        }
        return applyProjection(nodes, a, b, s, sat.nx, sat.ny, sat.nz,
                Math.min(sat.depth, MAX_PUSH_DISTANCE), surfaceId);
    }

    private static void testCrossAxis(
            SatResult sat, double rawNx, double rawNy, double rawNz, double uLenSq,
            double px, double py, double pz, double hx, double hy, double hz,
            double relX, double relY, double relZ,
            boolean occPosX, boolean occNegX, boolean occPosY, boolean occNegY, boolean occPosZ, boolean occNegZ) {
        double n2 = rawNx * rawNx + rawNy * rawNy + rawNz * rawNz;
        if (n2 <= PARALLEL_EPS * uLenSq) return;
        double inv = 1.0 / Math.sqrt(n2);
        double nx = rawNx * inv, ny = rawNy * inv, nz = rawNz * inv;
        double radius = hx * Math.abs(nx) + hy * Math.abs(ny) + hz * Math.abs(nz);
        double proj = px * nx + py * ny + pz * nz;
        double motion = relX * nx + relY * ny + relZ * nz;
        if (motion >= -1e-6 && !isOccluded(nx, ny, nz, occPosX, occNegX, occPosY, occNegY, occPosZ, occNegZ)) {
            sat.consider(radius - proj, nx, ny, nz, false);
        }
        if (motion <= 1e-6 && !isOccluded(-nx, -ny, -nz, occPosX, occNegX, occPosY, occNegY, occPosZ, occNegZ)) {
            sat.consider(radius + proj, -nx, -ny, -nz, false);
        }
    }

    private static boolean isOccluded(double nx, double ny, double nz,
                                      boolean occPosX, boolean occNegX,
                                      boolean occPosY, boolean occNegY,
                                      boolean occPosZ, boolean occNegZ) {
        return (nx > 1e-6 && occPosX) || (nx < -1e-6 && occNegX)
                || (ny > 1e-6 && occPosY) || (ny < -1e-6 && occNegY)
                || (nz > 1e-6 && occPosZ) || (nz < -1e-6 && occNegZ);
    }

    private static boolean applyProjection(NodeContainer nodes, int a, int b, double s,
                                           double nx, double ny, double nz, double depth, byte surfaceId) {
        double wa = nodes.mass[a] > 0.0f ? (1.0 - s) / nodes.mass[a] : 0.0;
        double wb = nodes.mass[b] > 0.0f ? s / nodes.mass[b] : 0.0;
        double invMassSum = (1.0 - s) * wa + s * wb;
        if (!(invMassSum > 0.0)) return false;

        double push = depth / invMassSum;
        double vx = (1.0 - s) * nodes.velX[a] + s * nodes.velX[b];
        double vy = (1.0 - s) * nodes.velY[a] + s * nodes.velY[b];
        double vz = (1.0 - s) * nodes.velZ[a] + s * nodes.velZ[b];
        double vn = vx * nx + vy * ny + vz * nz;
        double jn = -Math.min(0.0, vn) / invMassSum;
        double dvx = nx * jn, dvy = ny * jn, dvz = nz * jn;

        if (jn > 0.0) {
            double tx = vx - vn * nx, ty = vy - vn * ny, tz = vz - vn * nz;
            double vt = Math.sqrt(tx * tx + ty * ty + tz * tz);
            if (vt > 1e-8) {
                double mu = ((1.0 - s) * nodes.slidingFriction[a] + s * nodes.slidingFriction[b])
                        * GroundSurface.bodySlidingFriction(surfaceId);
                double jt = Math.min(vt / invMassSum, mu * jn) / vt;
                dvx -= tx * jt; dvy -= ty * jt; dvz -= tz * jt;
            }
        }

        applyNode(nodes, a, wa, nx, ny, nz, push, dvx, dvy, dvz);
        applyNode(nodes, b, wb, nx, ny, nz, push, dvx, dvy, dvz);
        return true;
    }

    private static void applyNode(NodeContainer nodes, int i, double w,
                                  double nx, double ny, double nz, double push,
                                  double dvx, double dvy, double dvz) {
        nodes.posX[i] += (float) (nx * w * push);
        nodes.posY[i] += (float) (ny * w * push);
        nodes.posZ[i] += (float) (nz * w * push);
        nodes.velX[i] += (float) (dvx * w);
        nodes.velY[i] += (float) (dvy * w);
        nodes.velZ[i] += (float) (dvz * w);
    }

    /** Clips segment A->B against the box (optionally shrunk inward by {@code shrink}). */
    private static boolean clipSegmentBox(
            double ax, double ay, double az, double bx, double by, double bz,
            double minX, double minY, double minZ, double maxX, double maxY, double maxZ,
            double shrink, boolean inclusive, double[] outInterval) {
        outInterval[0] = 0.0;
        outInterval[1] = 1.0;
        return clipSlab(ax, bx - ax, minX, maxX, shrink, inclusive, outInterval)
                && clipSlab(ay, by - ay, minY, maxY, shrink, inclusive, outInterval)
                && clipSlab(az, bz - az, minZ, maxZ, shrink, inclusive, outInterval);
    }

    private static boolean clipSlab(double origin, double dir, double min, double max,
                                    double shrink, boolean inclusive, double[] interval) {
        double lo = min + shrink, hi = max - shrink;
        if (lo > hi) { double mid = 0.5 * (min + max); lo = hi = mid; }
        if (Math.abs(dir) < 1e-12) {
            return inclusive ? (origin >= lo && origin <= hi) : (origin > lo && origin < hi);
        }
        double inv = 1.0 / dir;
        double t0 = (lo - origin) * inv, t1 = (hi - origin) * inv;
        if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
        if (t0 > interval[0]) interval[0] = t0;
        if (t1 < interval[1]) interval[1] = t1;
        return inclusive ? (interval[0] <= interval[1]) : (interval[0] < interval[1]);
    }
}
