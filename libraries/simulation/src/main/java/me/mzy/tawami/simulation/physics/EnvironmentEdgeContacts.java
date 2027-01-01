package me.mzy.tawami.simulation.physics;

import java.util.HashMap;
import java.util.Map;

/**
 * Supplemental edge-vs-voxel collision solver that runs after node-vs-voxel
 * {@link CollisionPipeline#solveEnvironmentCollisions}.
 *
 * <p>Catches thin environment obstacles (fences, stone walls, trapdoors,
 * 1x1 pillars, stair lips) that slip between sparse vehicle nodes, while:
 * <ul>
 *     <li>skipping internal seams between adjacent full blocks so flat roads never snag, and</li>
 *     <li>leaving edges that were already deeply buried at {@code prevPos} undisturbed
 *     (preserving the "cast in cement" safety against sudden/piston-placed blocks).</li>
 * </ul>
 */
final class EnvironmentEdgeContacts {
    static final boolean ENABLED = !Boolean.getBoolean("tawami.disableEnvEdgeContacts");

    private static final double MIN_WORLD_Y = -70.0;
    private static final double MAX_WORLD_Y = 320.0;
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
        // Up to two owner triangles per edge (enough for manifold meshes); if a third
        // triangle shares the same edge, we still keep the edge alive while either tracked owner lives.
        final int[] ownerTri1;
        final int[] ownerTri2;

        SurfaceEdges(TriangleContainer triangles) {
            this.builtTriangleCount = triangles.count;
            int maxEdges = triangles.count * 3;
            int[] tmpA = new int[maxEdges];
            int[] tmpB = new int[maxEdges];
            int[] tmpT1 = new int[maxEdges];
            int[] tmpT2 = new int[maxEdges];
            Map<Long, Integer> indexByEdge = new HashMap<>(Math.max(16, triangles.count * 2));
            int n = 0;

            for (int tri = 0; tri < triangles.count; tri++) {
                if (!triangles.collision[tri]) continue;
                int n1 = triangles.node1[tri], n2 = triangles.node2[tri], n3 = triangles.node3[tri];
                n = registerEdge(indexByEdge, tmpA, tmpB, tmpT1, tmpT2, n, n1, n2, tri);
                n = registerEdge(indexByEdge, tmpA, tmpB, tmpT1, tmpT2, n, n2, n3, tri);
                n = registerEdge(indexByEdge, tmpA, tmpB, tmpT1, tmpT2, n, n3, n1, tri);
            }

            this.count = n;
            this.nodeA = java.util.Arrays.copyOf(tmpA, n);
            this.nodeB = java.util.Arrays.copyOf(tmpB, n);
            this.ownerTri1 = java.util.Arrays.copyOf(tmpT1, n);
            this.ownerTri2 = java.util.Arrays.copyOf(tmpT2, n);
        }

        private static int registerEdge(Map<Long, Integer> indexByEdge,
                                        int[] a, int[] b, int[] t1, int[] t2,
                                        int count, int u, int v, int tri) {
            if (u == v) return count;
            int lo = Math.min(u, v);
            int hi = Math.max(u, v);
            long key = ((long) lo << 32) | (hi & 0xFFFFFFFFL);
            Integer existing = indexByEdge.get(key);
            if (existing == null) {
                indexByEdge.put(key, count);
                a[count] = lo;
                b[count] = hi;
                t1[count] = tri;
                t2[count] = -1;
                return count + 1;
            }
            if (t2[existing] < 0) {
                t2[existing] = tri;
            }
            return count;
        }
    }

    private EnvironmentEdgeContacts() {}

    static int solve(SoftBodyVehicle vehicle, VoxelSnapshot snapshot) {
        if (!ENABLED) return 0;
        SurfaceEdges edges = vehicle.collisionChunks.surfaceEdges();
        if (edges.count == 0) return 0;

        NodeContainer nodes = vehicle.nodes;
        TriangleContainer triangles = vehicle.triangles;
        double entityX = vehicle.entityX, entityY = vehicle.entityY, entityZ = vehicle.entityZ;
        int resolved = 0;

        for (int e = 0; e < edges.count; e++) {
            int t1 = edges.ownerTri1[e];
            if (triangles.broken[t1]) {
                int t2 = edges.ownerTri2[e];
                if (t2 < 0 || triangles.broken[t2]) continue;
            }

            int a = edges.nodeA[e];
            int b = edges.nodeB[e];
            double ax = entityX + nodes.posX[a], ay = entityY + nodes.posY[a], az = entityZ + nodes.posZ[a];
            double bx = entityX + nodes.posX[b], by = entityY + nodes.posY[b], bz = entityZ + nodes.posZ[b];

            double minY = Math.min(ay, by), maxY = Math.max(ay, by);
            if (maxY <= MIN_WORLD_Y || minY >= MAX_WORLD_Y) continue;

            int minBx = (int) Math.floor(Math.min(ax, bx));
            int maxBx = (int) Math.floor(Math.max(ax, bx));
            int minBy = (int) Math.floor(minY);
            int maxBy = (int) Math.floor(maxY);
            int minBz = (int) Math.floor(Math.min(az, bz));
            int maxBz = (int) Math.floor(Math.max(az, bz));

            for (int vx = minBx; vx <= maxBx; vx++) {
                for (int vy = minBy; vy <= maxBy; vy++) {
                    for (int vz = minBz; vz <= maxBz; vz++) {
                        VoxelSnapshot.VoxelCell cell = snapshot.cellAt(vx, vy, vz);
                        if (cell == null || cell.type == VoxelSnapshot.TYPE_AIR) continue;

                        if (cell.type == VoxelSnapshot.TYPE_FULL) {
                            if (resolveEdgeAgainstBox(nodes, a, b, entityX, entityY, entityZ,
                                    snapshot, vx, vy, vz,
                                    vx, vy, vz, vx + 1.0, vy + 1.0, vz + 1.0)) {
                                resolved++;
                            }
                        } else {
                            float[] aabbs = cell.aabbs;
                            for (int i = 0; i < aabbs.length; i += 6) {
                                if (resolveEdgeAgainstBox(nodes, a, b, entityX, entityY, entityZ,
                                        snapshot, vx, vy, vz,
                                        vx + aabbs[i], vy + aabbs[i + 1], vz + aabbs[i + 2],
                                        vx + aabbs[i + 3], vy + aabbs[i + 4], vz + aabbs[i + 5])) {
                                    resolved++;
                                }
                            }
                        }
                    }
                }
            }
        }
        return resolved;
    }

    /**
     * Exact 6-axis SAT between segment AB and an axis-aligned box, with neighbor
     * seam filtering and previous-substep burial protection.
     */
    private static boolean resolveEdgeAgainstBox(
            NodeContainer nodes, int a, int b,
            double entityX, double entityY, double entityZ,
            VoxelSnapshot snapshot, int vx, int vy, int vz,
            double boxMinX, double boxMinY, double boxMinZ,
            double boxMaxX, double boxMaxY, double boxMaxZ) {

        double ax = entityX + nodes.posX[a], ay = entityY + nodes.posY[a], az = entityZ + nodes.posZ[a];
        double bx = entityX + nodes.posX[b], by = entityY + nodes.posY[b], bz = entityZ + nodes.posZ[b];

        // Fast segment-AABB broad reject.
        if (Math.max(ax, bx) <= boxMinX || Math.min(ax, bx) >= boxMaxX) return false;
        if (Math.max(ay, by) <= boxMinY || Math.min(ay, by) >= boxMaxY) return false;
        if (Math.max(az, bz) <= boxMinZ || Math.min(az, bz) >= boxMaxZ) return false;

        // Exact clipped parameter interval [tEnter, tExit] of AB inside the box.
        double ux = bx - ax, uy = by - ay, uz = bz - az;
        double tEnter = 0.0, tExit = 1.0;

        if (Math.abs(ux) < 1e-12) {
            if (ax <= boxMinX || ax >= boxMaxX) return false;
        } else {
            double inv = 1.0 / ux;
            double t0 = (boxMinX - ax) * inv;
            double t1 = (boxMaxX - ax) * inv;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tEnter) tEnter = t0;
            if (t1 < tExit) tExit = t1;
            if (tEnter >= tExit) return false;
        }

        if (Math.abs(uy) < 1e-12) {
            if (ay <= boxMinY || ay >= boxMaxY) return false;
        } else {
            double inv = 1.0 / uy;
            double t0 = (boxMinY - ay) * inv;
            double t1 = (boxMaxY - ay) * inv;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tEnter) tEnter = t0;
            if (t1 < tExit) tExit = t1;
            if (tEnter >= tExit) return false;
        }

        if (Math.abs(uz) < 1e-12) {
            if (az <= boxMinZ || az >= boxMaxZ) return false;
        } else {
            double inv = 1.0 / uz;
            double t0 = (boxMinZ - az) * inv;
            double t1 = (boxMaxZ - az) * inv;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tEnter) tEnter = t0;
            if (t1 < tExit) tExit = t1;
            if (tEnter >= tExit) return false;
        }

        // Preserve "cast in cement" safety: if the previous-substep segment already penetrated
        // deeply into this box (e.g. sudden /setblock or piston), do not violently eject it.
        double prevAx = entityX + nodes.prevPosX[a], prevAy = entityY + nodes.prevPosY[a], prevAz = entityZ + nodes.prevPosZ[a];
        double prevBx = entityX + nodes.prevPosX[b], prevBy = entityY + nodes.prevPosY[b], prevBz = entityZ + nodes.prevPosZ[b];
        if (segmentIntersectsShrunkBox(prevAx, prevAy, prevAz, prevBx, prevBy, prevBz,
                boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ, BURIED_PENETRATION_THRESHOLD)) {
            return false;
        }

        // Transform to box-center coordinates for 6-axis SAT.
        double cx = 0.5 * (boxMinX + boxMaxX), cy = 0.5 * (boxMinY + boxMaxY), cz = 0.5 * (boxMinZ + boxMaxZ);
        double hx = 0.5 * (boxMaxX - boxMinX), hy = 0.5 * (boxMaxY - boxMinY), hz = 0.5 * (boxMaxZ - boxMinZ);
        double px = ax - cx, py = ay - cy, pz = az - cz;
        double qx = bx - cx, qy = by - cy, qz = bz - cz;

        // Previous-substep midpoint motion helps orient push direction toward the entry side.
        double sMid = 0.5 * (tEnter + tExit);
        double prevRelX = ((1.0 - sMid) * prevAx + sMid * prevBx) - ((1.0 - sMid) * ax + sMid * bx);
        double prevRelY = ((1.0 - sMid) * prevAy + sMid * prevBy) - ((1.0 - sMid) * ay + sMid * by);
        double prevRelZ = ((1.0 - sMid) * prevAz + sMid * prevBz) - ((1.0 - sMid) * az + sMid * bz);

        // Neighbor full-block occlusion flags (only apply when this box reaches that cell face).
        boolean blockNegX = (boxMinX <= vx + BOUNDARY_EPS) && snapshot.isFullBlock(vx - 1, vy, vz);
        boolean blockPosX = (boxMaxX >= vx + 1.0 - BOUNDARY_EPS) && snapshot.isFullBlock(vx + 1, vy, vz);
        boolean blockNegY = (boxMinY <= vy + BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy - 1, vz);
        boolean blockPosY = (boxMaxY >= vy + 1.0 - BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy + 1, vz);
        boolean blockNegZ = (boxMinZ <= vz + BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy, vz - 1);
        boolean blockPosZ = (boxMaxZ >= vz + 1.0 - BOUNDARY_EPS) && snapshot.isFullBlock(vx, vy, vz + 1);

        double bestDepth = Double.POSITIVE_INFINITY;
        double bestNx = 0.0, bestNy = 0.0, bestNz = 0.0;
        boolean bestIsFaceAxis = true;

        // 1) Three box face axes (+/-X, +/-Y, +/-Z).
        double sMinX = Math.min(px, qx), sMaxX = Math.max(px, qx);
        if (!blockPosX) {
            double d = hx - sMinX;
            if (d > 0.0 && d < bestDepth && prevRelX >= -1e-6) {
                bestDepth = d; bestNx = 1.0; bestNy = 0.0; bestNz = 0.0; bestIsFaceAxis = true;
            }
        }
        if (!blockNegX) {
            double d = sMaxX + hx;
            if (d > 0.0 && d < bestDepth && prevRelX <= 1e-6) {
                bestDepth = d; bestNx = -1.0; bestNy = 0.0; bestNz = 0.0; bestIsFaceAxis = true;
            }
        }

        double sMinY = Math.min(py, qy), sMaxY = Math.max(py, qy);
        if (!blockPosY) {
            double d = hy - sMinY;
            if (d > 0.0 && d < bestDepth && prevRelY >= -1e-6) {
                bestDepth = d; bestNx = 0.0; bestNy = 1.0; bestNz = 0.0; bestIsFaceAxis = true;
            }
        }
        if (!blockNegY) {
            double d = sMaxY + hy;
            if (d > 0.0 && d < bestDepth && prevRelY <= 1e-6) {
                bestDepth = d; bestNx = 0.0; bestNy = -1.0; bestNz = 0.0; bestIsFaceAxis = true;
            }
        }

        double sMinZ = Math.min(pz, qz), sMaxZ = Math.max(pz, qz);
        if (!blockPosZ) {
            double d = hz - sMinZ;
            if (d > 0.0 && d < bestDepth && prevRelZ >= -1e-6) {
                bestDepth = d; bestNx = 0.0; bestNy = 0.0; bestNz = 1.0; bestIsFaceAxis = true;
            }
        }
        if (!blockNegZ) {
            double d = sMaxZ + hz;
            if (d > 0.0 && d < bestDepth && prevRelZ <= 1e-6) {
                bestDepth = d; bestNx = 0.0; bestNy = 0.0; bestNz = -1.0; bestIsFaceAxis = true;
            }
        }

        // 2) Three edge x box-axis cross-product axes (handles diagonal hits on pillars/fences/corners).
        double uLenSq = ux * ux + uy * uy + uz * uz;
        if (uLenSq > PARALLEL_EPS) {
            // u x (1, 0, 0) = (0, uz, -uy)
            double n2 = uz * uz + uy * uy;
            if (n2 > PARALLEL_EPS * uLenSq) {
                double invLen = 1.0 / Math.sqrt(n2);
                double ny = uz * invLen, nz = -uy * invLen;
                double radius = hy * Math.abs(ny) + hz * Math.abs(nz);
                double proj = py * ny + pz * nz;
                double dirMotion = prevRelY * ny + prevRelZ * nz;
                if (dirMotion >= -1e-6 && !isDiagonalOccluded(ny, blockPosY, blockNegY, nz, blockPosZ, blockNegZ)) {
                    double d = radius - proj;
                    if (d > 0.0 && d < bestDepth) {
                        bestDepth = d; bestNx = 0.0; bestNy = ny; bestNz = nz; bestIsFaceAxis = false;
                    }
                }
                if (dirMotion <= 1e-6 && !isDiagonalOccluded(-ny, blockPosY, blockNegY, -nz, blockPosZ, blockNegZ)) {
                    double d = radius + proj;
                    if (d > 0.0 && d < bestDepth) {
                        bestDepth = d; bestNx = 0.0; bestNy = -ny; bestNz = -nz; bestIsFaceAxis = false;
                    }
                }
            }

            // u x (0, 1, 0) = (-uz, 0, ux)
            n2 = uz * uz + ux * ux;
            if (n2 > PARALLEL_EPS * uLenSq) {
                double invLen = 1.0 / Math.sqrt(n2);
                double nx = -uz * invLen, nz = ux * invLen;
                double radius = hx * Math.abs(nx) + hz * Math.abs(nz);
                double proj = px * nx + pz * nz;
                double dirMotion = prevRelX * nx + prevRelZ * nz;
                if (dirMotion >= -1e-6 && !isDiagonalOccluded(nx, blockPosX, blockNegX, nz, blockPosZ, blockNegZ)) {
                    double d = radius - proj;
                    if (d > 0.0 && d < bestDepth) {
                        bestDepth = d; bestNx = nx; bestNy = 0.0; bestNz = nz; bestIsFaceAxis = false;
                    }
                }
                if (dirMotion <= 1e-6 && !isDiagonalOccluded(-nx, blockPosX, blockNegX, -nz, blockPosZ, blockNegZ)) {
                    double d = radius + proj;
                    if (d > 0.0 && d < bestDepth) {
                        bestDepth = d; bestNx = -nx; bestNy = 0.0; bestNz = -nz; bestIsFaceAxis = false;
                    }
                }
            }

            // u x (0, 0, 1) = (uy, -ux, 0)
            n2 = uy * uy + ux * ux;
            if (n2 > PARALLEL_EPS * uLenSq) {
                double invLen = 1.0 / Math.sqrt(n2);
                double nx = uy * invLen, ny = -ux * invLen;
                double radius = hx * Math.abs(nx) + hy * Math.abs(ny);
                double proj = px * nx + py * ny;
                double dirMotion = prevRelX * nx + prevRelY * ny;
                if (dirMotion >= -1e-6 && !isDiagonalOccluded(nx, blockPosX, blockNegX, ny, blockPosY, blockNegY)) {
                    double d = radius - proj;
                    if (d > 0.0 && d < bestDepth) {
                        bestDepth = d; bestNx = nx; bestNy = ny; bestNz = 0.0; bestIsFaceAxis = false;
                    }
                }
                if (dirMotion <= 1e-6 && !isDiagonalOccluded(-nx, blockPosX, blockNegX, -ny, blockPosY, blockNegY)) {
                    double d = radius + proj;
                    if (d > 0.0 && d < bestDepth) {
                        bestDepth = d; bestNx = -nx; bestNy = -ny; bestNz = 0.0; bestIsFaceAxis = false;
                    }
                }
            }
        }

        if (!(bestDepth < Double.POSITIVE_INFINITY)) return false;

        // Choose contact parameter s along AB.
        double s = sMid;
        if (bestIsFaceAxis) {
            double uDotN = ux * bestNx + uy * bestNy + uz * bestNz;
            if (uDotN < -1e-6) s = tExit;
            else if (uDotN > 1e-6) s = tEnter;
        }

        double wa = nodes.mass[a] > 0.0f ? (1.0 - s) / nodes.mass[a] : 0.0;
        double wb = nodes.mass[b] > 0.0f ? s / nodes.mass[b] : 0.0;
        double invMassSum = (1.0 - s) * wa + s * wb;
        if (!(invMassSum > 0.0)) return false;

        double clampedDepth = Math.min(bestDepth, MAX_PUSH_DISTANCE);
        double push = clampedDepth / invMassSum;

        double velX = (1.0 - s) * nodes.velX[a] + s * nodes.velX[b];
        double velY = (1.0 - s) * nodes.velY[a] + s * nodes.velY[b];
        double velZ = (1.0 - s) * nodes.velZ[a] + s * nodes.velZ[b];
        double vn = velX * bestNx + velY * bestNy + velZ * bestNz;
        double jn = -Math.min(0.0, vn) / invMassSum;

        // Apply normal position push + normal velocity impulse.
        double dvx = bestNx * jn, dvy = bestNy * jn, dvz = bestNz * jn;

        // Simple Coulomb sliding friction along the tangent (strictly kinetic-energy dissipating).
        if (jn > 0.0) {
            double tx = velX - vn * bestNx;
            double ty = velY - vn * bestNy;
            double tz = velZ - vn * bestNz;
            double vt = Math.sqrt(tx * tx + ty * ty + tz * tz);
            if (vt > 1e-8) {
                double mu = ((1.0 - s) * nodes.slidingFriction[a] + s * nodes.slidingFriction[b])
                        * PhysicsWorld.BLOCK_FRICTION;
                double jt = Math.min(vt / invMassSum, mu * jn);
                double invVt = 1.0 / vt;
                dvx -= tx * invVt * jt;
                dvy -= ty * invVt * jt;
                dvz -= tz * invVt * jt;
            }
        }

        nodes.posX[a] += (float) (bestNx * wa * push);
        nodes.posY[a] += (float) (bestNy * wa * push);
        nodes.posZ[a] += (float) (bestNz * wa * push);
        nodes.velX[a] += (float) (dvx * wa);
        nodes.velY[a] += (float) (dvy * wa);
        nodes.velZ[a] += (float) (dvz * wa);

        nodes.posX[b] += (float) (bestNx * wb * push);
        nodes.posY[b] += (float) (bestNy * wb * push);
        nodes.posZ[b] += (float) (bestNz * wb * push);
        nodes.velX[b] += (float) (dvx * wb);
        nodes.velY[b] += (float) (dvy * wb);
        nodes.velZ[b] += (float) (dvz * wb);
        return true;
    }

    private static boolean isDiagonalOccluded(double c1, boolean blockPos1, boolean blockNeg1,
                                              double c2, boolean blockPos2, boolean blockNeg2) {
        boolean occ1 = c1 > 1e-6 ? blockPos1 : (c1 < -1e-6 && blockNeg1);
        boolean occ2 = c2 > 1e-6 ? blockPos2 : (c2 < -1e-6 && blockNeg2);
        return occ1 || occ2;
    }

    /** Returns true iff segment P0->Q0 intersects the box shrunk inward by {@code shrink} on each face. */
    private static boolean segmentIntersectsShrunkBox(
            double ax, double ay, double az, double bx, double by, double bz,
            double minX, double minY, double minZ, double maxX, double maxY, double maxZ,
            double shrink) {
        double sMinX = minX + shrink, sMaxX = maxX - shrink;
        double sMinY = minY + shrink, sMaxY = maxY - shrink;
        double sMinZ = minZ + shrink, sMaxZ = maxZ - shrink;
        // Thin boxes (e.g. trapdoors thinner than 2 * shrink) collapse to their center plane.
        if (sMinX > sMaxX) { double m = 0.5 * (minX + maxX); sMinX = sMaxX = m; }
        if (sMinY > sMaxY) { double m = 0.5 * (minY + maxY); sMinY = sMaxY = m; }
        if (sMinZ > sMaxZ) { double m = 0.5 * (minZ + maxZ); sMinZ = sMaxZ = m; }

        double ux = bx - ax, uy = by - ay, uz = bz - az;
        double tEnter = 0.0, tExit = 1.0;

        if (Math.abs(ux) < 1e-12) {
            if (ax < sMinX || ax > sMaxX) return false;
        } else {
            double inv = 1.0 / ux;
            double t0 = (sMinX - ax) * inv, t1 = (sMaxX - ax) * inv;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tEnter) tEnter = t0;
            if (t1 < tExit) tExit = t1;
            if (tEnter > tExit) return false;
        }

        if (Math.abs(uy) < 1e-12) {
            if (ay < sMinY || ay > sMaxY) return false;
        } else {
            double inv = 1.0 / uy;
            double t0 = (sMinY - ay) * inv, t1 = (sMaxY - ay) * inv;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tEnter) tEnter = t0;
            if (t1 < tExit) tExit = t1;
            if (tEnter > tExit) return false;
        }

        if (Math.abs(uz) < 1e-12) {
            if (az < sMinZ || az > sMaxZ) return false;
        } else {
            double inv = 1.0 / uz;
            double t0 = (sMinZ - az) * inv, t1 = (sMaxZ - az) * inv;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tEnter) tEnter = t0;
            if (t1 < tExit) tExit = t1;
            if (tEnter > tExit) return false;
        }
        return true;
    }
}
