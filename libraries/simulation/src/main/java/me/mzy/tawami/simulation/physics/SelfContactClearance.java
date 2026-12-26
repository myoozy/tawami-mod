package me.mzy.tawami.simulation.physics;

import it.unimi.dsi.fastutil.floats.FloatArrayList;
import it.unimi.dsi.fastutil.ints.IntArrayList;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Local thickness overrides for points already close to a face in the assembled vehicle. */
final class SelfContactClearance {
    private static final float ASSEMBLY_SLACK = 0.002f;
    private static final float THICKNESS = CollisionPipeline.SOFT_CONTACT_THICKNESS;
    static final SelfContactClearance EMPTY = new SelfContactClearance(new int[0], new int[0], new float[0]);

    private final int[] triangleOffsets;
    private final int[] nodeIds;
    private final float[] thicknesses;

    private SelfContactClearance(int[] triangleOffsets, int[] nodeIds, float[] thicknesses) {
        this.triangleOffsets = triangleOffsets;
        this.nodeIds = nodeIds;
        this.thicknesses = thicknesses;
    }

    float thickness(int triangle, int node) {
        if (triangle + 1 < triangleOffsets.length) {
            int end = triangleOffsets[triangle + 1];
            for (int i = triangleOffsets[triangle]; i < end; i++) {
                if (nodeIds[i] == node) return thicknesses[i];
            }
        }
        return THICKNESS;
    }

    static SelfContactClearance fromAssembly(SoftBodyVehicle vehicle) {
        NodeContainer nodes = vehicle.nodes;
        TriangleContainer triangles = vehicle.triangles;
        List<Integer> sortedNodes = new ArrayList<>();
        for (int node = 0; node < nodes.count; node++) {
            if (nodes.collision[node] && nodes.selfCollision[node]) sortedNodes.add(node);
        }
        if (sortedNodes.isEmpty() || triangles.count == 0) return EMPTY;
        sortedNodes.sort(Comparator.comparingDouble(node -> nodes.baseZ[node]));

        int[] offsets = new int[triangles.count + 1];
        IntArrayList nearbyNodes = new IntArrayList();
        FloatArrayList overrides = new FloatArrayList();
        for (int triangle = 0; triangle < triangles.count; triangle++) {
            offsets[triangle] = nearbyNodes.size();
            if (!triangles.collision[triangle]) continue;
            int a = triangles.node1[triangle], b = triangles.node2[triangle], c = triangles.node3[triangle];
            float ax = nodes.baseX[a], ay = nodes.baseY[a], az = nodes.baseZ[a];
            float bx = nodes.baseX[b], by = nodes.baseY[b], bz = nodes.baseZ[b];
            float cx = nodes.baseX[c], cy = nodes.baseY[c], cz = nodes.baseZ[c];
            float abx = bx - ax, aby = by - ay, abz = bz - az;
            float acx = cx - ax, acy = cy - ay, acz = cz - az;
            float nx = aby * acz - abz * acy, ny = abz * acx - abx * acz, nz = abx * acy - aby * acx;
            float lengthSq = nx * nx + ny * ny + nz * nz;
            if (!(lengthSq >= PhysicsWorld.KINDA_SMALL_NUMBER)) continue;
            float inverseLength = 1.0f / (float) Math.sqrt(lengthSq);
            float minX = Math.min(ax, Math.min(bx, cx)) - THICKNESS;
            float maxX = Math.max(ax, Math.max(bx, cx)) + THICKNESS;
            float minY = Math.min(ay, Math.min(by, cy)) - THICKNESS;
            float maxY = Math.max(ay, Math.max(by, cy)) + THICKNESS;
            float minZ = Math.min(az, Math.min(bz, cz)) - THICKNESS;
            float maxZ = Math.max(az, Math.max(bz, cz)) + THICKNESS;

            for (int i = firstNodeAtOrAbove(sortedNodes, nodes.baseZ, minZ); i < sortedNodes.size(); i++) {
                int node = sortedNodes.get(i);
                float x = nodes.baseX[node], y = nodes.baseY[node], z = nodes.baseZ[node];
                if (z > maxZ) break;
                if (x < minX || x > maxX || y < minY || y > maxY
                        || vehicle.excludesSelfContact(node, a, b, c)) continue;
                float px = x - ax, py = y - ay, pz = z - az;
                float gap = Math.abs(px * nx + py * ny + pz * nz) * inverseLength;
                if (!(gap > ASSEMBLY_SLACK && gap < THICKNESS)) continue;
                // Include projections within one contact thickness of a face edge.
                float distanceSq = CollisionPipeline.pointTriangleDistanceSquared(
                        px, py, pz, abx, aby, abz, acx, acy, acz);
                if (distanceSq <= gap * gap + THICKNESS * THICKNESS) {
                    nearbyNodes.add(node);
                    overrides.add(gap - ASSEMBLY_SLACK);
                }
            }
        }
        offsets[triangles.count] = nearbyNodes.size();
        return overrides.isEmpty() ? EMPTY
                : new SelfContactClearance(offsets, nearbyNodes.toIntArray(), overrides.toFloatArray());
    }

    private static int firstNodeAtOrAbove(List<Integer> sortedNodes, float[] z, float minimum) {
        int low = 0, high = sortedNodes.size();
        while (low < high) {
            int mid = (low + high) >>> 1;
            if (z[sortedNodes.get(mid)] < minimum) low = mid + 1;
            else high = mid;
        }
        return low;
    }
}
