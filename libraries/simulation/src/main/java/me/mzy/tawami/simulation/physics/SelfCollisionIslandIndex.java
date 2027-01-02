package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Dynamic self-collision topology partition built from intact structural beams
 * and attached couplers.
 *
 * <p>Nodes are first partitioned into atomic cohesive islands (intact
 * non-break-group structural beams within the same authored part). Atomic
 * islands are then merged into rigid super-islands whenever two islands are
 * linked by at least three non-collinear anchor points on both sides via intact
 * structural beams or attached couplers.</p>
 *
 * <p>Self-collision skips node-triangle pairs inside the same super-island.
 * Only structural topology changes (beam breaks or coupler attach/detach)
 * invalidate this index; plastic deformation intentionally does not split
 * super-islands.</p>
 */
final class SelfCollisionIslandIndex {
    /** Minimum cross-product magnitude |(p2 - p1) x (p3 - p1)| (m^2) for non-collinear anchors. */
    static final double COLLINEAR_CROSS_EPS = 1.0e-3;
    private static final double COLLINEAR_CROSS_EPS_SQ = COLLINEAR_CROSS_EPS * COLLINEAR_CROSS_EPS;
    private static final double MIN_ANCHOR_SPAN_SQ = 1.0e-6;

    enum Change {
        UNCHANGED,
        SUPER_ONLY,
        ATOMIC_REBUILT
    }

    private final SoftBodyVehicle vehicle;

    private int builtNodeCount = -1;
    private int builtNormalBeamCount = -1;
    private int builtLBeamCount = -1;
    private int lastCouplerVersion = -1;

    private boolean atomicDirty = true;
    private boolean superDirty = true;

    private int[] atomicIsland = new int[0];
    private int[] atomicIslandSize = new int[0];
    private int atomicIslandCount;
    private int[] superIsland = new int[0];
    private int superIslandCount;

    private int[] dsuParent = new int[0];
    private int[] remap = new int[0];

    SelfCollisionIslandIndex(SoftBodyVehicle vehicle) {
        this.vehicle = vehicle;
    }

    void markAllDirty() {
        atomicDirty = true;
        superDirty = true;
    }

    void markBeamBroken(BeamContainer container, int beamIndex) {
        if (container != vehicle.normalBeams && container != vehicle.lBeams) return;
        superDirty = true;
        if (!hasBreakGroup(container, beamIndex)) {
            int n1 = container.node1[beamIndex];
            int n2 = container.node2[beamIndex];
            if (sameAtomicNodes(n1, n2)) {
                atomicDirty = true;
                return;
            }
            if (container instanceof LBeamContainer lBeams) {
                int n3 = lBeams.node3[beamIndex];
                if (sameAtomicNodes(n1, n3) || sameAtomicNodes(n2, n3)) {
                    atomicDirty = true;
                }
            }
        }
    }

    // Terrain preparation can precede collision refit. Preserve its rebuild notification.
    private Change pendingRefit = Change.UNCHANGED;

    int prepareTerrainIslands() {
        Change change = refreshTopology();
        if (change == Change.ATOMIC_REBUILT || pendingRefit == Change.UNCHANGED) pendingRefit = change;
        return atomicIslandCount;
    }

    int terrainIsland(int node) {
        // Unlike self-contact filtering, isolated nodes need their own valid ID.
        return atomicIsland[node];
    }

    Change refreshIfDirty() {
        Change change = refreshTopology();
        Change pending = pendingRefit;
        pendingRefit = Change.UNCHANGED;
        return change == Change.ATOMIC_REBUILT || pending == Change.UNCHANGED ? change : pending;
    }

    private Change refreshTopology() {
        int nodeCount = vehicle.nodes.count;
        int normalCount = vehicle.normalBeams.count;
        int lCount = vehicle.lBeams.count;
        int couplerVersion = vehicle.couplers.topologyVersion();

        boolean countsChanged = builtNodeCount != nodeCount
                || builtNormalBeamCount != normalCount
                || builtLBeamCount != lCount;
        if (countsChanged) {
            atomicDirty = true;
            superDirty = true;
        }
        if (lastCouplerVersion != couplerVersion) {
            superDirty = true;
        }
        if (!atomicDirty && !superDirty) {
            return Change.UNCHANGED;
        }

        boolean atomicChanged = countsChanged;
        if (atomicDirty) {
            int previousAtomicCount = atomicIslandCount;
            rebuildAtomicIslands(nodeCount);
            if (atomicIslandCount != previousAtomicCount) {
                atomicChanged = true;
            }
            if (atomicChanged && vehicle.flexbodies.meshCount > 0) {
                vehicle.flexbodies.renderIslands = Arrays.copyOf(atomicIsland, nodeCount);
            }
            atomicDirty = false;
            superDirty = true;
        }

        if (superDirty) {
            recomputeSuperIslands(nodeCount);
            vehicle.flexbodies.renderSuperIslands = Arrays.copyOf(superIsland, nodeCount);
            superDirty = false;
        }

        builtNodeCount = nodeCount;
        builtNormalBeamCount = normalCount;
        builtLBeamCount = lCount;
        lastCouplerVersion = couplerVersion;
        return atomicChanged ? Change.ATOMIC_REBUILT : Change.SUPER_ONLY;
    }

    void rebuildNow() {
        markAllDirty();
        refreshIfDirty();
    }

    int atomicIslandCount() {
        return atomicIslandCount;
    }

    int superIslandCount() {
        return superIslandCount;
    }

    int atomicIslandOfNode(int node) {
        if (node < 0 || node >= atomicIsland.length) return -1;
        int id = atomicIsland[node];
        return id >= 0 && id < atomicIslandSize.length && atomicIslandSize[id] > 1 ? id : -1;
    }

    int atomicIslandOfTriangle(int triangle) {
        TriangleContainer triangles = vehicle.triangles;
        int a = triangles.node1[triangle];
        int b = triangles.node2[triangle];
        int c = triangles.node3[triangle];
        int id = atomicIslandOfNode(a);
        return id >= 0 && id == atomicIslandOfNode(b) && id == atomicIslandOfNode(c) ? id : -1;
    }

    int superIslandOfNode(int node) {
        return node >= 0 && node < superIsland.length ? superIsland[node] : -1;
    }

    int superIslandOfTriangle(int triangle) {
        TriangleContainer triangles = vehicle.triangles;
        return superIslandOfTriangleVertices(
                triangles.node1[triangle], triangles.node2[triangle], triangles.node3[triangle]);
    }

    int superIslandOfTriangleVertices(int a, int b, int c) {
        if (a < 0 || b < 0 || c < 0
                || a >= superIsland.length || b >= superIsland.length || c >= superIsland.length) {
            return -1;
        }
        int id = superIsland[a];
        return id >= 0 && id == superIsland[b] && id == superIsland[c] ? id : -1;
    }

    boolean sameSuperIsland(int node, int a, int b, int c) {
        if (node < 0 || node >= superIsland.length) return false;
        int id = superIsland[node];
        return id >= 0 && id == superIslandOfTriangleVertices(a, b, c);
    }

    private boolean sameAtomicNodes(int a, int b) {
        return a >= 0 && b >= 0 && a < atomicIsland.length && b < atomicIsland.length
                && atomicIsland[a] == atomicIsland[b];
    }

    private void ensureNodeScratch(int nodeCount) {
        if (atomicIsland.length != nodeCount) atomicIsland = new int[nodeCount];
        if (superIsland.length != nodeCount) superIsland = new int[nodeCount];
        if (dsuParent.length < nodeCount) dsuParent = new int[nodeCount];
        if (remap.length < nodeCount) remap = new int[nodeCount];
    }

    private void rebuildAtomicIslands(int nodeCount) {
        ensureNodeScratch(nodeCount);
        for (int i = 0; i < nodeCount; i++) dsuParent[i] = i;

        int[] partId = vehicle.nodes.partId;
        unionCohesiveContainer(vehicle.normalBeams, partId, nodeCount);
        unionCohesiveLBeams(vehicle.lBeams, partId, nodeCount);

        atomicIslandCount = assignCompressedIds(nodeCount, atomicIsland);
        if (atomicIslandSize.length < atomicIslandCount) atomicIslandSize = new int[atomicIslandCount];
        Arrays.fill(atomicIslandSize, 0, atomicIslandCount, 0);
        for (int i = 0; i < nodeCount; i++) {
            atomicIslandSize[atomicIsland[i]]++;
        }
    }

    private void recomputeSuperIslands(int nodeCount) {
        ensureNodeScratch(nodeCount);
        int islandCount = atomicIslandCount;
        if (islandCount == 0) {
            superIslandCount = 0;
            return;
        }
        if (dsuParent.length < islandCount) dsuParent = new int[islandCount];
        if (remap.length < islandCount) remap = new int[islandCount];
        for (int i = 0; i < islandCount; i++) dsuParent[i] = i;

        List<int[]> crossEdges = new ArrayList<>();
        collectCrossEdges(vehicle.normalBeams, nodeCount, crossEdges);
        collectCrossLEdges(vehicle.lBeams, nodeCount, crossEdges);
        collectAttachedCouplers(vehicle.couplers, nodeCount, crossEdges);

        boolean changed = true;
        while (changed && !crossEdges.isEmpty()) {
            changed = false;
            Map<Long, List<Integer>[]> pairAnchors = new HashMap<>();
            for (int[] edge : crossEdges) {
                int u = edge[0];
                int v = edge[1];
                int su = find(dsuParent, atomicIsland[u]);
                int sv = find(dsuParent, atomicIsland[v]);
                if (su == sv) continue;
                int lo, hi, nodeLo, nodeHi;
                if (su < sv) {
                    lo = su; hi = sv; nodeLo = u; nodeHi = v;
                } else {
                    lo = sv; hi = su; nodeLo = v; nodeHi = u;
                }
                long key = (((long) lo) << 32) | (hi & 0xffffffffL);
                @SuppressWarnings("unchecked")
                List<Integer>[] sides = pairAnchors.computeIfAbsent(
                        key, ignored -> new List[]{new ArrayList<>(4), new ArrayList<>(4)});
                addUnique(sides[0], nodeLo);
                addUnique(sides[1], nodeHi);
            }
            for (Map.Entry<Long, List<Integer>[]> entry : pairAnchors.entrySet()) {
                List<Integer>[] sides = entry.getValue();
                if (hasThreeNonCollinear(vehicle.nodes, sides[0])
                        && hasThreeNonCollinear(vehicle.nodes, sides[1])) {
                    int lo = (int) (entry.getKey() >>> 32);
                    int hi = (int) (long) entry.getKey();
                    int rLo = find(dsuParent, lo);
                    int rHi = find(dsuParent, hi);
                    if (rLo != rHi) {
                        dsuParent[rHi] = rLo;
                        changed = true;
                    }
                }
            }
        }

        superIslandCount = assignCompressedIds(islandCount, null);
        for (int node = 0; node < nodeCount; node++) {
            superIsland[node] = remap[find(dsuParent, atomicIsland[node])];
        }
    }

    /** Assigns contiguous component IDs in {@code remap[root]} and optionally writes {@code output[i]}. */
    private int assignCompressedIds(int count, int[] output) {
        Arrays.fill(remap, 0, count, -1);
        int nextId = 0;
        for (int i = 0; i < count; i++) {
            int root = find(dsuParent, i);
            int id = remap[root];
            if (id < 0) {
                id = nextId++;
                remap[root] = id;
            }
            if (output != null) output[i] = id;
        }
        return nextId;
    }

    private void unionCohesiveContainer(BeamContainer beams, int[] partId, int nodeCount) {
        for (int i = 0; i < beams.count; i++) {
            if (beams.broken[i] || hasBreakGroup(beams, i)) continue;
            unionSamePart(beams.node1[i], beams.node2[i], partId, nodeCount);
        }
    }

    private void unionCohesiveLBeams(LBeamContainer beams, int[] partId, int nodeCount) {
        for (int i = 0; i < beams.count; i++) {
            if (beams.broken[i] || hasBreakGroup(beams, i)) continue;
            int a = beams.node1[i];
            int b = beams.node2[i];
            int p = beams.node3[i];
            unionSamePart(a, b, partId, nodeCount);
            unionSamePart(a, p, partId, nodeCount);
            unionSamePart(b, p, partId, nodeCount);
        }
    }

    private void unionSamePart(int a, int b, int[] partId, int nodeCount) {
        if (a < 0 || b < 0 || a >= nodeCount || b >= nodeCount || a == b) return;
        if (partId[a] != partId[b]) return;
        union(dsuParent, a, b);
    }

    private void collectCrossEdges(BeamContainer beams, int nodeCount, List<int[]> out) {
        for (int i = 0; i < beams.count; i++) {
            if (beams.broken[i]) continue;
            addCrossEdge(beams.node1[i], beams.node2[i], nodeCount, out);
        }
    }

    private void collectCrossLEdges(LBeamContainer beams, int nodeCount, List<int[]> out) {
        for (int i = 0; i < beams.count; i++) {
            if (beams.broken[i]) continue;
            int a = beams.node1[i];
            int b = beams.node2[i];
            int p = beams.node3[i];
            addCrossEdge(a, b, nodeCount, out);
            addCrossEdge(a, p, nodeCount, out);
            addCrossEdge(b, p, nodeCount, out);
        }
    }

    private void collectAttachedCouplers(CouplerContainer couplers, int nodeCount, List<int[]> out) {
        for (int i = 0; i < couplers.count; i++) {
            if (couplers.state[i] != CouplerContainer.ATTACHED) continue;
            addCrossEdge(couplers.node1[i], couplers.node2[i], nodeCount, out);
        }
    }

    private void addCrossEdge(int a, int b, int nodeCount, List<int[]> out) {
        if (a < 0 || b < 0 || a >= nodeCount || b >= nodeCount || a == b) return;
        if (atomicIsland[a] == atomicIsland[b]) return;
        out.add(new int[]{a, b});
    }

    private static boolean hasThreeNonCollinear(NodeContainer nodes, List<Integer> anchors) {
        int size = anchors.size();
        if (size < 3) return false;
        int p0 = anchors.get(0);
        double x0 = nodes.baseX[p0];
        double y0 = nodes.baseY[p0];
        double z0 = nodes.baseZ[p0];

        int p1 = -1;
        double bestDistSq = -1.0;
        for (int i = 1; i < size; i++) {
            int idx = anchors.get(i);
            double dx = nodes.baseX[idx] - x0;
            double dy = nodes.baseY[idx] - y0;
            double dz = nodes.baseZ[idx] - z0;
            double distSq = dx * dx + dy * dy + dz * dz;
            if (distSq > bestDistSq) {
                bestDistSq = distSq;
                p1 = idx;
            }
        }
        if (bestDistSq < MIN_ANCHOR_SPAN_SQ) return false;

        double ax = nodes.baseX[p1] - x0;
        double ay = nodes.baseY[p1] - y0;
        double az = nodes.baseZ[p1] - z0;
        for (int i = 1; i < size; i++) {
            int idx = anchors.get(i);
            if (idx == p1) continue;
            double bx = nodes.baseX[idx] - x0;
            double by = nodes.baseY[idx] - y0;
            double bz = nodes.baseZ[idx] - z0;
            double cx = ay * bz - az * by;
            double cy = az * bx - ax * bz;
            double cz = ax * by - ay * bx;
            if (cx * cx + cy * cy + cz * cz > COLLINEAR_CROSS_EPS_SQ) {
                return true;
            }
        }
        return false;
    }

    private static boolean hasBreakGroup(BeamContainer beams, int beam) {
        return beams.assignedBreakGroups != null
                && beams.assignedBreakGroups[beam] != null
                && !beams.assignedBreakGroups[beam].isEmpty();
    }

    private static void addUnique(List<Integer> list, int value) {
        for (int i = 0; i < list.size(); i++) {
            if (list.get(i) == value) return;
        }
        list.add(value);
    }

    private static int find(int[] parent, int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }

    private static void union(int[] parent, int a, int b) {
        int ra = find(parent, a);
        int rb = find(parent, b);
        if (ra != rb) parent[rb] = ra;
    }
}
