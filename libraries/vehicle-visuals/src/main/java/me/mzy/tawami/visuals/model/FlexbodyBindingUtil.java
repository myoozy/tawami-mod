package me.mzy.tawami.visuals.model;

import me.mzy.tawami.assets.debug.LoadTiming;
import me.mzy.tawami.simulation.physics.BeamGraph;
import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SlotTransform;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;

import java.util.ArrayList;
import java.util.List;

public class FlexbodyBindingUtil {

    /** Number of locally-nearest nodes considered when building a vertex basis. */
    static final int MAX_BASIS_CANDIDATES = 16;
    /** BeamNG describes VX/VY as roughly perpendicular; this is the preferred lower bound. */
    static final double PREFERRED_BASIS_ANGLE_DEGREES = 45.0;
    /** Below this angle the planar solve is too ill-conditioned to use safely. */
    static final double MIN_USABLE_BASIS_ANGLE_DEGREES = 20.0;
    /** Bounds used by BeamNG's Flexbody Debug to flag potentially spiking locator coordinates. */
    static final double PREFERRED_LOCATOR_MIN = -0.5;
    static final double PREFERRED_LOCATOR_MAX = 1.5;
    /**
     * Maximum L1 norm of the affine node coefficients used by an explicit
     * four-node deform basis.
     * A value of 1 is interpolation inside the chosen simplex; 2 permits
     * moderate extrapolation without letting ordinary node separation turn
     * into a much larger render-mesh spike.
     */
    static final double MAX_AFFINE_NODE_GAIN = 2.0;
    /** Four-node binding must beat the three-node normal basis by a useful margin. */
    static final double EXPLICIT_Z_SENSITIVITY_MARGIN = 0.05;
    /**
     * Meshes below this confident-VZ fraction use one continuous three-node model.
     * This separates ETK's volumetric wheel/brake meshes from its mostly planar
     * bumper/duct meshes without inspecting mesh or part names.
     */
    static final double MIN_EXPLICIT_Z_MESH_COVERAGE = 0.75;
    /** A VZ candidate must reach every planar anchor within this local beam radius. */
    static final int MAX_COHESIVE_CAGE_HOPS = 2;
    /** Last-resort finite guard. Values this large are never a defensible local locator. */
    static final double MAX_SAFE_LOCATOR_MAGNITUDE = 15.0;
    static final double MIN_AXIS_LENGTH_SQUARED = 1.0e-6;
    static final double MIN_BASIS_NORMAL_LENGTH_SQUARED = 1.0e-14;
    static final double MIN_INPUT_NORMAL_LENGTH = 1.0e-5;
    static final double MIN_INVERSE_SCALE_MAGNITUDE = 1.0e-12;

    // Local to one binding pass. Only the populated prefix of each candidate array is read.
    private static final class BindingScratch {
        final int[] candidates = new int[MAX_BASIS_CANDIDATES];
        final double[] distances = new double[MAX_BASIS_CANDIDATES];
        final BasisSolution planar = new BasisSolution();
        final ExplicitZSolution explicit = new ExplicitZSolution();
        final double[] coordinates = new double[3];
        final double[] restNormal = new double[3];
    }

    enum ExplicitZMode {
        /** Conservative per-vertex vote used only to classify the whole mesh. */
        CONFIDENCE_PROBE,
        /** Topology and affine safety decide VZ after the mesh has passed the vote. */
        STRUCTURAL,
        /** Force the continuous three-node representation. */
        DISABLED
    }

    public static void performBinding(FlexbodyContainer flex, SoftBodyVehicle vehicle) {
        NodeContainer nodes = vehicle.nodes;
        if (flex.isSkinningBound || flex.meshCount == 0) return;

        long totalStart = LoadTiming.start();
        int totalVerts = 0;

        long scanStart = LoadTiming.start();
        for (int m = 0; m < flex.meshCount; m++) {
            boolean valid = true;
            if (flex.targetGroups[m] != null && !flex.targetGroups[m].isEmpty()) {
                boolean foundAny = false;
                for (String gName : flex.targetGroups[m]) {
                    if (flex.groupNameToId.containsKey(gName)) {
                        foundAny = true; break;
                    }
                }
                if (!foundAny) valid = false;
            }

            // An unresolvable mesh gets its name cleared. Its vertices are not counted
            // here, and the renderer later skips it because the name resolves to nothing.
            if (!valid) {
                flex.meshName[m] = "";
            } else {
                DaeMeshLoader.RawGeometry geom = DaeMeshLoader.resolveMesh(flex.vehicleNamespace, flex.meshName[m]);
                if (geom != null) totalVerts += geom.vertexCount;
            }
        }

        LoadTiming.log("[flex] mesh scan (" + flex.meshCount + " meshes)", scanStart);

        long allocStart = LoadTiming.start();
        flex.allocateSkinningBuffers(totalVerts);
        flex.meshVertexStarts = new int[flex.meshCount];
        LoadTiming.log("[flex] buffer allocation (" + totalVerts + " verts)", allocStart);
        if (totalVerts == 0) {
            flex.isSkinningBound = true;
            return;
        }

        int ptr = 0;
        BeamGraph.CohesiveBindingIndex beamGraph = vehicle.beamGraph().createCohesiveBindingIndex();
        boolean[] wheelAxisNodes = collectWheelAxisNodes(vehicle.wheels, nodes.count);
        boolean[] generatedWheelNodes = collectGeneratedWheelNodes(vehicle.wheels, nodes.count);

        BindingScratch scratch = new BindingScratch();
        double[] transformed = new double[3];
        long bindStart = LoadTiming.start();
        for (int m = 0; m < flex.meshCount; m++) {
            flex.meshVertexStarts[m] = ptr;
            // Skip meshes cleared above.
            if (flex.meshName[m].isEmpty()) continue;

            DaeMeshLoader.RawGeometry geom = DaeMeshLoader.resolveMesh(flex.vehicleNamespace, flex.meshName[m]);
            if (geom == null) continue;

            int propIndex = flex.propIndex[m];
            if (propIndex >= 0) {
                ptr = PropMeshBinder.bind(flex, vehicle, nodes, m, propIndex, geom, ptr);
                continue;
            }

            List<Integer> primaryPool = new ArrayList<>();
            List<Integer> structuralPool = new ArrayList<>();
            boolean[] addedToPool = new boolean[nodes.count];
            boolean[] addedToStructuralPool = new boolean[nodes.count];
            boolean hasAxisOnlyGroup = false;
            boolean hasStructuralGroup = false;
            boolean hasGeneratedWheelGroup = false;
            if (flex.targetGroups[m] != null && !flex.targetGroups[m].isEmpty()) {
                for (String gName : flex.targetGroups[m]) {
                    Integer gId = flex.groupNameToId.get(gName);
                    if (gId != null) {
                        int start = flex.groupNodeOffsets[gId];
                        int count = flex.groupNodeCounts[gId];
                        boolean axisOnly = count > 0;
                        boolean containsGeneratedWheelNode = false;
                        for (int i = 0; i < count; i++) {
                            int node = flex.flatGroupNodes[start + i];
                            axisOnly &= wheelAxisNodes[node];
                            containsGeneratedWheelNode |= generatedWheelNodes[node];
                        }
                        hasAxisOnlyGroup |= axisOnly;
                        hasGeneratedWheelGroup |= containsGeneratedWheelNode;
                        boolean structural = !axisOnly && !containsGeneratedWheelNode;
                        hasStructuralGroup |= structural;
                        for (int i = 0; i < count; i++) {
                            int node = flex.flatGroupNodes[start + i];
                            if (!addedToPool[node]) {
                                addedToPool[node] = true;
                                primaryPool.add(node);
                            }
                            if (structural && !addedToStructuralPool[node]) {
                                addedToStructuralPool[node] = true;
                                structuralPool.add(node);
                            }
                        }
                    }
                }
            } else {
                for (int i = 0; i < nodes.count; i++) primaryPool.add(i);
            }

            // A non-rotating hub-side flexbody (for example a brake caliper) may
            // intentionally list both its suspension structure and the two wheel-axis
            // nodes. Those axis nodes are useful while attached, but become a destructive
            // locator when the wheel breaks away. Generated wheel/tire groups identify
            // genuinely rotating meshes, which must retain the full authored pool.
            if (hasStructuralGroup && !hasGeneratedWheelGroup && !hasAxisOnlyGroup) {
                primaryPool = panelAnchors(primaryPool, nodes, flex.partId[m], vehicle.beamGraph());
            }
            List<Integer> bindingPool = hasAxisOnlyGroup && hasStructuralGroup && !hasGeneratedWheelGroup
                    ? structuralPool : primaryPool;

            float[] pos = geom.positions;
            float[] norms = geom.normals;
            float[] uvs = geom.uvs;

            double sX = flex.scaleX[m], sY = flex.scaleY[m], sZ = flex.scaleZ[m];
            double pX = flex.posX[m],   pY = flex.posY[m],   pZ = flex.posZ[m];

            double rZ = Math.toRadians(flex.rotZ[m]);
            double rX = Math.toRadians(flex.rotX[m]);
            double rY = Math.toRadians(flex.rotY[m]);

            double cosZ = Math.cos(rZ), sinZ = Math.sin(rZ);
            double cosX = Math.cos(rX), sinX = Math.sin(rX);
            double cosY = Math.cos(rY), sinY = Math.sin(rY);

            SlotTransform slotCtx = flex.slotContext[m];
            double[] slotOrigin = slotCtx != null ? slotCtx.transformNode(0, 0, 0) : null;
            int meshVertexStart = ptr;
            int explicitZVertices = 0;

            for (int v = 0; v < geom.vertexCount; v++) {

                double origX = pos[v * 3], origY = pos[v * 3 + 1], origZ = pos[v * 3 + 2];
                origX *= sX; origY *= sY; origZ *= sZ;

                double x1 = origX * cosZ - origY * sinZ, y1 = origX * sinZ + origY * cosZ, z1 = origZ;
                double x2 = x1, y2 = y1 * cosX - z1 * sinX, z2 = y1 * sinX + z1 * cosX;
                double x3 = x2 * cosY + z2 * sinY, y3 = y2, z3 = -x2 * sinY + z2 * cosY;

                double lX = x3 + pX, lY = y3 + pY, lZ = z3 + pZ;
                if (slotCtx != null) {
                    slotCtx.transformNode(lX, lY, lZ, transformed);
                    lX = transformed[0];
                    lY = transformed[1];
                    lZ = transformed[2];
                }
                double staticMcX = lX, staticMcY = lZ, staticMcZ = -lY;

                flex.skinnedPosX[ptr] = (float) staticMcX;
                flex.skinnedPosY[ptr] = (float) staticMcY;
                flex.skinnedPosZ[ptr] = (float) staticMcZ;

                double nOrigX = 0, nOrigY = 0, nOrigZ = 1;
                if (norms != null && v * 3 + 2 < norms.length) {
                    // A normal is transformed by the inverse transpose of the
                    // position scale, not by the position scale itself.
                    double rawNx = inverseScaleNormal(norms[v * 3], sX);
                    double rawNy = inverseScaleNormal(norms[v * 3 + 1], sY);
                    double rawNz = inverseScaleNormal(norms[v * 3 + 2], sZ);
                    double nx1 = rawNx * cosZ - rawNy * sinZ, ny1 = rawNx * sinZ + rawNy * cosZ, nz1 = rawNz;
                    double nx2 = nx1, ny2 = ny1 * cosX - nz1 * sinX, nz2 = ny1 * sinX + nz1 * cosX;
                    double nx3 = nx2 * cosY + nz2 * sinY, ny3 = ny2, nz3 = -nx2 * sinY + nz2 * cosY;

                    if (slotCtx != null) {
                        slotCtx.transformNode(nx3, ny3, nz3, transformed);
                        nx3 = transformed[0] - slotOrigin[0];
                        ny3 = transformed[1] - slotOrigin[1];
                        nz3 = transformed[2] - slotOrigin[2];
                    }
                    nOrigX = nx3;
                    nOrigY = nz3;
                    nOrigZ = -ny3;
                }

                // There is no global fallback pool. If no usable basis exists inside the
                // mesh's own groups, fall back to a rigid binding at the vertex's own
                // position rather than reaching into nodes owned by other parts.
                boolean success = calculateWithPreferredPool(flex, nodes, ptr,
                        staticMcX, staticMcY, staticMcZ, nOrigX, nOrigY, nOrigZ,
                        beamGraph, ExplicitZMode.CONFIDENCE_PROBE, bindingPool, primaryPool, scratch);
                if (!success) {
                    applyFallbackRigidBinding(flex, nodes, ptr, staticMcX, staticMcY, staticMcZ, nOrigX, nOrigY, nOrigZ, primaryPool);
                }
                if (!flex.vUseCrossZ[ptr] && flex.vVzNode[ptr] >= 0) explicitZVertices++;

                if (uvs != null && v * 2 + 1 < uvs.length) {
                    flex.uvU[ptr] = uvs[v * 2]; flex.uvV[ptr] = uvs[v * 2 + 1];
                } else {
                    flex.uvU[ptr] = 0.0f; flex.uvV[ptr] = 0.0f;
                }
                ptr++;
            }

            boolean useStructuralExplicitZ = retainExplicitZForMesh(explicitZVertices, geom.vertexCount);
            for (int vertex = meshVertexStart; vertex < ptr; vertex++) {
                boolean deformBasis = flex.vUseCrossZ[vertex] || flex.vVzNode[vertex] >= 0;
                if (!deformBasis) continue;
                if (!useStructuralExplicitZ && flex.vVzNode[vertex] < 0) continue;
                double[] restNormal = scratch.restNormal;
                reconstructRestNormal(flex, nodes, vertex, restNormal);
                boolean rebound = calculateWithPreferredPool(flex, nodes, vertex,
                        flex.skinnedPosX[vertex], flex.skinnedPosY[vertex], flex.skinnedPosZ[vertex],
                        restNormal[0], restNormal[1], restNormal[2],
                        beamGraph,
                        useStructuralExplicitZ ? ExplicitZMode.STRUCTURAL : ExplicitZMode.DISABLED,
                        bindingPool, primaryPool, scratch);
                if (!rebound) {
                    applyFallbackRigidBinding(flex, nodes, vertex,
                            flex.skinnedPosX[vertex], flex.skinnedPosY[vertex], flex.skinnedPosZ[vertex],
                            restNormal[0], restNormal[1], restNormal[2], primaryPool);
                }
            }
        }
        LoadTiming.log("[flex] per-vertex binding (" + ptr + " verts)", bindStart);

        flex.isSkinningBound = true;
        System.out.println("Flexbody binding complete, total render vertices: " + flex.totalVertexCount);
        LoadTiming.log("[flex] binding total", totalStart);
    }

    /**
     * A detachable panel can share its node group with the pins left on the body.
     * Keep a single cohesive majority only when all other nodes are isolated
     * break-group mounts. Filter the entire mesh, including center and fallback
     * choices, so adjacent vertices cannot follow opposite sides of the break.
     */
    static List<Integer> panelAnchors(List<Integer> pool, NodeContainer nodes, int owner, BeamGraph graph) {
        if (pool.size() < 4) return pool;
        int seed = -1;
        boolean mount = false;
        for (int p : pool) {
            if (nodes.partId[p] != owner) return pool;
            boolean cohesive = false;
            for (int q : pool) {
                if (graph.cohesivelyConnected(p, q)) {
                    cohesive = true;
                    seed = p;
                    break;
                }
            }
            if (!cohesive) mount = true;
        }
        if (!mount || seed < 0) return pool;

        boolean[] reached = new boolean[nodes.count];
        int[] queue = new int[pool.size()];
        int end = 1;
        queue[0] = seed;
        reached[seed] = true;
        for (int i = 0; i < end; i++) {
            for (int q : pool) {
                if (reached[q] || !graph.cohesivelyConnected(queue[i], q)) continue;
                reached[q] = true;
                queue[end++] = q;
            }
        }
        if (end < 3 || end * 2 <= pool.size()) return pool;
        List<Integer> panel = new ArrayList<>(end);
        for (int p : pool) {
            if (reached[p]) {
                panel.add(p);
                continue;
            }
            boolean attached = false;
            for (int q : pool) {
                if (graph.cohesivelyConnected(p, q)) return pool;
                if (reached[q] && graph.connectedOnlyAcrossBreakGroup(p, q)) attached = true;
            }
            if (!attached) return pool;
        }
        // A thin or collinear chain may need an authored pin for its rotation.
        BasisSolution basis = new BasisSolution();
        basis.reset();
        int c = panel.getFirst();
        for (int i = 1; i < panel.size(); i++) {
            for (int j = i + 1; j < panel.size(); j++) {
                if (considerBasis(nodes, c, panel.get(i), panel.get(j),
                        nodes.baseX[c], nodes.baseY[c], nodes.baseZ[c], 0, basis)) return panel;
            }
        }
        return pool;
    }

    private static boolean[] collectWheelAxisNodes(WheelContainer wheels, int nodeCount) {
        boolean[] result = new boolean[nodeCount];
        for (int wheel = 0; wheel < wheels.count; wheel++) {
            markNode(result, wheels.node1[wheel]);
            markNode(result, wheels.node2[wheel]);
        }
        return result;
    }

    private static boolean[] collectGeneratedWheelNodes(WheelContainer wheels, int nodeCount) {
        boolean[] result = new boolean[nodeCount];
        for (int wheel = 0; wheel < wheels.count; wheel++) {
            int start = wheel * WheelContainer.MAX_RAYS;
            for (int ray = 0; ray < wheels.numRays[wheel]; ray++) {
                int index = start + ray;
                markNode(result, wheels.hubInnerNodes[index]);
                markNode(result, wheels.hubOuterNodes[index]);
                markNode(result, wheels.tireInnerNodes[index]);
                markNode(result, wheels.tireOuterNodes[index]);
            }
        }
        return result;
    }

    private static void markNode(boolean[] nodes, int node) {
        if (node >= 0 && node < nodes.length) nodes[node] = true;
    }

    private static double inverseScaleNormal(double component, double scale) {
        return Math.abs(scale) > MIN_INVERSE_SCALE_MAGNITUDE ? component / scale : 0.0;
    }

    static boolean calculateWithPreferredPool(FlexbodyContainer flex, NodeContainer nodes, int ptr,
                                                      double vx, double vy, double vz,
                                                      double nx, double ny, double nz,
                                                      BeamGraph.CohesiveBindingIndex graph, ExplicitZMode mode,
                                                      List<Integer> preferred, List<Integer> authored) {
        return calculateWithPreferredPool(flex, nodes, ptr, vx, vy, vz, nx, ny, nz, graph, mode,
                preferred, authored, new BindingScratch());
    }

    private static boolean calculateWithPreferredPool(FlexbodyContainer flex, NodeContainer nodes, int ptr,
                                                      double vx, double vy, double vz,
                                                      double nx, double ny, double nz,
                                                      BeamGraph.CohesiveBindingIndex graph, ExplicitZMode mode,
                                                      List<Integer> preferred, List<Integer> authored, BindingScratch scratch) {
        if (calculateDecoupledWeights(flex, nodes, ptr, vx, vy, vz, nx, ny, nz, graph, mode, preferred, scratch)) return true;
        // Excluding wheel-axis nodes is a preference, not permission to discard
        // the mesh's rotational frame. Sparse or collinear suspension groups may
        // need those explicitly authored anchors to define a usable plane.
        return preferred != authored && calculateDecoupledWeights(
                flex, nodes, ptr, vx, vy, vz, nx, ny, nz, graph, mode, authored, scratch);
    }

    static boolean calculateDecoupledWeights(FlexbodyContainer flex, NodeContainer nodes, int ptr,
                                              double vx, double vy, double vz,
                                              double normX, double normY, double normZ, List<Integer> pool) {
        return calculateDecoupledWeights(flex, nodes, ptr, vx, vy, vz,
                normX, normY, normZ, null, ExplicitZMode.STRUCTURAL, pool, new BindingScratch());
    }

    static boolean calculateDecoupledWeights(FlexbodyContainer flex, NodeContainer nodes, int ptr,
                                              double vx, double vy, double vz,
                                              double normX, double normY, double normZ,
                                              BeamGraph beamGraph, List<Integer> pool) {
        return calculateDecoupledWeights(flex, nodes, ptr, vx, vy, vz,
                normX, normY, normZ, beamGraph == null ? null : beamGraph.createCohesiveBindingIndex(),
                ExplicitZMode.CONFIDENCE_PROBE, pool, new BindingScratch());
    }

    private static boolean calculateDecoupledWeights(FlexbodyContainer flex, NodeContainer nodes, int ptr,
                                              double vx, double vy, double vz,
                                              double normX, double normY, double normZ,
                                              BeamGraph.CohesiveBindingIndex beamGraph, ExplicitZMode explicitZMode,
                                              List<Integer> pool, BindingScratch scratch) {
        if (pool.size() < 3) return false;

        int centerNode = pool.getFirst();
        double nearestDistanceSquared = Double.POSITIVE_INFINITY;
        for (int node : pool) {
            double dx = vx - nodes.baseX[node], dy = vy - nodes.baseY[node], dz = vz - nodes.baseZ[node];
            double distanceSquared = dx * dx + dy * dy + dz * dz;
            if (distanceSquared < nearestDistanceSquared) {
                nearestDistanceSquared = distanceSquared;
                centerNode = node;
            }
        }

        int candidateCount = collectCandidates(nodes, centerNode, vx, vy, vz, pool, scratch);
        if (candidateCount < 2) return false;

        int[] candidates = scratch.candidates;
        double[] distances = scratch.distances;
        BasisSolution best = scratch.planar;
        best.reset();
        boolean foundBasis = false;
        for (int first = 0; first < candidateCount - 1; first++) {
            for (int second = first + 1; second < candidateCount; second++) {
                double pairDistanceSquared = distances[first] + distances[second];
                // Score = distance * affine L1 gain / sin². The gain is at least one and
                // sin² at most one. Leave a float ulp of slack for rounding and keep ties.
                if (pairDistanceSquared > best.stabilityScore * (1.0 + Math.ulp(1.0f))) continue;
                foundBasis |= considerBasis(nodes, centerNode, candidates[first], candidates[second],
                        vx, vy, vz, pairDistanceSquared, best);
            }
        }
        // Dense rows can fill the shortlist before the first off-axis helper.
        // Keep one local axis and search only this pool, never excluded mounts.
        if (!foundBasis && pool.size() > candidateCount + 1) {
            for (int helper : pool) {
                if (helper == centerNode) continue;
                double dx = vx - nodes.baseX[helper], dy = vy - nodes.baseY[helper], dz = vz - nodes.baseZ[helper];
                double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < distances[candidateCount - 1]) continue;
                for (int i = 0; i < candidateCount; i++) {
                    foundBasis |= considerBasis(nodes, centerNode, candidates[i], helper,
                            vx, vy, vz, distances[i] + d2, best);
                }
            }
        }
        if (!foundBasis) return false;

        ExplicitZSolution explicitZ = scratch.explicit;
        explicitZ.reset();
        if (explicitZMode != ExplicitZMode.DISABLED) {
            findExplicitZ(nodes, beamGraph, centerNode, scratch, candidateCount, vx, vy, vz, explicitZMode);
        }

        if (explicitZ.found) {
            double normalLength = Math.sqrt(normX * normX + normY * normY + normZ * normZ);
            double normalScale = normalLength > MIN_INPUT_NORMAL_LENGTH ? 1.0 / normalLength : 0.0;
            double[] normalWeights = scratch.coordinates;
            solveBasisCoordinates(normalWeights,
                    normX * normalScale, normY * normalScale, normZ * normalScale,
                    best, explicitZ.zX, explicitZ.zY, explicitZ.zZ, explicitZ.determinant);

            flex.vCenterNode[ptr] = centerNode;
            flex.vVxNode[ptr] = best.vxNode;
            flex.vVyNode[ptr] = best.vyNode;
            flex.vVzNode[ptr] = explicitZ.vzNode;
            flex.vWeightX[ptr] = explicitZ.weightX;
            flex.vWeightY[ptr] = explicitZ.weightY;
            flex.vWeightZ[ptr] = explicitZ.weightZ;
            flex.vUseCrossZ[ptr] = false;
            flex.vRestCrossLength[ptr] = restCrossLength(best);
            if (flex.vNormWeightX != null) {
                flex.vNormWeightX[ptr] = (float) normalWeights[0];
                flex.vNormWeightY[ptr] = (float) normalWeights[1];
                flex.vNormWeightZ[ptr] = (float) normalWeights[2];
            }
            return true;
        }

        float normalWeightX = 0, normalWeightY = 0, normalWeightZ = 1;
        if (flex.vNormWeightX != null) {
            double normalLength = Math.sqrt(normX * normX + normY * normY + normZ * normZ);
            if (normalLength > MIN_INPUT_NORMAL_LENGTH) {
                double inX = normX / normalLength, inY = normY / normalLength, inZ = normZ / normalLength;
                double normalZ = inX * best.nX + inY * best.nY + inZ * best.nZ;
                double planarX = inX - normalZ * best.nX;
                double planarY = inY - normalZ * best.nY;
                double planarZ = inZ - normalZ * best.nZ;
                double dotU = planarX * best.uX + planarY * best.uY + planarZ * best.uZ;
                double dotV = planarX * best.vX + planarY * best.vY + planarZ * best.vZ;
                normalWeightX = (float) ((dotU * best.vLengthSquared - dotV * best.axisDot) * best.inverseDeterminant);
                normalWeightY = (float) ((dotV * best.uLengthSquared - dotU * best.axisDot) * best.inverseDeterminant);
                normalWeightZ = (float) normalZ;
            }
            flex.vNormWeightX[ptr] = normalWeightX;
            flex.vNormWeightY[ptr] = normalWeightY;
            flex.vNormWeightZ[ptr] = normalWeightZ;
        }

        flex.vCenterNode[ptr] = centerNode;
        flex.vVxNode[ptr] = best.vxNode;
        flex.vVyNode[ptr] = best.vyNode;
        flex.vVzNode[ptr] = -1;
        flex.vWeightX[ptr] = best.weightX;
        flex.vWeightY[ptr] = best.weightY;
        flex.vWeightZ[ptr] = (float) best.weightZ;
        flex.vUseCrossZ[ptr] = true;
        flex.vRestCrossLength[ptr] = restCrossLength(best);
        return true;
    }

    /** Stable nearest-first insertion keeps authored order at equal distances. */
    private static int collectCandidates(NodeContainer nodes, int centerNode, double vx, double vy, double vz,
                                         List<Integer> pool, BindingScratch scratch) {
        int capacity = Math.min(MAX_BASIS_CANDIDATES, pool.size() - 1);
        int[] candidates = scratch.candidates;
        double[] distances = scratch.distances;
        int candidateCount = 0;
        for (int node : pool) {
            if (node == centerNode) continue;
            double dx = vx - nodes.baseX[node], dy = vy - nodes.baseY[node], dz = vz - nodes.baseZ[node];
            double distanceSquared = dx * dx + dy * dy + dz * dz;
            if (candidateCount == capacity && distanceSquared >= distances[capacity - 1]) continue;
            int insert = Math.min(candidateCount, capacity - 1);
            while (insert > 0 && distanceSquared < distances[insert - 1]) {
                candidates[insert] = candidates[insert - 1];
                distances[insert] = distances[insert - 1];
                insert--;
            }
            candidates[insert] = node;
            distances[insert] = distanceSquared;
            if (candidateCount < capacity) candidateCount++;
        }
        return candidateCount;
    }

    private static float restCrossLength(BasisSolution basis) {
        return (float) Math.sqrt(basis.uLengthSquared * basis.vLengthSquared * basis.sineSquared);
    }

    static boolean retainExplicitZForMesh(int explicitVertices, int totalVertices) {
        return totalVertices > 0
                && explicitVertices >= Math.ceil(totalVertices * MIN_EXPLICIT_Z_MESH_COVERAGE);
    }

    private static void reconstructRestNormal(FlexbodyContainer flex, NodeContainer nodes, int vertex, double[] out) {
        int center = flex.vCenterNode[vertex];
        int vx = flex.vVxNode[vertex];
        int vy = flex.vVyNode[vertex];
        double ux = nodes.baseX[vx] - nodes.baseX[center];
        double uy = nodes.baseY[vx] - nodes.baseY[center];
        double uz = nodes.baseZ[vx] - nodes.baseZ[center];
        double vxAxis = nodes.baseX[vy] - nodes.baseX[center];
        double vyAxis = nodes.baseY[vy] - nodes.baseY[center];
        double vzAxis = nodes.baseZ[vy] - nodes.baseZ[center];
        double zx, zy, zz;
        int vz = flex.vVzNode[vertex];
        if (vz >= 0) {
            zx = nodes.baseX[vz] - nodes.baseX[center];
            zy = nodes.baseY[vz] - nodes.baseY[center];
            zz = nodes.baseZ[vz] - nodes.baseZ[center];
        } else {
            zx = uy * vzAxis - uz * vyAxis;
            zy = uz * vxAxis - ux * vzAxis;
            zz = ux * vyAxis - uy * vxAxis;
            double length = Math.sqrt(zx * zx + zy * zy + zz * zz);
            if (length > 0.0) {
                zx /= length;
                zy /= length;
                zz /= length;
            }
        }
        out[0] = flex.vNormWeightX[vertex] * ux + flex.vNormWeightY[vertex] * vxAxis + flex.vNormWeightZ[vertex] * zx;
        out[1] = flex.vNormWeightX[vertex] * uy + flex.vNormWeightY[vertex] * vyAxis + flex.vNormWeightZ[vertex] * zy;
        out[2] = flex.vNormWeightX[vertex] * uz + flex.vNormWeightY[vertex] * vzAxis + flex.vNormWeightZ[vertex] * zz;
    }

    private static void findExplicitZ(NodeContainer nodes, BeamGraph.CohesiveBindingIndex beamGraph, int centerNode,
                                      BindingScratch scratch, int candidateCount,
                                      double px, double py, double pz, ExplicitZMode mode) {
        BasisSolution planarBasis = scratch.planar;
        ExplicitZSolution best = scratch.explicit;
        double[] weights = scratch.coordinates;
        double[] distances = scratch.distances;
        double cx = nodes.baseX[centerNode], cy = nodes.baseY[centerNode], cz = nodes.baseZ[centerNode];
        double dX = px - cx, dY = py - cy, dZ = pz - cz;
        double crossX = planarBasis.uY * planarBasis.vZ - planarBasis.uZ * planarBasis.vY;
        double crossY = planarBasis.uZ * planarBasis.vX - planarBasis.uX * planarBasis.vZ;
        double crossZ = planarBasis.uX * planarBasis.vY - planarBasis.uY * planarBasis.vX;
        double crossLengthSquared = crossX * crossX + crossY * crossY + crossZ * crossZ;

        for (int i = 0; i < candidateCount; i++) {
            int vzNode = scratch.candidates[i];
            if (vzNode == planarBasis.vxNode || vzNode == planarBasis.vyNode) continue;
            int topologyScore = beamGraph == null ? 0 : beamGraph.localCageScore(vzNode, centerNode,
                    planarBasis.vxNode, planarBasis.vyNode);
            if (topologyScore == Integer.MAX_VALUE) continue;
            double zX = nodes.baseX[vzNode] - cx;
            double zY = nodes.baseY[vzNode] - cy;
            double zZ = nodes.baseZ[vzNode] - cz;
            double zLengthSquared = zX * zX + zY * zY + zZ * zZ;
            if (zLengthSquared < MIN_AXIS_LENGTH_SQUARED) continue;

            double determinant = crossX * zX + crossY * zY + crossZ * zZ;
            double outOfPlaneSineSquared = determinant * determinant / (crossLengthSquared * zLengthSquared);
            if (outOfPlaneSineSquared < squaredSine(MIN_USABLE_BASIS_ANGLE_DEGREES)) continue;

            solveBasisCoordinates(weights, dX, dY, dZ, planarBasis, zX, zY, zZ, determinant);
            if (!finiteAndSafe(weights)) continue;
            double affineGain = affineNodeGain(weights[0], weights[1], weights[2]);
            if (affineGain > MAX_AFFINE_NODE_GAIN) continue;
            if (mode == ExplicitZMode.CONFIDENCE_PROBE
                    && affineGain + EXPLICIT_Z_SENSITIVITY_MARGIN >= crossBasisSensitivity(planarBasis)) continue;

            boolean preferredAngle = outOfPlaneSineSquared >= squaredSine(PREFERRED_BASIS_ANGLE_DEGREES);
            boolean preferredCoordinates = withinPreferredLocatorBounds(weights[0])
                    && withinPreferredLocatorBounds(weights[1])
                    && withinPreferredLocatorBounds(weights[2]);
            int tier = BasisSolution.preferenceTier(preferredAngle, preferredCoordinates);
            if (best.accepts(topologyScore, tier, distances[i], outOfPlaneSineSquared)) {
                best.set(vzNode, zX, zY, zZ, determinant,
                        (float) weights[0], (float) weights[1], (float) weights[2],
                        topologyScore, tier, distances[i], outOfPlaneSineSquared);
            }
        }
    }

    /**
     * A fourth locator node is useful only when it belongs to the same compact
     * structural cage as the planar basis. Spatial proximity alone can select a
     * node from a bumper, lamp or liner that later detaches independently.
     */
    static int localCageScore(BeamGraph graph, int vzNode, int centerNode, int vxNode, int vyNode) {
        if (graph == null) return 0;
        int[] anchors = {centerNode, vxNode, vyNode};
        int directConnections = 0;
        for (int anchor : anchors) {
            if (graph.cohesivelyConnected(vzNode, anchor)) directConnections++;
            int hops = graph.hopDistance(vzNode, anchor, MAX_COHESIVE_CAGE_HOPS, true);
            if (hops < 0) return Integer.MAX_VALUE;
        }
        if (directConnections == 0) return Integer.MAX_VALUE;

        // Fewer missing direct links means a more cohesive local cage. The hop
        // checks above are a validity gate, not another weighted heuristic.
        return anchors.length - directConnections;
    }

    private static void solveBasisCoordinates(double[] out, double dX, double dY, double dZ, BasisSolution basis,
                                              double zX, double zY, double zZ, double determinant) {
        double uX = basis.uX, uY = basis.uY, uZ = basis.uZ;
        double vX = basis.vX, vY = basis.vY, vZ = basis.vZ;
        double vCrossZX = vY * zZ - vZ * zY;
        double vCrossZY = vZ * zX - vX * zZ;
        double vCrossZZ = vX * zY - vY * zX;
        double dCrossZX = dY * zZ - dZ * zY;
        double dCrossZY = dZ * zX - dX * zZ;
        double dCrossZZ = dX * zY - dY * zX;
        double uCrossVX = uY * vZ - uZ * vY;
        double uCrossVY = uZ * vX - uX * vZ;
        double uCrossVZ = uX * vY - uY * vX;
        out[0] = (dX * vCrossZX + dY * vCrossZY + dZ * vCrossZZ) / determinant;
        out[1] = (uX * dCrossZX + uY * dCrossZY + uZ * dCrossZZ) / determinant;
        out[2] = (uCrossVX * dX + uCrossVY * dY + uCrossVZ * dZ) / determinant;
    }

    private static boolean finiteAndSafe(double[] coordinates) {
        for (double coordinate : coordinates) {
            if (!Double.isFinite(coordinate) || Math.abs(coordinate) > MAX_SAFE_LOCATOR_MAGNITUDE) return false;
        }
        return true;
    }

    private static boolean considerBasis(NodeContainer nodes, int centerNode, int vxNode, int vyNode,
                                         double px, double py, double pz, double pairDistanceSquared,
                                         BasisSolution best) {
        double cx = nodes.baseX[centerNode], cy = nodes.baseY[centerNode], cz = nodes.baseZ[centerNode];
        double uX = nodes.baseX[vxNode] - cx, uY = nodes.baseY[vxNode] - cy, uZ = nodes.baseZ[vxNode] - cz;
        double vX = nodes.baseX[vyNode] - cx, vY = nodes.baseY[vyNode] - cy, vZ = nodes.baseZ[vyNode] - cz;
        double uLengthSquared = uX * uX + uY * uY + uZ * uZ;
        double vLengthSquared = vX * vX + vY * vY + vZ * vZ;
        if (uLengthSquared < MIN_AXIS_LENGTH_SQUARED || vLengthSquared < MIN_AXIS_LENGTH_SQUARED) return false;

        double axisDot = uX * vX + uY * vY + uZ * vZ;
        double cosineSquared = axisDot * axisDot / (uLengthSquared * vLengthSquared);
        double sineSquared = 1.0 - Math.min(1.0, Math.max(0.0, cosineSquared));
        if (sineSquared < squaredSine(MIN_USABLE_BASIS_ANGLE_DEGREES)) return false;

        double crossX = uY * vZ - uZ * vY;
        double crossY = uZ * vX - uX * vZ;
        double crossZ = uX * vY - uY * vX;
        double crossLengthSquared = crossX * crossX + crossY * crossY + crossZ * crossZ;
        if (crossLengthSquared < MIN_BASIS_NORMAL_LENGTH_SQUARED) return false;
        double inverseCrossLength = 1.0 / Math.sqrt(crossLengthSquared);
        double nX = crossX * inverseCrossLength, nY = crossY * inverseCrossLength, nZ = crossZ * inverseCrossLength;

        double dX = px - cx, dY = py - cy, dZ = pz - cz;
        double weightZ = dX * nX + dY * nY + dZ * nZ;
        double planarX = dX - weightZ * nX, planarY = dY - weightZ * nY, planarZ = dZ - weightZ * nZ;
        double determinant = uLengthSquared * vLengthSquared - axisDot * axisDot;
        if (determinant <= MIN_BASIS_NORMAL_LENGTH_SQUARED) return false;
        double inverseDeterminant = 1.0 / determinant;
        double dotU = planarX * uX + planarY * uY + planarZ * uZ;
        double dotV = planarX * vX + planarY * vY + planarZ * vZ;
        float weightX = (float) ((dotU * vLengthSquared - dotV * axisDot) * inverseDeterminant);
        float weightY = (float) ((dotV * uLengthSquared - dotU * axisDot) * inverseDeterminant);
        if (!Float.isFinite(weightX) || !Float.isFinite(weightY) || !Double.isFinite(weightZ)
                || Math.abs(weightX) > MAX_SAFE_LOCATOR_MAGNITUDE
                || Math.abs(weightY) > MAX_SAFE_LOCATOR_MAGNITUDE
                || Math.abs(weightZ) > MAX_SAFE_LOCATOR_MAGNITUDE) return false;
        boolean preferredAngle = sineSquared >= squaredSine(PREFERRED_BASIS_ANGLE_DEGREES);
        boolean preferredCoordinates = withinPreferredLocatorBounds(weightX) && withinPreferredLocatorBounds(weightY);
        int preferenceTier = BasisSolution.preferenceTier(preferredAngle, preferredCoordinates);
        double affineGain = affineNodeGain(weightX, weightY, 0.0);
        double stabilityScore = pairDistanceSquared * affineGain / sineSquared;
        if (!best.accepts(stabilityScore, preferenceTier, pairDistanceSquared, sineSquared)) return false;
        best.set(vxNode, vyNode, uX, uY, uZ, vX, vY, vZ, nX, nY, nZ,
                uLengthSquared, vLengthSquared, axisDot, inverseDeterminant, weightX, weightY, weightZ,
                stabilityScore, pairDistanceSquared, sineSquared, preferenceTier);
        return true;
    }

    private static double squaredSine(double degrees) {
        double sine = Math.sin(Math.toRadians(degrees));
        return sine * sine;
    }

    private static boolean withinPreferredLocatorBounds(double value) {
        return value >= PREFERRED_LOCATOR_MIN && value <= PREFERRED_LOCATOR_MAX;
    }

    static double affineNodeGain(double weightX, double weightY, double weightZ) {
        double centerWeight = 1.0 - weightX - weightY - weightZ;
        return Math.abs(centerWeight) + Math.abs(weightX) + Math.abs(weightY) + Math.abs(weightZ);
    }

    /**
     * First-order displacement sensitivity of the three-node representation.
     * The affine term covers translation of the planar locators; the second
     * term estimates how strongly the metric normal offset reacts when either
     * planar axis rotates.
     */
    private static double crossBasisSensitivity(BasisSolution basis) {
        double sine = Math.sqrt(basis.sineSquared);
        double inverseAxisScale = 1.0 / Math.sqrt(basis.uLengthSquared)
                + 1.0 / Math.sqrt(basis.vLengthSquared);
        double normalRotationGain = Math.abs(basis.weightZ) * inverseAxisScale / sine;
        return affineNodeGain(basis.weightX, basis.weightY, 0.0) + normalRotationGain;
    }

    private static final class BasisSolution {
        int vxNode, vyNode;
        double uX, uY, uZ, vX, vY, vZ, nX, nY, nZ;
        double uLengthSquared, vLengthSquared, axisDot, inverseDeterminant;
        float weightX, weightY;
        double weightZ;
        double pairDistanceSquared, stabilityScore, sineSquared;
        int preferenceTier;

        void reset() {
            pairDistanceSquared = stabilityScore = Double.POSITIVE_INFINITY;
            sineSquared = 0;
            preferenceTier = Integer.MAX_VALUE;
        }

        static int preferenceTier(boolean preferredAngle, boolean preferredCoordinates) {
            if (preferredAngle && preferredCoordinates) return PREFERRED_ANGLE_AND_COORDINATES;
            if (preferredAngle) return PREFERRED_ANGLE_ONLY;
            if (preferredCoordinates) return PREFERRED_COORDINATES_ONLY;
            return USABLE_FALLBACK;
        }

        private static final int PREFERRED_ANGLE_AND_COORDINATES = 0;
        private static final int PREFERRED_ANGLE_ONLY = 1;
        private static final int PREFERRED_COORDINATES_ONLY = 2;
        private static final int USABLE_FALLBACK = 3;

        boolean accepts(double candidateScore, int tier, double distanceSquared, double candidateSineSquared) {
            int scoreOrder = Double.compare(candidateScore, stabilityScore);
            if (scoreOrder != 0) return scoreOrder < 0;
            if (tier != preferenceTier) return tier < preferenceTier;
            int distanceOrder = Double.compare(distanceSquared, pairDistanceSquared);
            return distanceOrder < 0 || (distanceOrder == 0 && candidateSineSquared > sineSquared);
        }

        void set(int vxNode, int vyNode,
                 double uX, double uY, double uZ, double vX, double vY, double vZ,
                 double nX, double nY, double nZ,
                 double uLengthSquared, double vLengthSquared, double axisDot, double inverseDeterminant,
                 float weightX, float weightY, double weightZ,
                 double stabilityScore, double pairDistanceSquared, double sineSquared, int preferenceTier) {
            this.vxNode = vxNode;
            this.vyNode = vyNode;
            this.uX = uX; this.uY = uY; this.uZ = uZ;
            this.vX = vX; this.vY = vY; this.vZ = vZ;
            this.nX = nX; this.nY = nY; this.nZ = nZ;
            this.uLengthSquared = uLengthSquared;
            this.vLengthSquared = vLengthSquared;
            this.axisDot = axisDot;
            this.inverseDeterminant = inverseDeterminant;
            this.weightX = weightX;
            this.weightY = weightY;
            this.weightZ = weightZ;
            this.stabilityScore = stabilityScore;
            this.pairDistanceSquared = pairDistanceSquared;
            this.sineSquared = sineSquared;
            this.preferenceTier = preferenceTier;
        }
    }

    private static final class ExplicitZSolution {
        boolean found;
        int vzNode;
        double zX, zY, zZ;
        double determinant;
        float weightX, weightY, weightZ;
        int topologyScore, preferenceTier;
        double distanceSquared, sineSquared;

        void reset() {
            found = false;
            topologyScore = preferenceTier = Integer.MAX_VALUE;
            distanceSquared = Double.POSITIVE_INFINITY;
            sineSquared = 0;
        }

        boolean accepts(int candidateTopologyScore, int tier,
                        double candidateDistanceSquared, double candidateSineSquared) {
            if (tier != preferenceTier) return tier < preferenceTier;
            int distanceOrder = Double.compare(candidateDistanceSquared, distanceSquared);
            if (distanceOrder != 0) return distanceOrder < 0;
            if (candidateTopologyScore != topologyScore) return candidateTopologyScore < topologyScore;
            return candidateSineSquared > sineSquared;
        }

        void set(int vzNode, double zX, double zY, double zZ, double determinant,
                 float weightX, float weightY, float weightZ,
                 int topologyScore, int preferenceTier, double distanceSquared, double sineSquared) {
            found = true;
            this.vzNode = vzNode;
            this.zX = zX;
            this.zY = zY;
            this.zZ = zZ;
            this.determinant = determinant;
            this.weightX = weightX;
            this.weightY = weightY;
            this.weightZ = weightZ;
            this.topologyScore = topologyScore;
            this.preferenceTier = preferenceTier;
            this.distanceSquared = distanceSquared;
            this.sineSquared = sineSquared;
        }
    }

    private static void applyFallbackRigidBinding(FlexbodyContainer flex, NodeContainer nodes, int ptr,
                                                  double vx, double vy, double vz,
                                                  double normX, double normY, double normZ, List<Integer> pool) {
        int bestC = pool.isEmpty() ? 0 : pool.get(0);
        double minDistSq = Double.MAX_VALUE;
        for (int n : pool) {
            double dx = vx - nodes.baseX[n], dy = vy - nodes.baseY[n], dz = vz - nodes.baseZ[n];
            double dSq = dx * dx + dy * dy + dz * dz;
            if (dSq < minDistSq) { minDistSq = dSq; bestC = n; }
        }

        flex.vCenterNode[ptr] = bestC;
        flex.vVxNode[ptr]     = bestC;
        flex.vVyNode[ptr]     = bestC;
        flex.vVzNode[ptr]     = -1;
        flex.vWeightX[ptr]    = 0.0f; flex.vWeightY[ptr]    = 0.0f; flex.vWeightZ[ptr]    = 0.0f;
        flex.vUseCrossZ[ptr]  = false;
        flex.vRestCrossLength[ptr] = 0.0f;

        flex.skinnedPosX[ptr] = (float) (vx - nodes.baseX[bestC]);
        flex.skinnedPosY[ptr] = (float) (vy - nodes.baseY[bestC]);
        flex.skinnedPosZ[ptr] = (float) (vz - nodes.baseZ[bestC]);

        if (flex.vNormWeightX != null) {
            double nLen = Math.sqrt(normX * normX + normY * normY + normZ * normZ);
            flex.vNormWeightX[ptr] = (float)(nLen > MIN_INPUT_NORMAL_LENGTH ? normX / nLen : 0);
            flex.vNormWeightY[ptr] = (float)(nLen > MIN_INPUT_NORMAL_LENGTH ? normY / nLen : 1);
            flex.vNormWeightZ[ptr] = (float)(nLen > MIN_INPUT_NORMAL_LENGTH ? normZ / nLen : 0);
        }
    }
}
