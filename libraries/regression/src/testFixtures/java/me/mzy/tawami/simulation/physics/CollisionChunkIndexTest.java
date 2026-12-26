package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CollisionChunkIndexTest {
    @Test
    void movingFrameRemovesCommonTravelButKeepsRelativeSweeps() {
        SoftBodyVehicle vehicle = selfCollisionVehicle(-1, -1);
        vehicle.nodes.posX[3] = vehicle.nodes.baseX[3] = .15f;
        for (int i = 0; i < 4; i++) {
            vehicle.nodes.velX[i] = 60;
            vehicle.nodes.prevPosX[i] = vehicle.nodes.posX[i] - .03f;
        }
        vehicle.collisionChunks.rebuild();
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        assertEquals(1, countSelf(vehicle, pipeline, manager, false));
        assertEquals(0, countSelf(vehicle, pipeline, manager, true));

        vehicle.nodes.velX[3] = 20;
        assertEquals(1, countSelf(vehicle, pipeline, manager, true), "predicted crossing");
        vehicle.nodes.velX[3] = 60;
        vehicle.nodes.prevPosX[3] = -.12f;
        assertEquals(1, countSelf(vehicle, pipeline, manager, true), "previous crossing");
    }

    private static int countSelf(SoftBodyVehicle vehicle, CollisionPipeline pipeline,
                                 SoftBodyCollisionManager manager, boolean moving) {
        manager.clearContacts();
        vehicle.collisionChunks.refit(.005, false, moving);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));
        return manager.contactCount.get();
    }

    @Test
    void worldSweepKeepsRelativeApproachAndPastCrossings() {
        SoftBodyVehicle face = triangleVehicleAtOrigin();
        SoftBodyVehicle point = new SoftBodyVehicle(null);
        setNode(point, 0, .45f, .25f, .25f, true);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        for (int sign : new int[]{1, -1}) {
            for (int i = 0; i < face.nodes.count; i++) face.nodes.velX[i] = sign * 60;
            point.nodes.posX[0] = sign * .75f;
            point.nodes.prevPosX[0] = point.nodes.posX[0];
            point.nodes.velX[0] = sign * 60;
            assertEquals(0, countCross(face, point, pipeline, manager), "parallel");
            point.nodes.prevPosX[0] = point.nodes.posX[0] = sign * .45f;
            point.nodes.velX[0] *= -1;
            assertEquals(1, countCross(face, point, pipeline, manager), "head-on");
            point.nodes.velX[0] *= -1;
            point.nodes.prevPosX[0] *= -1;
            assertEquals(1, countCross(face, point, pipeline, manager), "past crossing");
        }
    }

    private static int countCross(SoftBodyVehicle face, SoftBodyVehicle point,
                                  CollisionPipeline pipeline, SoftBodyCollisionManager manager) {
        manager.clearContacts();
        refitTraffic(List.of(face, point));
        pipeline.generateChunkCollisionCandidates(face, List.of(point));
        return manager.contactCount.get();
    }

    private static void refitTraffic(List<SoftBodyVehicle> traffic) {
        CollisionChunkIndex.selectIsolatedVehicles(traffic, .005);
        for (SoftBodyVehicle car : traffic) {
            car.collisionChunks.refit(.005, false, car.collisionChunks.isolated());
        }
    }

    @Test
    void impactRetainsWorldFrameSelfCandidatesWithoutDisablingDistantCars() {
        SoftBodyVehicle car = selfCollisionVehicle(-1, -1);
        car.nodes.posX[3] = car.nodes.baseX[3] = .15f;
        for (int i = 0; i < 4; i++) {
            car.nodes.velX[i] = 60;
            car.nodes.prevPosX[i] = car.nodes.posX[i] - .03f;
        }
        SoftBodyVehicle other = new SoftBodyVehicle(null);
        setNode(other, 0, .6f, .25f, .25f, true);
        other.nodes.velX[0] = -60;
        SoftBodyVehicle distant = triangleVehicleAtOrigin();
        distant.entityX = 20;
        List<SoftBodyVehicle> traffic = List.of(car, other, distant);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        for (boolean near : new boolean[]{true, false, true}) {
            other.entityX = near ? 0 : 5;
            refitTraffic(traffic);
            assertEquals(!near, car.collisionChunks.isolated());
            assertEquals(!near, other.collisionChunks.isolated());
            assertTrue(distant.collisionChunks.isolated());
            manager.clearContacts();
            pipeline.generateChunkCollisionCandidates(car, List.of(car));
            assertEquals(near ? 1 : 0, manager.contactCount.get());
        }
    }

    @Test
    void detailedRefitTimersDoNotChangeCollisionBoundsAndClearWhenDisabled() {
        SoftBodyVehicle triangleVehicle = triangleVehicleAtOrigin();
        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        setNode(nodeVehicle, 0, 0.0f, 0.25f, 0.25f, true);
        triangleVehicle.collisionChunks.rebuild();
        nodeVehicle.collisionChunks.rebuild();

        triangleVehicle.collisionChunks.refit(0.0, true);
        nodeVehicle.collisionChunks.refit(0.0, true);
        long measuredNanos = refitTimerNanos(triangleVehicle.collisionChunks)
                + refitTimerNanos(nodeVehicle.collisionChunks);
        assertTrue(measuredNanos > 0L, "detailed refit records stage timings");
        SoftBodyCollisionManager detailedManager = new SoftBodyCollisionManager();
        new CollisionPipeline(new VoxelSnapshot(), detailedManager)
                .generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));
        int detailedContactCount = detailedManager.contactCount.get();
        assertTrue(detailedContactCount > 0, "fixture produces a broadphase candidate");
        int detailedNodeId = detailedManager.contactNodeId[0];

        triangleVehicle.collisionChunks.refit(0.0, false);
        nodeVehicle.collisionChunks.refit(0.0, false);
        assertEquals(0L, refitTimerNanos(triangleVehicle.collisionChunks));
        assertEquals(0L, refitTimerNanos(nodeVehicle.collisionChunks));
        SoftBodyCollisionManager untimedManager = new SoftBodyCollisionManager();
        new CollisionPipeline(new VoxelSnapshot(), untimedManager)
                .generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));
        assertEquals(detailedContactCount, untimedManager.contactCount.get(),
                "turning timing off preserves the collision result");
        assertEquals(detailedNodeId, untimedManager.contactNodeId[0],
                "turning timing off preserves the collision bounds and selected node");
    }

    @Test
    void completeTriangleFindsNodeEvenWhenItSpansSeveralNodeChunks() {
        SoftBodyVehicle triangleVehicle = new SoftBodyVehicle(null);
        setNode(triangleVehicle, 0, -10.0f, 0.0f, 0.0f, false);
        setNode(triangleVehicle, 1, 10.0f, 0.0f, 0.0f, false);
        setNode(triangleVehicle, 2, 0.0f, 1.0f, 0.0f, false);
        triangleVehicle.triangles.count = 1;
        triangleVehicle.triangles.node1[0] = 0;
        triangleVehicle.triangles.node2[0] = 1;
        triangleVehicle.triangles.node3[0] = 2;
        triangleVehicle.triangles.partId[0] = -1;
        triangleVehicle.triangles.collision[0] = true;

        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        for (int node = 0; node < 100; node++) {
            setNode(nodeVehicle, node, node == 50 ? 0.0f : node - 50.0f, node == 50 ? 0.5f : 100.0f, 0.0f, true);
        }

        triangleVehicle.collisionChunks.rebuild();
        nodeVehicle.collisionChunks.rebuild();
        triangleVehicle.collisionChunks.refit(0.0);
        nodeVehicle.collisionChunks.refit(0.0);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(triangleVehicle, List.of(triangleVehicle, nodeVehicle));

        assertEquals(1, manager.contactCount.get());
        assertEquals(50, manager.contactNodeId[0]);
        assertTrue(nodeVehicle.collisionChunks.nodeChunkCount() >= 2);
    }

    @Test
    void spatiallyOversizedTriangleGetsItsOwnMeshlet() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        int node = 0;
        for (int triangle = 0; triangle < 12; triangle++) {
            float x = triangle * 0.2f;
            setNode(vehicle, node, x, 0.0f, 0.0f, false);
            setNode(vehicle, node + 1, x + 0.1f, 0.0f, 0.0f, false);
            setNode(vehicle, node + 2, x, 0.1f, 0.0f, false);
            addTriangle(vehicle, triangle, node, node + 1, node + 2);
            node += 3;
        }
        setNode(vehicle, node, -50.0f, 0.0f, 0.0f, false);
        setNode(vehicle, node + 1, 50.0f, 0.0f, 0.0f, false);
        setNode(vehicle, node + 2, 0.0f, 10.0f, 0.0f, false);
        addTriangle(vehicle, 12, node, node + 1, node + 2);

        vehicle.collisionChunks.rebuild();

        assertEquals(1, vehicle.collisionChunks.oversizedTriangleCount());
        assertEquals(1, vehicle.collisionChunks.triangleMeshletEnd(0)
                - vehicle.collisionChunks.triangleMeshletStart(0));
    }

    @Test
    void predictedNodeAndTriangleBoundsRetainFutureOverlap() {
        SoftBodyVehicle triangleVehicle = new SoftBodyVehicle(null);
        setNode(triangleVehicle, 0, 5.0f, 0.0f, 0.0f, false);
        setNode(triangleVehicle, 1, 5.0f, 1.0f, 0.0f, false);
        setNode(triangleVehicle, 2, 5.0f, 0.0f, 1.0f, false);
        addTriangle(triangleVehicle, 0, 0, 1, 2);

        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        setNode(nodeVehicle, 0, 0.0f, 0.25f, 0.25f, true);
        nodeVehicle.nodes.velX[0] = 5.0f;

        triangleVehicle.collisionChunks.rebuild();
        nodeVehicle.collisionChunks.rebuild();
        triangleVehicle.collisionChunks.refit(1.0);
        nodeVehicle.collisionChunks.refit(1.0);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));

        assertEquals(1, manager.contactCount.get());
    }

    @Test
    void chunkSapSkipsNodeChunksThatCannotOverlapOnItsActiveAxis() {
        SoftBodyVehicle triangleVehicle = triangleVehicleAtOrigin();
        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        for (int node = 0; node < 64; node++) {
            float x = node < 32 ? -100.0f - node : 100.0f + node;
            setNode(nodeVehicle, node, x, 0.25f, 0.25f, true);
        }

        refit(triangleVehicle, nodeVehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));

        assertTrue(nodeVehicle.collisionChunks.nodeChunkCount() > 1);
        assertEquals(0, triangleVehicle.collisionChunkPairTests,
                "the chunk SAP should reject separated chunks before their 3D AABB tests");
        assertEquals(0, manager.contactCount.get());
    }

    @Test
    void localNodeSapScansOnlyTheOneDimensionalCandidates() {
        SoftBodyVehicle triangleVehicle = triangleVehicleAtOrigin();
        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        for (int node = 0; node < 16; node++) {
            float x = node < 7 ? -100.0f - node : node == 7 ? 0.0f : 100.0f + node;
            setNode(nodeVehicle, node, x, 0.25f, 0.25f, true);
        }

        refit(triangleVehicle, nodeVehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));

        assertEquals(1, nodeVehicle.collisionChunks.nodeChunkCount());
        assertEquals(1, triangleVehicle.collisionFinePairTests,
                "the local SAP should avoid 3D tests for the other fifteen nodes");
        assertEquals(1, triangleVehicle.collisionChunkPairProductive);
        assertEquals(1, manager.contactCount.get());
        assertEquals(7, manager.contactNodeId[0]);
    }

    @Test
    void localNodeSapChoosesTheNarrowestAxisForEachMeshletChunkPair() {
        SoftBodyVehicle triangleVehicle = new SoftBodyVehicle(null);
        setNode(triangleVehicle, 0, -500.0f, 0.0f, 0.0f, false);
        setNode(triangleVehicle, 1, 500.0f, 0.0f, 0.0f, false);
        setNode(triangleVehicle, 2, 0.0f, 1.0f, 0.0f, false);
        addTriangle(triangleVehicle, 0, 0, 1, 2);

        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        for (int node = 0; node < 16; node++) {
            float y = node == 7 ? 0.25f : 100.0f + node;
            setNode(nodeVehicle, node, node * 30.0f, y, 0.0f, true);
        }

        refit(triangleVehicle, nodeVehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));

        assertEquals(1, nodeVehicle.collisionChunks.nodeChunkCount());
        assertEquals(1, triangleVehicle.collisionFinePairTests,
                "the pair should choose Y instead of scanning every node on the chunk's longest X axis");
        assertEquals(1, manager.contactCount.get());
        assertEquals(7, manager.contactNodeId[0]);
    }

    @Test
    void spatialLeavesAreRefinedIntoIslandHomogeneousChunksAndMeshlets() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        for (int node = 0; node < 8; node++) {
            setNode(vehicle, node, node * 0.1f, 0.0f, 0.0f, true);
            vehicle.nodes.partId[node] = node % 2 == 0 ? 3 : 7;
        }
        // Connect even nodes into one atomic island and odd nodes into a second atomic island.
        addStructuralBeam(vehicle, 0, 2);
        addStructuralBeam(vehicle, 2, 4);
        addStructuralBeam(vehicle, 4, 6);
        addStructuralBeam(vehicle, 1, 3);
        addStructuralBeam(vehicle, 3, 5);
        addStructuralBeam(vehicle, 5, 7);

        addTriangle(vehicle, 0, 0, 2, 4);
        addTriangle(vehicle, 1, 1, 3, 5);
        addTriangle(vehicle, 2, 2, 4, 6);
        addTriangle(vehicle, 3, 3, 5, 7);

        vehicle.collisionChunks.rebuild();

        assertEquals(2, vehicle.collisionChunks.nodeChunkCount());
        assertTrue(vehicle.collisionChunks.nodeChunkSuperIsland(0)
                != vehicle.collisionChunks.nodeChunkSuperIsland(1));
        assertEquals(2, vehicle.collisionChunks.triangleMeshletCount());
        assertTrue(vehicle.collisionChunks.triangleMeshletSuperIsland(0)
                != vehicle.collisionChunks.triangleMeshletSuperIsland(1));
    }

    @Test
    void sameSuperIslandSkipsSelfCollisionBeforeChunkAabbTest() {
        SoftBodyVehicle vehicle = selfCollisionVehicle(4, 4);
        vehicle.nodes.partId[0] = 4;
        vehicle.nodes.partId[1] = 4;
        vehicle.nodes.partId[2] = 4;
        // Connect triangle vertices and node 3 into one cohesive atomic island.
        addStructuralBeam(vehicle, 0, 1);
        addStructuralBeam(vehicle, 1, 2);
        addStructuralBeam(vehicle, 2, 0);
        addStructuralBeam(vehicle, 0, 3);
        refit(vehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));

        assertEquals(0, vehicle.collisionChunkPairTests);
        assertEquals(0, manager.contactCount.get());
    }

    @Test
    void disconnectedSamePartSubBodiesStillProduceSelfCollisionCandidates() {
        SoftBodyVehicle vehicle = selfCollisionVehicle(4, 4);
        // Triangle (0, 1, 2) is its own connected body; node 3 is a loose body in the same partId.
        addStructuralBeam(vehicle, 0, 1);
        addStructuralBeam(vehicle, 1, 2);
        addStructuralBeam(vehicle, 2, 0);
        refit(vehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));

        assertEquals(1, vehicle.collisionChunkPairTests);
        assertEquals(1, manager.contactCount.get());
        assertEquals(3, manager.contactNodeId[0]);
    }

    @Test
    void differentKnownPartsStillProduceSelfCollisionCandidates() {
        SoftBodyVehicle vehicle = selfCollisionVehicle(4, 5);
        refit(vehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));

        assertEquals(1, vehicle.collisionChunkPairTests);
        assertEquals(1, manager.contactCount.get());
        assertEquals(3, manager.contactNodeId[0]);
    }

    @Test
    void assembledClearanceLetsAdjacentPartsRestAndStillResistsCompression() {
        SoftBodyVehicle vehicle = assembledSelfCollisionVehicle(0.020f);
        refit(vehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));

        assertEquals(1, manager.contactCount.get());
        assertEquals(0.018f, manager.contactThickness[0], 1.0e-6f);
        pipeline.solveSoftBodyContacts(List.of(vehicle), 0.0005f);
        assertEquals(0.020f, vehicle.nodes.posX[3], 1.0e-6f);

        vehicle.nodes.posX[3] = 0.010f;
        pipeline.solveSoftBodyContacts(List.of(vehicle), 0.0005f);
        assertEquals(0.018f, separationX(vehicle), 1.0e-6f);
    }

    @Test
    void assembledClearanceStillAllowsFullSweptResponse() {
        SoftBodyVehicle vehicle = assembledSelfCollisionVehicle(0.020f);
        vehicle.nodes.prevPosX[3] = 1.0f;
        vehicle.nodes.posX[3] = -1.0f;
        refit(vehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));

        assertEquals(1, manager.contactCount.get());
        assertEquals(0.018f, manager.contactThickness[0], 1.0e-6f);
        pipeline.solveSoftBodyContacts(List.of(vehicle), 0.0005f);
        assertEquals(1, manager.sweptResolvedCount.get());
        assertEquals(CollisionPipeline.SOFT_CONTACT_THICKNESS, separationX(vehicle), 1.0e-6f);
    }

    @Test
    void nodesFarApartAtAssemblyKeepFullContactThicknessWhenTheyApproach() {
        SoftBodyVehicle vehicle = assembledSelfCollisionVehicle(0.10f);
        vehicle.nodes.posX[3] = 0.020f;
        refit(vehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));

        assertEquals(1, manager.contactCount.get());
        pipeline.solveSoftBodyContacts(List.of(vehicle), 0.0005f);
        assertEquals(CollisionPipeline.SOFT_CONTACT_THICKNESS, separationX(vehicle), 1.0e-6f);
    }

    private static SoftBodyVehicle assembledSelfCollisionVehicle(float gap) {
        SoftBodyVehicle vehicle = selfCollisionVehicle(-1, -1);
        setNode(vehicle, 3, gap, 0.25f, 0.25f, true);
        for (int node = 0; node < vehicle.nodes.count; node++) vehicle.nodes.mass[node] = 1.0f;
        vehicle.finalizePhysicsSetup();
        return vehicle;
    }

    private static float separationX(SoftBodyVehicle vehicle) {
        return vehicle.nodes.posX[3]
                - (0.50f * vehicle.nodes.posX[0] + 0.25f * vehicle.nodes.posX[1] + 0.25f * vehicle.nodes.posX[2]);
    }

    @Test
    void unknownMatchingPartIdsRemainConservative() {
        SoftBodyVehicle vehicle = selfCollisionVehicle(-1, -1);
        refit(vehicle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));

        assertEquals(1, vehicle.collisionChunkPairTests);
        assertEquals(1, manager.contactCount.get());
    }

    @Test
    void reportsRegroupableLeafSpanRelativeToSpawnGeometry() {
        SoftBodyVehicle vehicle = triangleVehicleAtOrigin();
        vehicle.nodes.collision[0] = true;
        vehicle.nodes.collision[1] = true;
        vehicle.nodes.collision[2] = true;
        setNode(vehicle, 3, 0.0f, 1.0f, 1.0f, true);
        addTriangle(vehicle, 1, 0, 2, 3);
        refit(vehicle);

        assertEquals(1, vehicle.collisionChunks.regroupableNodeChunkCount());
        assertEquals(1, vehicle.collisionChunks.regroupableMeshletCount());
        assertEquals(0, vehicle.collisionChunks.stretchedNodeChunkCount());
        assertEquals(0, vehicle.collisionChunks.stretchedMeshletCount());
        assertEquals(1.0, vehicle.collisionChunks.maxNodeChunkSpanRatio(), 1.0e-9);
        assertEquals(1.0, vehicle.collisionChunks.maxMeshletSpanRatio(), 1.0e-9);

        vehicle.nodes.posX[1] = 4.0f;
        vehicle.nodes.prevPosX[1] = 4.0f;
        vehicle.collisionChunks.refit(0.0);

        assertEquals(1, vehicle.collisionChunks.stretchedNodeChunkCount());
        assertEquals(1, vehicle.collisionChunks.stretchedMeshletCount());
        assertTrue(vehicle.collisionChunks.maxNodeChunkSpanRatio()
                > CollisionChunkIndex.SPAN_WARNING_RATIO);
        assertTrue(vehicle.collisionChunks.maxMeshletSpanRatio()
                > CollisionChunkIndex.SPAN_WARNING_RATIO);
    }

    @Test
    void previousToCurrentSweepIsRetainedWhenNodeIsAlreadyMovingAway() {
        SoftBodyVehicle triangleVehicle = triangleVehicleAtOrigin();
        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        setNode(nodeVehicle, 0, 1.0f, 0.25f, 0.25f, true);
        nodeVehicle.nodes.prevPosX[0] = -1.0f;
        nodeVehicle.nodes.velX[0] = 10.0f;
        triangleVehicle.collisionChunks.refit(0.1);
        nodeVehicle.collisionChunks.refit(0.1);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();

        new CollisionPipeline(new VoxelSnapshot(), manager)
                .generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));

        assertEquals(1, manager.contactCount.get());
        assertEquals(0, manager.contactNodeId[0]);
    }

    @Test
    void independentlyMovingTriangleVertexExpandsCandidateBounds() {
        SoftBodyVehicle triangleVehicle = triangleVehicleAtOrigin();
        triangleVehicle.nodes.velX[0] = 5.0f;
        SoftBodyVehicle nodeVehicle = new SoftBodyVehicle(null);
        setNode(nodeVehicle, 0, 5.0f, 0.0f, 0.0f, true);
        triangleVehicle.collisionChunks.refit(1.0);
        nodeVehicle.collisionChunks.refit(1.0);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();

        new CollisionPipeline(new VoxelSnapshot(), manager)
                .generateChunkCollisionCandidates(triangleVehicle, List.of(nodeVehicle));

        assertEquals(1, manager.contactCount.get(),
                "a vertex sweep must be retained even when average triangle velocity would miss it");
    }

    @Test
    void topologyFiltersExcludeTriangleVerticesNonSelfNodesAndSuperIslandMembers() {
        SoftBodyVehicle vehicle = triangleVehicleAtOrigin();
        for (int node = 0; node < 6; node++) {
            setNode(vehicle, node, 0.0f, 0.25f, 0.25f, true);
            vehicle.nodes.selfCollision[node] = node != 3;
            vehicle.nodes.partId[node] = 1;
        }
        // Triangle (0, 1, 2) plus node 4 share one cohesive island; node 5 is disconnected.
        addStructuralBeam(vehicle, 0, 1);
        addStructuralBeam(vehicle, 1, 2);
        addStructuralBeam(vehicle, 2, 0);
        addStructuralBeam(vehicle, 0, 4);
        SoftBodyVehicle other = new SoftBodyVehicle(null);
        setNode(other, 0, 0.0f, 0.25f, 0.25f, true);
        refit(vehicle, other);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);

        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle, other));

        assertEquals(2, manager.contactCount.get());
        assertEquals(5, manager.contactNodeId[0]);
        assertTrue(manager.contactNodeVeh[0] == vehicle);
        assertTrue(manager.contactNodeVeh[1] == other);

        // Breaking the link to node 4 wakes its self-collision against triangle (0, 1, 2).
        manager.clearContacts();
        vehicle.breakBeamAt(vehicle.normalBeams, 3);
        vehicle.collisionChunks.refit(0.0);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle, other));
        assertEquals(3, manager.contactCount.get(),
                "breaking the beam connecting node 4 must restore self-collision");
    }

    private static void addStructuralBeam(SoftBodyVehicle vehicle, int a, int b) {
        int idx = vehicle.normalBeams.count++;
        vehicle.normalBeams.node1[idx] = a;
        vehicle.normalBeams.node2[idx] = b;
        vehicle.normalBeams.spring[idx] = 100000.0f;
        vehicle.normalBeams.damp[idx] = 100.0f;
        vehicle.normalBeams.broken[idx] = false;
    }

    private static SoftBodyVehicle triangleVehicleAtOrigin() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        setNode(vehicle, 0, 0.0f, 0.0f, 0.0f, false);
        setNode(vehicle, 1, 0.0f, 1.0f, 0.0f, false);
        setNode(vehicle, 2, 0.0f, 0.0f, 1.0f, false);
        addTriangle(vehicle, 0, 0, 1, 2);
        return vehicle;
    }

    private static SoftBodyVehicle selfCollisionVehicle(int trianglePart, int nodePart) {
        SoftBodyVehicle vehicle = triangleVehicleAtOrigin();
        vehicle.triangles.partId[0] = trianglePart;
        setNode(vehicle, 3, 0.0f, 0.25f, 0.25f, true);
        vehicle.nodes.partId[3] = nodePart;
        vehicle.nodes.selfCollision[3] = true;
        return vehicle;
    }

    private static void refit(SoftBodyVehicle... vehicles) {
        for (SoftBodyVehicle vehicle : vehicles) {
            vehicle.collisionChunks.rebuild();
            vehicle.collisionChunks.refit(0.0);
        }
    }

    private static long refitTimerNanos(CollisionChunkIndex index) {
        return index.refitNodeBoundsNanos + index.refitNodeChunkBoundsNanos
                + index.refitChunkSapNanos + index.refitLocalSapsNanos
                + index.refitTriangleBoundsNanos + index.refitMeshletBoundsNanos
                + index.refitLocalKeyFillNanos + index.refitLocalSortNanos
                + index.refitLocalPrefixNanos;
    }

    private static void setNode(SoftBodyVehicle vehicle, int node, float x, float y, float z, boolean collision) {
        vehicle.nodes.count = Math.max(vehicle.nodes.count, node + 1);
        vehicle.nodes.baseX[node] = vehicle.nodes.posX[node] = vehicle.nodes.prevPosX[node] = x;
        vehicle.nodes.baseY[node] = vehicle.nodes.posY[node] = vehicle.nodes.prevPosY[node] = y;
        vehicle.nodes.baseZ[node] = vehicle.nodes.posZ[node] = vehicle.nodes.prevPosZ[node] = z;
        vehicle.nodes.collision[node] = collision;
    }

    private static void addTriangle(SoftBodyVehicle vehicle, int triangle, int a, int b, int c) {
        vehicle.triangles.count = Math.max(vehicle.triangles.count, triangle + 1);
        vehicle.triangles.node1[triangle] = a;
        vehicle.triangles.node2[triangle] = b;
        vehicle.triangles.node3[triangle] = c;
        vehicle.triangles.partId[triangle] = -1;
        vehicle.triangles.collision[triangle] = true;
    }
}
