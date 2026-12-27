package me.mzy.tawami.simulation.physics;

import java.util.List;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class SelfCollisionIslandIndexTest {

    @Test
    void terrainSeparatesBrokenSamePartAndPreservesRefitNotification() {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        setNode(v, 0, 0, 0, 0, 7);
        setNode(v, 1, 1, 0, 0, 7);
        int bridge = addBeam(v, 0, 1, null);
        v.selfCollisionIslands.rebuildNow();
        v.breakBeamAt(v.normalBeams, bridge);
        v.nodes.posX[1] = 8;
        var columns = new java.util.HashSet<Integer>();
        v.scanVoxelSnapshot(0.05, (x, y, z) -> columns.add(x));
        assertTrue(columns.containsAll(List.of(0, 8)));
        assertFalse(columns.contains(4));
        v.scanVoxelSnapshot(0.05, (x, y, z) -> columns.add(x));
        assertEquals(SelfCollisionIslandIndex.Change.ATOMIC_REBUILT, v.selfCollisionIslands.refreshIfDirty());
        assertEquals(SelfCollisionIslandIndex.Change.UNCHANGED, v.selfCollisionIslands.refreshIfDirty());
    }

    @Test
    void oversizedIslandKeepsCurrentAndPredictedTerrainWithoutScanningEmptyGap() {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        setNode(v, 0, 0, 0, 0, 0);
        setNode(v, 1, 100, 0, 0, 0);
        addBeam(v, 0, 1, null);
        v.nodes.velY[1] = -320;
        var cells = new java.util.HashSet<String>();
        v.scanVoxelSnapshot(0.05, (x, y, z) -> cells.add(x + "," + y));
        assertTrue(cells.contains("0,0"));
        for (int y = -17; y <= 1; y++) assertTrue(cells.contains("100," + y));
        assertFalse(cells.contains("50,0"));
    }

    @Test
    void loosePropInsideSamePartCollidesWithBinFloor() {
        SoftBodyVehicle vehicle = twoPlatesVehicle(1, 1);
        vehicle.selfCollisionIslands.rebuildNow();
        vehicle.collisionChunks.rebuild();
        vehicle.collisionChunks.refit(0.0);

        assertEquals(2, vehicle.selfCollisionIslands.atomicIslandCount());
        assertEquals(2, vehicle.selfCollisionIslands.superIslandCount());

        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));
        assertTrue(manager.contactCount.get() > 0, "disconnected same-part bodies must self-collide");
    }

    @Test
    void twoCollinearHingePointsKeepIslandsSeparate() {
        SoftBodyVehicle vehicle = twoPlatesVehicle(1, 2);
        // Two hinge beams along the X-axis (collinear anchors)
        addBeam(vehicle, 0, 3, "hinge");
        addBeam(vehicle, 1, 4, "hinge");
        vehicle.selfCollisionIslands.rebuildNow();

        assertEquals(2, vehicle.selfCollisionIslands.atomicIslandCount());
        assertEquals(2, vehicle.selfCollisionIslands.superIslandCount());
        assertFalse(vehicle.excludesSelfContact(3, 0, 1, 2));
    }

    @Test
    void threeNonCollinearMountPointsMergeIntoOneSuperIslandAndSplitOnBreakWithoutMeshletRebuild() {
        SoftBodyVehicle vehicle = twoPlatesVehicle(1, 2);
        int b0 = addBeam(vehicle, 0, 3, "mount");
        addBeam(vehicle, 1, 4, "mount");
        addBeam(vehicle, 2, 5, "mount");

        vehicle.selfCollisionIslands.rebuildNow();
        vehicle.collisionChunks.rebuild();
        vehicle.collisionChunks.refit(0.0);

        assertEquals(2, vehicle.selfCollisionIslands.atomicIslandCount());
        assertEquals(1, vehicle.selfCollisionIslands.superIslandCount());
        assertTrue(vehicle.excludesSelfContact(3, 0, 1, 2));

        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));
        assertEquals(0, vehicle.collisionChunkPairTests);
        assertEquals(0, manager.contactCount.get());

        // Plastic deformation (rest-length change without breaking) must NOT split the super-island.
        vehicle.normalBeams.restLength[b0] *= 0.85f;
        assertEquals(SelfCollisionIslandIndex.Change.UNCHANGED, vehicle.selfCollisionIslands.refreshIfDirty());
        assertEquals(1, vehicle.selfCollisionIslands.superIslandCount());

        // Breaking 1 mount beam leaves only 2 collinear anchors -> SUPER_ONLY split (no atomic/meshlet rebuild).
        vehicle.breakBeamAt(vehicle.normalBeams, b0);
        assertEquals(SelfCollisionIslandIndex.Change.SUPER_ONLY, vehicle.selfCollisionIslands.refreshIfDirty());
        assertEquals(2, vehicle.selfCollisionIslands.superIslandCount());

        // Re-tag chunks via refit and verify self-collision immediately wakes up.
        vehicle.selfCollisionIslands.markAllDirty(); // force refit to observe tag update after manual refresh above
        vehicle.collisionChunks.refit(0.0);
        manager.clearContacts();
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));
        assertTrue(manager.contactCount.get() > 0, "breaking 3rd non-collinear mount must restore self-collision");
    }

    @Test
    void latchedDoorMergesSuperIslandAndUnlatchingWakesSelfCollision() {
        SoftBodyVehicle vehicle = twoPlatesVehicle(1, 2);
        // 2 collinear hinge beams + 1 coupler at the 3rd non-collinear corner (2 <-> 5)
        addBeam(vehicle, 0, 3, "hinge");
        addBeam(vehicle, 1, 4, "hinge");
        PhysicsSpecs.CouplerSpec latchSpec = new PhysicsSpecs.CouplerSpec(
                "n2", "n5", 10000.0f, 0.2f, 0.05f, 5.0f, "door_latch");
        vehicle.couplers.add(latchSpec, 2, 5, "door");

        // Before attaching (LATCHING state), coupler does not rigidly lock the super-island.
        vehicle.collisionChunks.rebuild();
        vehicle.collisionChunks.refit(0.0);
        assertEquals(2, vehicle.selfCollisionIslands.superIslandCount());

        // Attach the coupler -> now 2 hinge points + 1 attached coupler = 3 non-collinear anchors.
        vehicle.couplers.solveVelocityConstraints(vehicle.nodes, 0.0005f);
        assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[0]);
        vehicle.collisionChunks.refit(0.0);
        assertEquals(1, vehicle.selfCollisionIslands.superIslandCount());
        assertTrue(vehicle.excludesSelfContact(4, 0, 1, 2));

        // Release the latch -> drops back to 2 collinear hinge points -> self-collision wakes up.
        assertTrue(vehicle.couplers.toggleLatchGroup("door"));
        vehicle.collisionChunks.refit(0.0);
        assertEquals(2, vehicle.selfCollisionIslands.superIslandCount());
        assertFalse(vehicle.excludesSelfContact(4, 0, 1, 2));
    }

    @Test
    void tearingSingleAtomicIslandInHalfTriggersAtomicRebuildAndSelfCollision() {
        SoftBodyVehicle vehicle = twoPlatesVehicle(1, 1);
        // Bridge the two plates inside the same part with a single non-breakGroup beam (0 <-> 3).
        int bridge = addBeam(vehicle, 0, 3, null);
        vehicle.collisionChunks.rebuild();
        vehicle.collisionChunks.refit(0.0);
        assertEquals(1, vehicle.selfCollisionIslands.atomicIslandCount());
        assertEquals(1, vehicle.selfCollisionIslands.superIslandCount());

        // Break the bridge beam -> atomic island tears into 2 pieces.
        vehicle.breakBeamAt(vehicle.normalBeams, bridge);
        vehicle.collisionChunks.refit(0.0);
        assertEquals(2, vehicle.selfCollisionIslands.atomicIslandCount());
        assertEquals(2, vehicle.selfCollisionIslands.superIslandCount());

        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
        pipeline.generateChunkCollisionCandidates(vehicle, List.of(vehicle));
        assertTrue(manager.contactCount.get() > 0, "torn halves of an atomic island must self-collide");
    }

    /** Two parallel triangular plates (0,1,2) at z=0 and (3,4,5) at z=0.015. */
    private static SoftBodyVehicle twoPlatesVehicle(int partA, int partB) {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        setNode(v, 0, 0.0f, 0.0f, 0.0f, partA);
        setNode(v, 1, 1.0f, 0.0f, 0.0f, partA);
        setNode(v, 2, 0.0f, 1.0f, 0.0f, partA);
        setNode(v, 3, 0.0f, 0.0f, 0.015f, partB);
        setNode(v, 4, 1.0f, 0.0f, 0.015f, partB);
        setNode(v, 5, 0.0f, 1.0f, 0.015f, partB);

        // Internal cohesive triangles for plate A and plate B
        addBeam(v, 0, 1, null);
        addBeam(v, 1, 2, null);
        addBeam(v, 2, 0, null);
        addBeam(v, 3, 4, null);
        addBeam(v, 4, 5, null);
        addBeam(v, 5, 3, null);

        addTriangle(v, 0, 0, 1, 2, partA);
        addTriangle(v, 1, 3, 4, 5, partB);
        return v;
    }

    private static void setNode(SoftBodyVehicle v, int idx, float x, float y, float z, int partId) {
        v.nodes.count = Math.max(v.nodes.count, idx + 1);
        v.nodes.baseX[idx] = v.nodes.posX[idx] = v.nodes.prevPosX[idx] = x;
        v.nodes.baseY[idx] = v.nodes.posY[idx] = v.nodes.prevPosY[idx] = y;
        v.nodes.baseZ[idx] = v.nodes.posZ[idx] = v.nodes.prevPosZ[idx] = z;
        v.nodes.mass[idx] = 1.0f;
        v.nodes.collision[idx] = true;
        v.nodes.selfCollision[idx] = true;
        v.nodes.partId[idx] = partId;
    }

    private static int addBeam(SoftBodyVehicle v, int a, int b, String breakGroup) {
        int idx = v.normalBeams.count++;
        v.normalBeams.node1[idx] = a;
        v.normalBeams.node2[idx] = b;
        v.normalBeams.spring[idx] = 100000.0f;
        v.normalBeams.damp[idx] = 100.0f;
        v.normalBeams.restLength[idx] = 1.0f;
        v.normalBeams.broken[idx] = false;
        if (breakGroup != null) {
            v.normalBeams.assignedBreakGroups[idx] = List.of(breakGroup);
        }
        return idx;
    }

    private static void addTriangle(SoftBodyVehicle v, int idx, int a, int b, int c, int partId) {
        v.triangles.count = Math.max(v.triangles.count, idx + 1);
        v.triangles.node1[idx] = a;
        v.triangles.node2[idx] = b;
        v.triangles.node3[idx] = c;
        v.triangles.partId[idx] = partId;
        v.triangles.collision[idx] = true;
    }
}
