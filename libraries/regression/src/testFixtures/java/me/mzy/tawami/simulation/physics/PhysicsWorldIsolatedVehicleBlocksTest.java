package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Verifies that isolated-vehicle block stepping produces bit-for-bit identical
 * simulation state to the global per-substep lock-step path across separated,
 * approaching/colliding, mixed, and non-multiple-of-10 substep workloads.
 */
class PhysicsWorldIsolatedVehicleBlocksTest {

    @Test
    void separatedBodiesMatchGlobalLockStepBitForBit() {
        PhysicsWorld isolatedWorld = createFloorWorld(true);
        PhysicsWorld lockStepWorld = createFloorWorld(false);

        for (int i = 0; i < 3; i++) {
            isolatedWorld.addVehicle(createSyntheticSelfCollidingBody(i * 12.0, 1.0, 0.0, 0.5f * i, 0.0f));
            lockStepWorld.addVehicle(createSyntheticSelfCollidingBody(i * 12.0, 1.0, 0.0, 0.5f * i, 0.0f));
        }

        double[] isolatedTimings = new double[PhysicsWorld.TIMING_COUNT];
        double[] lockStepTimings = new double[PhysicsWorld.TIMING_COUNT];
        isolatedWorld.setDetailedTimingsEnabled(true);
        lockStepWorld.setDetailedTimingsEnabled(true);

        for (int tick = 0; tick < 6; tick++) {
            isolatedWorld.step(0.05, isolatedTimings);
            lockStepWorld.step(0.05, lockStepTimings);
            assertExactCounters(lockStepTimings, isolatedTimings);
            assertEquals(3, isolatedWorld.lastIslandCount(), "separated bodies must stay in 3 islands");
        }

        assertWorldsBitIdentical(lockStepWorld, isolatedWorld);
        assertTrue(isolatedTimings[18] > 0 || isolatedTimings[16] > 0,
                "synthetic bodies must exercise self-collision candidates");
    }

    @Test
    void approachingBodiesTransitionToCoupledCollisionBitForBit() {
        PhysicsWorld isolatedWorld = createFloorWorld(true);
        PhysicsWorld lockStepWorld = createFloorWorld(false);

        // Start separated beyond broadphase overlap, then collide mid-run.
        isolatedWorld.addVehicle(createSyntheticSelfCollidingBody(-2.0, 1.0, 0.0, 8.0f, 0.0f));
        isolatedWorld.addVehicle(createSyntheticSelfCollidingBody(2.0, 1.0, 0.0, -8.0f, 0.0f));
        lockStepWorld.addVehicle(createSyntheticSelfCollidingBody(-2.0, 1.0, 0.0, 8.0f, 0.0f));
        lockStepWorld.addVehicle(createSyntheticSelfCollidingBody(2.0, 1.0, 0.0, -8.0f, 0.0f));

        double[] isolatedTimings = new double[PhysicsWorld.TIMING_COUNT];
        double[] lockStepTimings = new double[PhysicsWorld.TIMING_COUNT];
        long totalResolved = 0L;

        for (int tick = 0; tick < 8; tick++) {
            isolatedWorld.step(0.05, isolatedTimings);
            lockStepWorld.step(0.05, lockStepTimings);
            assertExactCounters(lockStepTimings, isolatedTimings);
            totalResolved += (long) isolatedTimings[18];
        }

        assertWorldsBitIdentical(lockStepWorld, isolatedWorld);
        assertTrue(totalResolved > 0L, "approaching bodies must resolve contacts upon collision");
    }

    @Test
    void mixedIsolatedAndCoupledBodiesMatchBitForBit() {
        PhysicsWorld isolatedWorld = createFloorWorld(true);
        PhysicsWorld lockStepWorld = createFloorWorld(false);

        // Pair 0 & 1 collide; bodies 2 & 3 stay isolated far away.
        double[] xs = {-1.2, 1.2, 20.0, 35.0};
        float[] vxs = {6.0f, -6.0f, 1.0f, -1.0f};
        for (int i = 0; i < xs.length; i++) {
            isolatedWorld.addVehicle(createSyntheticSelfCollidingBody(xs[i], 1.0, 0.0, vxs[i], 0.0f));
            lockStepWorld.addVehicle(createSyntheticSelfCollidingBody(xs[i], 1.0, 0.0, vxs[i], 0.0f));
        }

        double[] isolatedTimings = new double[PhysicsWorld.TIMING_COUNT];
        double[] lockStepTimings = new double[PhysicsWorld.TIMING_COUNT];

        for (int tick = 0; tick < 6; tick++) {
            isolatedWorld.step(0.05, isolatedTimings);
            lockStepWorld.step(0.05, lockStepTimings);
            assertExactCounters(lockStepTimings, isolatedTimings);
        }

        assertWorldsBitIdentical(lockStepWorld, isolatedWorld);
    }

    @Test
    void detachedPartInflatingVehicleAabbDoesNotCoupleUnrelatedVehicle() {
        PhysicsWorld isolatedWorld = createFloorWorld(true);
        PhysicsWorld lockStepWorld = createFloorWorld(false);

        // Vehicle A has its body at x=0 and a detached part at x=50, inflating its
        // vehicle-wide AABB across Vehicle B at x=25 without any chunk overlap.
        SoftBodyVehicle isolatedA = createBodyWithDetachedPartAt(0.0, 1.0, 0.0, 50.0f);
        SoftBodyVehicle isolatedB = createSyntheticSelfCollidingBody(25.0, 1.0, 0.0, 0.0f, 0.0f);
        isolatedWorld.addVehicle(isolatedA);
        isolatedWorld.addVehicle(isolatedB);

        lockStepWorld.addVehicle(createBodyWithDetachedPartAt(0.0, 1.0, 0.0, 50.0f));
        lockStepWorld.addVehicle(createSyntheticSelfCollidingBody(25.0, 1.0, 0.0, 0.0f, 0.0f));

        double[] isolatedTimings = new double[PhysicsWorld.TIMING_COUNT];
        double[] lockStepTimings = new double[PhysicsWorld.TIMING_COUNT];
        for (int tick = 0; tick < 6; tick++) {
            isolatedWorld.step(0.05, isolatedTimings);
            lockStepWorld.step(0.05, lockStepTimings);
            assertExactCounters(lockStepTimings, isolatedTimings);
            assertEquals(2, isolatedWorld.lastIslandCount(),
                    "detached part inflating vehicle AABB must not couple unrelated vehicle");
        }

        assertTrue(isolatedA.collisionChunks.meshletsOverlapVehicleNodes(isolatedB.collisionChunks),
                "coarse vehicle AABB should overlap to exercise chunk-exact filtering");
        assertTrue(!isolatedA.collisionChunks.hasAnyChunkOverlap(isolatedB.collisionChunks),
                "chunk-exact overlap check must reject inflated vehicle AABB");
        assertWorldsBitIdentical(lockStepWorld, isolatedWorld);
    }

    @Test
    void twoSeparateCrashPairsFormTwoIndependentIslandsBitForBit() {
        PhysicsWorld isolatedWorld = createFloorWorld(true);
        PhysicsWorld lockStepWorld = createFloorWorld(false);

        double[] xs = {-0.45, 0.45, 29.55, 30.45};
        float[] vxs = {6.0f, -6.0f, 6.0f, -6.0f};
        for (int i = 0; i < xs.length; i++) {
            isolatedWorld.addVehicle(createSyntheticSelfCollidingBody(xs[i], 1.0, 0.0, vxs[i], 0.0f));
            lockStepWorld.addVehicle(createSyntheticSelfCollidingBody(xs[i], 1.0, 0.0, vxs[i], 0.0f));
        }

        double[] isolatedTimings = new double[PhysicsWorld.TIMING_COUNT];
        double[] lockStepTimings = new double[PhysicsWorld.TIMING_COUNT];
        boolean observedTwoIslands = false;
        for (int tick = 0; tick < 6; tick++) {
            isolatedWorld.step(0.05, isolatedTimings);
            lockStepWorld.step(0.05, lockStepTimings);
            assertExactCounters(lockStepTimings, isolatedTimings);
            if (isolatedWorld.lastIslandCount() == 2) observedTwoIslands = true;
        }

        assertTrue(observedTwoIslands, "two distant crash pairs must form two independent islands");
        assertWorldsBitIdentical(lockStepWorld, isolatedWorld);
    }

    @Test
    void nonMultipleOfTenSubStepsMatchGlobalLockStep() {
        PhysicsWorld isolatedWorld = createFloorWorld(true);
        PhysicsWorld lockStepWorld = createFloorWorld(false);

        for (int i = 0; i < 2; i++) {
            isolatedWorld.addVehicle(createSyntheticSelfCollidingBody(i * 15.0, 1.0, 0.0, 0.0f, 0.0f));
            lockStepWorld.addVehicle(createSyntheticSelfCollidingBody(i * 15.0, 1.0, 0.0, 0.0f, 0.0f));
        }

        double[] isolatedTimings = new double[PhysicsWorld.TIMING_COUNT];
        double[] lockStepTimings = new double[PhysicsWorld.TIMING_COUNT];
        // 0.0125 s * 2000 Hz = 25 substeps (not a multiple of broadphaseRate = 10).
        for (int tick = 0; tick < 4; tick++) {
            isolatedWorld.step(0.0125, isolatedTimings);
            lockStepWorld.step(0.0125, lockStepTimings);
            assertExactCounters(lockStepTimings, isolatedTimings);
        }

        assertWorldsBitIdentical(lockStepWorld, isolatedWorld);
    }

    private static PhysicsWorld createFloorWorld(boolean isolatedBlocksEnabled) {
        PhysicsStepHost floorHost = new PhysicsStepHost() {
            @Override
            public void capture(List<SoftBodyVehicle> activeVehicles, VoxelSnapshot voxelSnapshot, double dt) {
                for (SoftBodyVehicle v : activeVehicles) {
                    int cx = (int) Math.floor(v.entityX);
                    int cz = (int) Math.floor(v.entityZ);
                    for (int x = cx - 4; x <= cx + 4; x++) {
                        for (int z = cz - 4; z <= cz + 4; z++) {
                            voxelSnapshot.cacheBlock(
                                    VoxelSnapshot.asLong(x, 0, z), VoxelSnapshot.TYPE_FULL, null);
                        }
                    }
                }
            }

            @Override
            public void publish(List<SoftBodyVehicle> activeVehicles) {
            }
        };
        PhysicsWorld world = new PhysicsWorld(floorHost);
        world.isolatedVehicleBlocksEnabled = isolatedBlocksEnabled;
        return world;
    }

    /**
     * Builds a synthetic two-part soft body: a stiff base triangle (part 0) and
     * a falling node above it (part 1) so self-collision, internal springs, and
     * ground contact are all exercised without any real vehicle data.
     */
    private static SoftBodyVehicle createSyntheticSelfCollidingBody(
            double entityX, double entityY, double entityZ, float vx, float vz) {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        v.entityX = entityX;
        v.entityY = entityY;
        v.entityZ = entityZ;

        NodeContainer n = v.nodes;
        n.count = 5;
        // Part 0: base triangle
        setNode(n, 0, -0.5f, 0.2f, -0.5f, vx, 0.0f, vz, 10.0f, 0);
        setNode(n, 1, 0.5f, 0.2f, -0.5f, vx, 0.0f, vz, 10.0f, 0);
        setNode(n, 2, 0.0f, 0.2f, 0.6f, vx, 0.0f, vz, 10.0f, 0);
        setNode(n, 3, 0.0f, 0.9f, 0.0f, vx, 0.0f, vz, 10.0f, 0);
        // Part 1: separate node above base triangle to trigger self-collision
        setNode(n, 4, 0.0f, 0.35f, 0.0f, vx, -2.5f, vz, 5.0f, 1);

        BeamContainer b = v.normalBeams;
        int[][] edges = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}};
        b.count = edges.length;
        for (int i = 0; i < edges.length; i++) {
            int a = edges[i][0];
            int c = edges[i][1];
            float dx = n.posX[c] - n.posX[a];
            float dy = n.posY[c] - n.posY[a];
            float dz = n.posZ[c] - n.posZ[a];
            float len = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            b.node1[i] = a;
            b.node2[i] = c;
            b.restLength[i] = len;
            b.actuationRatio[i] = 1.0f;
            b.spring[i] = 25000.0f;
            b.damp[i] = 250.0f;
            b.baseDeform[i] = b.deform[i] = 100000.0f;
            b.maxDeform[i] = 100000.0f;
            b.strength[i] = 1_000_000.0f;
            b.wheelId[i] = -1;
        }

        TriangleContainer t = v.triangles;
        t.count = 1;
        t.node1[0] = 0;
        t.node2[0] = 1;
        t.node3[0] = 2;
        t.collision[0] = true;
        t.broken[0] = false;

        return v;
    }

    private static SoftBodyVehicle createBodyWithDetachedPartAt(
            double entityX, double entityY, double entityZ, float detachedOffsetX) {
        SoftBodyVehicle v = createSyntheticSelfCollidingBody(entityX, entityY, entityZ, 0.0f, 0.0f);
        NodeContainer n = v.nodes;
        int base = n.count;
        n.count = base + 3;
        setNode(n, base, detachedOffsetX - 0.3f, 0.25f, -0.3f, 0.0f, 0.0f, 0.0f, 5.0f, 2);
        setNode(n, base + 1, detachedOffsetX + 0.3f, 0.25f, -0.3f, 0.0f, 0.0f, 0.0f, 5.0f, 2);
        setNode(n, base + 2, detachedOffsetX, 0.25f, 0.3f, 0.0f, 0.0f, 0.0f, 5.0f, 2);

        BeamContainer b = v.normalBeams;
        int[][] edges = {{base, base + 1}, {base + 1, base + 2}, {base + 2, base}};
        for (int[] edge : edges) {
            int i = b.count++;
            int a = edge[0], c = edge[1];
            float dx = n.posX[c] - n.posX[a];
            float dy = n.posY[c] - n.posY[a];
            float dz = n.posZ[c] - n.posZ[a];
            b.node1[i] = a;
            b.node2[i] = c;
            b.restLength[i] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            b.actuationRatio[i] = 1.0f;
            b.spring[i] = 25000.0f;
            b.damp[i] = 250.0f;
            b.baseDeform[i] = b.deform[i] = 100000.0f;
            b.maxDeform[i] = 100000.0f;
            b.strength[i] = 1_000_000.0f;
            b.wheelId[i] = -1;
        }

        TriangleContainer t = v.triangles;
        int ti = t.count++;
        t.node1[ti] = base;
        t.node2[ti] = base + 1;
        t.node3[ti] = base + 2;
        t.collision[ti] = true;
        t.broken[ti] = false;
        return v;
    }

    private static void setNode(NodeContainer n, int id,
                                float x, float y, float z,
                                float vx, float vy, float vz,
                                float mass, int partId) {
        n.posX[id] = n.prevPosX[id] = x;
        n.posY[id] = n.prevPosY[id] = y;
        n.posZ[id] = n.prevPosZ[id] = z;
        n.velX[id] = vx;
        n.velY[id] = vy;
        n.velZ[id] = vz;
        n.mass[id] = mass;
        n.collision[id] = true;
        n.selfCollision[id] = true;
        n.friction[id] = 0.8f;
        n.slidingFriction[id] = 0.7f;
        n.partId[id] = partId;
        n.wheelId[id] = -1;
    }

    private static void assertExactCounters(double[] expected, double[] actual) {
        assertEquals(expected[13], actual[13], "sapHits");
        assertEquals(expected[14], actual[14], "candidatesStored");
        assertEquals(expected[15], actual[15], "candidatesDropped");
        assertEquals(expected[16], actual[16], "narrowChecks");
        assertEquals(expected[17], actual[17], "narrowAabbPassed");
        assertEquals(expected[18], actual[18], "narrowResolved");
        assertEquals(expected[37], actual[37], "narrowCertificateSkipped");
    }

    private static void assertWorldsBitIdentical(PhysicsWorld expected, PhysicsWorld actual) {
        assertEquals(expected.vehicles.size(), actual.vehicles.size());
        for (int i = 0; i < expected.vehicles.size(); i++) {
            NodeContainer en = expected.vehicles.get(i).nodes;
            NodeContainer an = actual.vehicles.get(i).nodes;
            assertEquals(en.count, an.count);
            assertArrayEquals(en.posX, an.posX, "vehicle " + i + " posX");
            assertArrayEquals(en.posY, an.posY, "vehicle " + i + " posY");
            assertArrayEquals(en.posZ, an.posZ, "vehicle " + i + " posZ");
            assertArrayEquals(en.velX, an.velX, "vehicle " + i + " velX");
            assertArrayEquals(en.velY, an.velY, "vehicle " + i + " velY");
            assertArrayEquals(en.velZ, an.velZ, "vehicle " + i + " velZ");
        }
    }
}
