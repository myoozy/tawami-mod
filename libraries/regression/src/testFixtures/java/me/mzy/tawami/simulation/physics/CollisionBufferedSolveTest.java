package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CollisionBufferedSolveTest {
    @Test
    @org.junit.jupiter.api.parallel.ResourceLock(org.junit.jupiter.api.parallel.Resources.SYSTEM_PROPERTIES)
    void velocityLimitIsOptInAndRejectsUnsupportedModes() {
        String key = "tawami.contactVelocityLimit";
        String solver = "tawami.collisionSolver";
        String delayed = "tawami.delayedContacts";
        String[] keys = {key, solver, delayed};
        String[] saved = {System.getProperty(key), System.getProperty(solver), System.getProperty(delayed)};
        try {
            for (String name : keys) System.clearProperty(name);
            assertTrue(new PhysicsWorld().collisionPipeline.bufferedVelocityHook == null);
            System.setProperty(key, "true");
            assertTrue(new PhysicsWorld().collisionPipeline.bufferedVelocityHook instanceof ContactVelocityLimiter);
            System.setProperty(solver, "baseline");
            org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class, PhysicsWorld::new);
            System.setProperty(solver, "serial");
            System.setProperty(delayed, "true");
            org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class, PhysicsWorld::new);
        } finally {
            for (int i = 0; i < keys.length; i++) {
                if (saved[i] == null) System.clearProperty(keys[i]);
                else System.setProperty(keys[i], saved[i]);
            }
        }
    }

    @Test
    void velocityLimitPreservesCombinedMomentumAndAllPositionCorrections() {
        ContactVelocityLimiter limit = new ContactVelocityLimiter();
        SolveResult unmodified = null;
        for (int pass = 0; pass < 3; pass++) {
            SoftBodyVehicle point = pointAt(.25f,.25f,.01f);
            SoftBodyVehicle triangle = unitTriangle();
            point.nodes.velZ[0] = -12;
            SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
            for (int i = 0; i < 5; i++) manager.addContact(point,0,triangle,0,1,2);
            Fixture fixture = new Fixture(List.of(point,triangle), manager);
            CollisionPipeline pipeline = fixture.pipeline(CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
            if (pass > 0) pipeline.bufferedVelocityHook = limit;
            long stats = pipeline.solveSoftBodyContacts(fixture.vehicles,.0005f);
            SolveResult observed = fixture.result(stats);
            double momentum = 0, twiceEnergy = 0;
            for (float v : observed.velZ) {
                momentum += v;
                twiceEnergy += v*v;
            }
            assertEquals(-12,momentum,1e-4);
            if (pass == 0) {
                unmodified = observed;
                assertTrue(twiceEnergy > 144);
            } else {
                assertEquals(pass,limit.adjustedGroups);
                assertTrue(twiceEnergy < 144);
                assertArrayEquals(unmodified.posX, observed.posX, 0, "position X");
                assertArrayEquals(unmodified.posY, observed.posY, 0, "position Y");
                assertArrayEquals(unmodified.posZ, observed.posZ, 0, "position Z");
            }
        }
    }

    private static final CollisionPipeline.SoftContactMode[] MODES =
            CollisionPipeline.SoftContactMode.values();

    @Test
    void interVehicleObservationReportsOnlyActualResponsesWithoutChangingSolve() {
        List<SolveResult> results = new ArrayList<>();
        for (boolean observe : new boolean[]{false, true}) {
            SoftBodyVehicle point = pointAt(.25f, .25f, .01f);
            SoftBodyVehicle triangle = unitTriangle();
            SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
            manager.addContact(point, 0, triangle, 0, 1, 2);
            Fixture fixture = new Fixture(List.of(point, triangle), manager);
            fixture.prepare(CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
            CollisionPipeline pipeline = fixture.pipeline(CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
            pipeline.observeInterVehicleResponses(observe);
            long stats = pipeline.solveSoftBodyContacts(fixture.vehicles, .0005f);
            results.add(fixture.result(stats));
            assertEquals(observe ? 1 : 0, pipeline.observedInterVehicleResponses());
            assertTrue(!pipeline.observedParallelDetection());
            manager.clearContacts();
            pipeline.solveSoftBodyContacts(fixture.vehicles, .0005f);
            assertEquals(0, pipeline.observedInterVehicleResponses());
        }
        assertAllModesMatch(results);
    }

    @Test
    void interVehicleObservationIgnoresSelfAndUnresolvedCandidatesAndReportsParallelPath() {
        SoftBodyVehicle triangle = unitTriangle();
        triangle.nodes.count = 4;
        setNode(triangle, 3, .25f, .25f, .01f, 1f);
        SoftBodyVehicle distant = pointAt(2f, 2f, .1f);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(triangle, 3, triangle, 0, 1, 2);
        manager.addContact(distant, 0, triangle, 0, 1, 2);
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager,
                CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
        pipeline.observeInterVehicleResponses(true);
        pipeline.solveSoftBodyContacts(List.of(triangle, distant), .0005f);
        assertEquals(0, pipeline.observedInterVehicleResponses());
        assertTrue(!pipeline.observedParallelDetection());
        manager.clearContacts();
        for (int i = 0; i < 2048; i++) manager.addContact(distant, 0, triangle, 0, 1, 2);
        pipeline.solveSoftBodyContacts(List.of(triangle, distant), .0005f);
        assertEquals(0, pipeline.observedInterVehicleResponses());
        assertTrue(pipeline.observedParallelDetection());
    }

    @Test
    void defaultUsesBuffered512AndExplicitBaselineStillUsesColoring() {
        String previous = System.getProperty("tawami.collisionSolver");
        try {
            System.clearProperty("tawami.collisionSolver");
            assertEquals(CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512,
                    CollisionPipeline.SoftContactMode.configured());
            CollisionPipeline defaultPipeline = new CollisionPipeline(new VoxelSnapshot(), new SoftBodyCollisionManager());
            assertTrue(!defaultPipeline.requiresContactColoring());
            assertEquals(0L, defaultPipeline.solveSoftBodyContacts(List.of(), 0.0005f));

            System.setProperty("tawami.collisionSolver", "baseline");
            CollisionPipeline baseline = new CollisionPipeline(new VoxelSnapshot(), new SoftBodyCollisionManager());
            assertTrue(baseline.requiresContactColoring(), "explicit rollback must retain the colored solver");
        } finally {
            if (previous == null) System.clearProperty("tawami.collisionSolver");
            else System.setProperty("tawami.collisionSolver", previous);
        }
    }

    @Test
    void denseSharedNodeAndOverflowContactsMatchColoredSolve() {
        List<SolveResult> results = new ArrayList<>();
        for (CollisionPipeline.SoftContactMode mode : MODES) {
            Fixture fixture = sharedNodeFixture(64);
            fixture.prepare(mode);
            long stats = fixture.pipeline(mode).solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            results.add(fixture.result(stats));
        }

        assertAllModesMatch(results);
        assertEquals(64, results.get(0).contactSides.length);
        assertTrue(results.get(0).contactSides[SoftBodyCollisionManager.OVERFLOW_BATCH_INDEX + 1] != 0,
                "contacts beyond the color budget must still be resolved");
    }

    @Test
    void bufferedParallelThresholdHandlesMoreThan2048Candidates() {
        List<SolveResult> results = new ArrayList<>();
        for (CollisionPipeline.SoftContactMode mode : MODES) {
            Fixture fixture = sharedNodeFixture(2_100);
            fixture.prepare(mode);
            long stats = fixture.pipeline(mode).solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            results.add(fixture.result(stats));
        }

        assertAllModesMatch(results);
        assertEquals(2_100, results.get(0).contactSides.length);
        assertTrue(results.get(0).narrowStats != 0L);
    }

    @Test
    void mixedConflictGraphAndTangentialFrictionMatchColoredSolve() {
        List<SolveResult> results = new ArrayList<>();
        for (CollisionPipeline.SoftContactMode mode : MODES) {
            Fixture fixture = mixedConflictFixture();
            fixture.prepare(mode);
            if (mode == CollisionPipeline.SoftContactMode.COLORED) {
                assertEquals(2, fixture.manager.activeBatchCount);
                assertEquals(0, fixture.manager.batches[0][0]);
                assertEquals(2, fixture.manager.batches[0][1]);
                assertEquals(1, fixture.manager.batches[1][0]);
            }
            long stats = fixture.pipeline(mode).solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            results.add(fixture.result(stats));
        }

        // The colored scheduler visits contacts in color order (0, 2, 1 for
        // this conflict path), while buffered modes accumulate in contact order.
        // A few float additions can therefore differ at this roughly metre scale.
        assertAllModesMatch(results, 2.0e-5f);
        assertTrue(Math.abs(results.get(0).velX[0]) > 0.0f || Math.abs(results.get(0).velY[0]) > 0.0f,
                "the fixture must exercise tangential friction response");
    }

    @Test
    void sweptCrossingMatchesAcrossAllSolveModes() {
        List<SolveResult> results = new ArrayList<>();
        for (CollisionPipeline.SoftContactMode mode : MODES) {
            SoftBodyVehicle point = pointAt(0.25f, 0.25f, -1.0f);
            point.nodes.prevPosZ[0] = 1.0f;
            SoftBodyVehicle triangle = unitTriangle();
            SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
            manager.addContact(point, 0, triangle, 0, 1, 2);
            Fixture fixture = new Fixture(List.of(point, triangle), manager);
            fixture.prepare(mode);
            long stats = fixture.pipeline(mode).solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            results.add(fixture.result(stats));
            assertEquals(1, manager.sweptResolvedCount.get());
        }

        assertAllModesMatch(results);
        assertTrue(results.get(0).posZ[0] > -1.0f);
    }

    @Test
    void clearedAndRebuiltContactsDoNotReuseBufferedOutputsOrSides() {
        for (CollisionPipeline.SoftContactMode mode : MODES) {
            SoftBodyVehicle point = pointAt(0.25f, 0.25f, 0.01f);
            SoftBodyVehicle triangle = unitTriangle();
            SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
            manager.addContact(point, 0, triangle, 0, 1, 2);
            Fixture fixture = new Fixture(List.of(point, triangle), manager);
            fixture.prepare(mode);
            CollisionPipeline pipeline = fixture.pipeline(mode);
            pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertTrue(manager.contactSide(0) != 0);

            // Clearing the contact list must also make the next solve a no-op,
            // even though the pipeline's reusable result slots were populated.
            manager.clearContacts();
            fixture.prepare(mode);
            float x = point.nodes.posX[0], y = point.nodes.posY[0], z = point.nodes.posZ[0];
            float vx = point.nodes.velX[0], vy = point.nodes.velY[0], vz = point.nodes.velZ[0];
            long emptyStats = pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertEquals(0L, emptyStats);
            assertEquals(x, point.nodes.posX[0]);
            assertEquals(y, point.nodes.posY[0]);
            assertEquals(z, point.nodes.posZ[0]);
            assertEquals(vx, point.nodes.velX[0]);
            assertEquals(vy, point.nodes.velY[0]);
            assertEquals(vz, point.nodes.velZ[0]);

            // Rebuild with the point outside the triangle. Old per-contact
            // output and the old side must not affect the new list entry.
            manager.addContact(point, 0, triangle, 0, 1, 2);
            point.nodes.posX[0] = point.nodes.prevPosX[0] = 2.0f;
            point.nodes.posZ[0] = point.nodes.prevPosZ[0] = 0.2f;
            fixture.prepare(mode);
            float beforeX = point.nodes.posX[0], beforeZ = point.nodes.posZ[0];
            pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertEquals(0.0f, manager.contactSide(0));
            assertEquals(beforeX, point.nodes.posX[0]);
            assertEquals(beforeZ, point.nodes.posZ[0]);

            // Re-enter contact, confirm a live side, then repair the vehicle.
            point.nodes.posX[0] = point.nodes.prevPosX[0] = 0.25f;
            point.nodes.posY[0] = point.nodes.prevPosY[0] = 0.25f;
            point.nodes.posZ[0] = point.nodes.prevPosZ[0] = 0.01f;
            pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertTrue(manager.contactSide(0) != 0);
            point.reset();
            assertEquals(0.0f, manager.contactSide(0));
        }
    }

    @Test
    void sameContactOverwritesResultsAcrossHitSeparationCertificateAndLaterHit() {
        for (CollisionPipeline.SoftContactMode mode : MODES) {
            SoftBodyVehicle point = pointAt(0.25f, 0.25f, 0.01f);
            SoftBodyVehicle triangle = unitTriangle();
            SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
            manager.addContact(point, 0, triangle, 0, 1, 2);
            Fixture fixture = new Fixture(List.of(point, triangle), manager);
            fixture.prepare(mode);
            CollisionPipeline pipeline = fixture.pipeline(mode);

            long hitStats = pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertTrue(manager.contactSide(0) != 0);
            assertTrue((hitStats & CollisionPipeline.NARROW_STAT_MASK) > 0L,
                    "first hit should pass the narrow phase");

            point.nodes.posX[0] = point.nodes.prevPosX[0] = 2.0f;
            point.nodes.posZ[0] = point.nodes.prevPosZ[0] = 0.2f;
            long separatedStats = pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertEquals(0.0f, manager.contactSide(0));
            assertEquals(0L, separatedStats & CollisionPipeline.NARROW_STAT_MASK,
                    "separated point should fail the current AABB");

            long certificateStats = pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertTrue(certificateStats >>> (CollisionPipeline.NARROW_STAT_BITS * 2) > 0L,
                    "unchanged separated geometry should use its separation certificate");

            // Moving back inside the triangle invalidates the certificate and
            // requires a fresh narrow-phase hit from the same contact slot.
            point.nodes.posX[0] = point.nodes.prevPosX[0] = 0.25f;
            point.nodes.posZ[0] = point.nodes.prevPosZ[0] = 0.01f;
            long laterHitStats = pipeline.solveSoftBodyContacts(fixture.vehicles, 0.0005f);
            assertTrue((laterHitStats & CollisionPipeline.NARROW_STAT_MASK) > 0L);
            assertEquals(0L, laterHitStats >>> (CollisionPipeline.NARROW_STAT_BITS * 2),
                    "movement back into contact must invalidate the old certificate");
            assertTrue(manager.contactSide(0) != 0);
            assertTrue(point.nodes.posZ[0] > 0.01f,
                    "a later hit must produce fresh positional output");
        }
    }

    private static Fixture sharedNodeFixture(int contactCount) {
        SoftBodyVehicle point = pointAt(0.25f, 0.25f, 0.01f);
        point.nodes.velZ[0] = -0.75f;
        SoftBodyVehicle triangle = unitTriangle();
        triangle.nodes.mass[0] = 3.0f;
        triangle.nodes.mass[1] = 4.0f;
        triangle.nodes.mass[2] = 5.0f;
        triangle.nodes.velZ[1] = 0.1f;
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        for (int i = 0; i < contactCount; i++) manager.addContact(point, 0, triangle, 0, 1, 2);
        return new Fixture(List.of(point, triangle), manager);
    }

    private static Fixture mixedConflictFixture() {
        SoftBodyVehicle points = new SoftBodyVehicle(null);
        points.globalNodeOffset = 0;
        points.nodes.count = 2;
        setNode(points, 0, 0.5f, 0.5f, 0.01f, 1.0f);
        setNode(points, 1, 1.5f, 0.4f, 0.03f, 1.5f);
        points.nodes.velX[0] = 0.9f;
        points.nodes.velY[0] = 0.25f;
        points.nodes.velX[1] = -0.6f;
        points.nodes.friction[0] = points.nodes.friction[1] = 0.8f;
        points.nodes.slidingFriction[0] = points.nodes.slidingFriction[1] = 0.65f;

        SoftBodyVehicle triangles = new SoftBodyVehicle(null);
        triangles.globalNodeOffset = 1_000;
        triangles.nodes.count = 6;
        setNode(triangles, 0, 0.0f, 0.0f, 0.0f, 2.0f);
        setNode(triangles, 1, 1.0f, 0.0f, 0.0f, 2.5f);
        setNode(triangles, 2, 0.0f, 1.0f, 0.0f, 3.0f);
        setNode(triangles, 3, 1.0f, 0.0f, 0.08f, 3.5f);
        setNode(triangles, 4, 1.0f, 1.0f, 0.0f, 4.0f);
        setNode(triangles, 5, 2.0f, 0.0f, 0.06f, 4.5f);
        for (int i = 0; i < triangles.nodes.count; i++) {
            triangles.nodes.friction[i] = 0.75f;
            triangles.nodes.slidingFriction[i] = 0.6f;
        }

        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        // Conflict path: c0 conflicts with c1 through point 0; c1 conflicts
        // with c2 through triangle nodes 3/4; c0 and c2 are independent.
        manager.addContact(points, 0, triangles, 0, 1, 2);
        manager.addContact(points, 0, triangles, 2, 3, 4);
        manager.addContact(points, 1, triangles, 3, 4, 5);
        return new Fixture(List.of(points, triangles), manager);
    }

    private static void setNode(SoftBodyVehicle vehicle, int node,
                                float x, float y, float z, float mass) {
        vehicle.nodes.mass[node] = mass;
        vehicle.nodes.posX[node] = vehicle.nodes.prevPosX[node] = x;
        vehicle.nodes.posY[node] = vehicle.nodes.prevPosY[node] = y;
        vehicle.nodes.posZ[node] = vehicle.nodes.prevPosZ[node] = z;
    }

    private static SoftBodyVehicle pointAt(float x, float y, float z) {
        SoftBodyVehicle point = new SoftBodyVehicle(null);
        point.nodes.count = 1;
        point.nodes.mass[0] = 1.0f;
        point.nodes.posX[0] = point.nodes.prevPosX[0] = x;
        point.nodes.posY[0] = point.nodes.prevPosY[0] = y;
        point.nodes.posZ[0] = point.nodes.prevPosZ[0] = z;
        return point;
    }

    private static SoftBodyVehicle unitTriangle() {
        SoftBodyVehicle triangle = new SoftBodyVehicle(null);
        triangle.globalNodeOffset = 1_000;
        triangle.nodes.count = 3;
        triangle.nodes.posX[1] = triangle.nodes.prevPosX[1] = 1.0f;
        triangle.nodes.posY[2] = triangle.nodes.prevPosY[2] = 1.0f;
        for (int i = 0; i < 3; i++) triangle.nodes.mass[i] = 1.0f;
        return triangle;
    }

    private static void assertAllModesMatch(List<SolveResult> results) {
        assertAllModesMatch(results, 1.0e-6f);
    }

    private static void assertAllModesMatch(List<SolveResult> results, float tolerance) {
        SolveResult expected = results.get(0);
        for (int mode = 1; mode < results.size(); mode++) {
            SolveResult actual = results.get(mode);
            assertEquals(expected.narrowStats, actual.narrowStats, "packed narrow stats, mode " + mode);
            assertArrayEquals(expected.posX, actual.posX, tolerance, "position X, mode " + mode);
            assertArrayEquals(expected.posY, actual.posY, tolerance, "position Y, mode " + mode);
            assertArrayEquals(expected.posZ, actual.posZ, tolerance, "position Z, mode " + mode);
            assertArrayEquals(expected.velX, actual.velX, tolerance, "velocity X, mode " + mode);
            assertArrayEquals(expected.velY, actual.velY, tolerance, "velocity Y, mode " + mode);
            assertArrayEquals(expected.velZ, actual.velZ, tolerance, "velocity Z, mode " + mode);
            assertArrayEquals(expected.contactSides, actual.contactSides, 0.0f, "contact sides, mode " + mode);
        }
    }

    private static void assertArrayEquals(float[] expected, float[] actual, float tolerance, String message) {
        assertEquals(expected.length, actual.length, message + " length");
        for (int i = 0; i < expected.length; i++) {
            assertEquals(expected[i], actual[i], tolerance, message + " at " + i);
        }
    }

    private record SolveResult(long narrowStats, float[] posX, float[] posY, float[] posZ,
                               float[] velX, float[] velY, float[] velZ, float[] contactSides) { }

    private static final class Fixture {
        private final List<SoftBodyVehicle> vehicles;
        private final SoftBodyCollisionManager manager;

        private Fixture(List<SoftBodyVehicle> vehicles, SoftBodyCollisionManager manager) {
            this.vehicles = vehicles;
            this.manager = manager;
        }

        private void prepare(CollisionPipeline.SoftContactMode mode) {
            if (mode == CollisionPipeline.SoftContactMode.COLORED) manager.buildAndColorBatches();
        }

        private CollisionPipeline pipeline(CollisionPipeline.SoftContactMode mode) {
            return new CollisionPipeline(new VoxelSnapshot(), manager, mode);
        }

        private SolveResult result(long stats) {
            List<Float> positionsX = new ArrayList<>(), positionsY = new ArrayList<>(), positionsZ = new ArrayList<>();
            List<Float> velocitiesX = new ArrayList<>(), velocitiesY = new ArrayList<>(), velocitiesZ = new ArrayList<>();
            for (SoftBodyVehicle vehicle : vehicles) {
                for (int node = 0; node < vehicle.nodes.count; node++) {
                    positionsX.add(vehicle.nodes.posX[node]);
                    positionsY.add(vehicle.nodes.posY[node]);
                    positionsZ.add(vehicle.nodes.posZ[node]);
                    velocitiesX.add(vehicle.nodes.velX[node]);
                    velocitiesY.add(vehicle.nodes.velY[node]);
                    velocitiesZ.add(vehicle.nodes.velZ[node]);
                }
            }
            float[] sides = new float[manager.contactCount.get()];
            for (int i = 0; i < sides.length; i++) sides[i] = manager.contactSide(i);
            return new SolveResult(stats, floats(positionsX), floats(positionsY), floats(positionsZ),
                    floats(velocitiesX), floats(velocitiesY), floats(velocitiesZ), sides);
        }

        private static float[] floats(List<Float> values) {
            float[] result = new float[values.size()];
            for (int i = 0; i < result.length; i++) result[i] = values.get(i);
            return result;
        }
    }
}
