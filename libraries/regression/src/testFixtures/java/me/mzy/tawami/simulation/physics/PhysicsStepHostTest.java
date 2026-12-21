package me.mzy.tawami.simulation.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

class PhysicsStepHostTest {
    private static final long TERRAIN_POSITION = VoxelSnapshot.asLong(12, 4, -3);

    @Test
    @Timeout(10)
    void publishesEachVehiclesOwnSnapshotsIncludingShortFinalInterval() {
        PhysicsWorld world = new PhysicsWorld();
        SoftBodyVehicle[] cars = new SoftBodyVehicle[4];
        for (int i = 0; i < cars.length; i++) {
            SoftBodyVehicle car = new SoftBodyVehicle("car" + i);
            car.addNode(TestBeamBuilder.massNode("a", i * 5f, 0f, 0f, 5f));
            car.nodes.velX[0] = i + 1f;
            cars[i] = car;
            world.addVehicle(car);
        }
        try (AsyncPhysicsScheduler scheduler = new AsyncPhysicsScheduler(world, 2)) {
            for (boolean detailed : new boolean[]{false, true}) {
                world.setDetailedTimingsEnabled(detailed);
                scheduler.startStep(0.012);
                var completion = scheduler.finishPreviousStep();
                assertNull(completion.failure());
                assertEquals(detailed, completion.timings()[PhysicsWorld.RENDER_SNAPSHOT_MS] > 0);
                for (SoftBodyVehicle car : cars) {
                    assertEquals(4, car.renderTimeline.publishedCount());
                    float[] sample = new float[3];
                    assertTrue(car.renderTimeline.sampleNodeAtTickDelta(1f, 0, sample));
                    // Snapshots precede the end-of-tick recentering of local nodes.
                    assertEquals(car.nodes.posX[0] + car.localOriginShift[0], sample[0], 1e-5f);
                    assertEquals(car.nodes.posY[0] + car.localOriginShift[1], sample[1], 1e-5f);
                }
            }
        }
    }

    @Test
    void reportsPreparationAndPublicationWithDetailedTimingsDisabled() {
        PhysicsWorld world = new PhysicsWorld();
        assertFalse(world.detailedTimingsEnabled());
        var prepared = world.prepareStep(0.0005);
        var result = world.simulatePreparedStep(prepared);
        var timings = world.commitPreparedStep(result);
        var completion = new AsyncPhysicsScheduler.Completion(timings, 0.0, false, null);

        assertTrue(prepared.mcWorldScanMs() > 0.0);
        assertEquals(prepared.mcWorldScanMs(), completion.preparationMs());
        assertEquals(timings[8], completion.publicationMs());
        assertEquals(timings[0],
                completion.preparationMs() + completion.simulationAndQueueMs() + completion.publicationMs(),
                1e-9);
    }

    @Test
    @Timeout(5)
    void capturesBeforeWorkerAndPublishesOnlyAtCallerBarrier() throws Exception {
        AtomicReference<Thread> captureThread = new AtomicReference<>();
        AtomicReference<Thread> workerThread = new AtomicReference<>();
        AtomicReference<Thread> publishThread = new AtomicReference<>();
        AtomicReference<Boolean> workerSawCapturedOrigin = new AtomicReference<>(false);
        AtomicReference<Boolean> workerSawCapturedTerrain = new AtomicReference<>(false);
        CountDownLatch workerStarted = new CountDownLatch(1);
        CountDownLatch workerRelease = new CountDownLatch(1);

        PhysicsStepHost host = new PhysicsStepHost() {
            @Override
            public void capture(java.util.List<SoftBodyVehicle> vehicles, VoxelSnapshot terrain, double dt) {
                captureThread.set(Thread.currentThread());
                SoftBodyVehicle vehicle = vehicles.getFirst();
                vehicle.setWorldOrigin(7.0, 8.0, 9.0);
                terrain.cacheBlock(TERRAIN_POSITION, VoxelSnapshot.TYPE_FULL, null);
            }

            @Override
            public void publish(java.util.List<SoftBodyVehicle> vehicles) {
                publishThread.set(Thread.currentThread());
            }
        };
        PhysicsWorld world = new PhysicsWorld(host) {
            @Override
            public StepResult simulatePreparedStep(PreparedStep preparedStep) {
                workerThread.set(Thread.currentThread());
                SoftBodyVehicle vehicle = preparedStep.activeVehicles().getFirst();
                workerSawCapturedOrigin.set(vehicle.entityX == 7.0
                        && vehicle.entityY == 8.0 && vehicle.entityZ == 9.0);
                workerSawCapturedTerrain.set(voxelSnapshot.isSolid(12.5, 4.5, -2.5));
                workerStarted.countDown();
                try {
                    if (!workerRelease.await(1, TimeUnit.SECONDS)) {
                        throw new IllegalStateException("test worker was not released");
                    }
                } catch (InterruptedException exception) {
                    Thread.currentThread().interrupt();
                    throw new IllegalStateException(exception);
                }
                return new StepResult(preparedStep, new double[9], System.nanoTime());
            }
        };
        SoftBodyVehicle vehicle = new SoftBodyVehicle("test");
        world.addVehicle(vehicle);
        Thread callerThread = Thread.currentThread();

        try (AsyncPhysicsScheduler scheduler = new AsyncPhysicsScheduler(world, 1)) {
            scheduler.startStep(0.0005);
            assertSame(callerThread, captureThread.get(), "capture belongs to the caller thread");
            assertTrue(workerStarted.await(1, TimeUnit.SECONDS));
            assertFalse(workerThread.get() == callerThread, "simulation belongs to a worker thread");
            assertTrue(workerSawCapturedOrigin.get());
            assertTrue(workerSawCapturedTerrain.get());
            assertNull(publishThread.get(), "publish waits for the finish barrier");

            workerRelease.countDown();
            AsyncPhysicsScheduler.Completion completion = scheduler.finishPreviousStep();
            assertNotNull(completion);
            assertNull(completion.failure());
            assertSame(callerThread, publishThread.get(), "publish returns to the caller thread");
            assertTrue(vehicle.entityX == 7.0, "publication leaves the captured origin intact");
        } finally {
            workerRelease.countDown();
            world.removeVehicle(vehicle);
        }
    }
}
