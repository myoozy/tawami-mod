package me.mzy.tawami.simulation.physics;

import java.util.Arrays;
import java.util.List;
import java.util.stream.IntStream;

/**
 * Reusable meshlet-task planner and runner for collision candidate generation.
 * Shared by {@link PhysicsWorld} and {@link VehicleIslandStepper} workspaces.
 */
final class CandidateTaskRunner {
    /**
     * Candidate task granularity follows the machine's processor count instead
     * of a fixed range, because the optimum moves with core count: a 32-thread
     * machine needs at least that many tasks before the pool can be filled at
     * all, while an 8-thread machine only pays scheduling and merge overhead for
     * ranges that fine. The four-meshlet range measured in this project was
     * taken on a 32-thread machine.
     */
    private static final int TASKS_PER_PROCESSOR = 2;
    private static final int MIN_MESHLETS_PER_TASK = 1;
    private static final int MAX_MESHLETS_PER_TASK = 16;

    private CollisionCandidateBuffer[] buffers = new CollisionCandidateBuffer[0];
    private SoftBodyVehicle[] vehicles = new SoftBodyVehicle[0];
    private int[] meshletStarts = new int[0];
    private int[] meshletEnds = new int[0];

    int lastTaskCount;
    long lastParallelNanos;
    long lastMergeNanos;

    /**
     * Chooses how many meshlets one candidate task covers. The target is a small
     * multiple of the processor count, so an uneven tail can still occupy the
     * whole pool; the result is then clamped to keep a task above the measured
     * per-task scheduling overhead and below the coarse ranges that were
     * measured to lose candidate time.
     */
    static int meshletsPerTask(int totalMeshlets, int processors) {
        int targetTasks = Math.max(1, processors) * TASKS_PER_PROCESSOR;
        int perTask = (totalMeshlets + targetTasks - 1) / targetTasks;
        return Math.max(MIN_MESHLETS_PER_TASK, Math.min(MAX_MESHLETS_PER_TASK, perTask));
    }

    /**
     * Generates candidates for {@code targetVehicles} and appends them to
     * {@code collisionManager} in deterministic task order.
     */
    void generateAndAppend(CollisionPipeline pipeline,
                           SoftBodyCollisionManager collisionManager,
                           List<SoftBodyVehicle> targetVehicles,
                           boolean singleVehicleSerial,
                           boolean detailedTimings) {
        long started = detailedTimings ? System.nanoTime() : 0L;
        if (singleVehicleSerial && targetVehicles.size() == 1) {
            SoftBodyVehicle vehicle = targetVehicles.get(0);
            CollisionPipeline.clearCandidateStats(vehicle);
            ensureCapacity(1);
            CollisionCandidateBuffer buffer = buffers[0];
            pipeline.generateChunkCollisionCandidates(
                    vehicle, targetVehicles, 0, vehicle.collisionChunks.triangleMeshletCount(), buffer);
            long parallelFinished = detailedTimings ? System.nanoTime() : 0L;
            int stored = collisionManager.appendContacts(buffer);
            CollisionPipeline.applyCandidateStats(buffer, stored, buffer.dropped + buffer.count - stored);
            long finished = detailedTimings ? System.nanoTime() : 0L;
            lastTaskCount = 1;
            lastParallelNanos = detailedTimings ? parallelFinished - started : 0L;
            lastMergeNanos = detailedTimings ? finished - parallelFinished : 0L;
            return;
        }

        int taskCount = configure(targetVehicles);
        boolean runEdges = EdgeContacts.ENABLED && targetVehicles.size() > 1;
        int totalTasks = runEdges ? taskCount + 1 : taskCount;
        // Edge candidate generation touches disjoint state (EdgeIndex + EdgeContacts),
        // so it can overlap with the parallel point-triangle candidate wave while still
        // producing its edge list deterministically in a single task.
        IntStream.range(0, totalTasks).parallel().forEach(task -> {
            if (runEdges && task == 0) {
                collisionManager.edges.generate(targetVehicles);
            } else {
                int ptTask = runEdges ? task - 1 : task;
                pipeline.generateChunkCollisionCandidates(
                        vehicles[ptTask], targetVehicles,
                        meshletStarts[ptTask], meshletEnds[ptTask], buffers[ptTask]);
            }
        });
        long parallelFinished = detailedTimings ? System.nanoTime() : 0L;
        for (int task = 0; task < taskCount; task++) {
            CollisionCandidateBuffer buffer = buffers[task];
            int stored = collisionManager.appendContacts(buffer);
            CollisionPipeline.applyCandidateStats(buffer, stored, buffer.dropped + buffer.count - stored);
        }
        long finished = detailedTimings ? System.nanoTime() : 0L;
        lastTaskCount = taskCount;
        lastParallelNanos = detailedTimings ? parallelFinished - started : 0L;
        lastMergeNanos = detailedTimings ? finished - parallelFinished : 0L;
    }

    void clearAndReleaseReferences() {
        Arrays.fill(vehicles, null);
    }

    private int configure(List<SoftBodyVehicle> targetVehicles) {
        int totalMeshlets = 0;
        for (SoftBodyVehicle vehicle : targetVehicles) {
            CollisionPipeline.clearCandidateStats(vehicle);
            totalMeshlets += vehicle.collisionChunks.triangleMeshletCount();
        }
        int perTask = meshletsPerTask(totalMeshlets, Runtime.getRuntime().availableProcessors());
        int taskCount = 0;
        for (SoftBodyVehicle vehicle : targetVehicles) {
            int meshletCount = vehicle.collisionChunks.triangleMeshletCount();
            taskCount += (meshletCount + perTask - 1) / perTask;
        }
        ensureCapacity(taskCount);

        int task = 0;
        for (SoftBodyVehicle vehicle : targetVehicles) {
            int meshletCount = vehicle.collisionChunks.triangleMeshletCount();
            for (int start = 0; start < meshletCount; start += perTask) {
                vehicles[task] = vehicle;
                meshletStarts[task] = start;
                meshletEnds[task] = Math.min(meshletCount, start + perTask);
                task++;
            }
        }
        return taskCount;
    }

    private void ensureCapacity(int required) {
        if (required <= buffers.length) return;
        int oldCapacity = buffers.length;
        int capacity = Math.max(required, Math.max(8, oldCapacity << 1));
        buffers = Arrays.copyOf(buffers, capacity);
        vehicles = Arrays.copyOf(vehicles, capacity);
        meshletStarts = Arrays.copyOf(meshletStarts, capacity);
        meshletEnds = Arrays.copyOf(meshletEnds, capacity);
        for (int task = oldCapacity; task < capacity; task++) {
            buffers[task] = new CollisionCandidateBuffer();
        }
    }
}
