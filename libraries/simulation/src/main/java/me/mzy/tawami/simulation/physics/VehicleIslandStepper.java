package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.stream.IntStream;

/**
 * Steps multi-vehicle worlds by partitioning vehicles into chunk-exact
 * connected collision islands at each broadphase rebuild boundary.
 *
 * <p>Vehicles whose swept triangle meshlets and node chunks do not overlap
 * cannot produce inter-vehicle contacts during the broadphase block. Running
 * all islands concurrently across each block removes per-substep cross-island
 * barriers while remaining bit-for-bit equivalent to global lock-step.</p>
 */
final class VehicleIslandStepper {
    private static final int BROADPHASE_RATE = 10;
    private static final int ENVIRONMENT_PARALLEL_MIN_VEHICLES = 4;

    private final VoxelSnapshot voxelSnapshot;
    private IslandWorkspace[] workspaces = new IslandWorkspace[0];
    private int[] dsuParent = new int[0];
    private int[] rootToIsland = new int[0];
    int lastIslandCount;

    VehicleIslandStepper(VoxelSnapshot voxelSnapshot) {
        this.voxelSnapshot = voxelSnapshot;
    }

    void clearAndReleaseReferences() {
        for (IslandWorkspace workspace : workspaces) {
            workspace.clearAndReleaseReferences();
        }
    }

    PhysicsWorld.StepResult simulate(PhysicsWorld.PreparedStep preparedStep, boolean detailedTimings) {
        List<SoftBodyVehicle> activeVehicles = preparedStep.activeVehicles();
        List<PhysicsRenderTimeline.Writer> renderWriters = preparedStep.renderWriters();
        int vehicleCount = activeVehicles.size();
        double dt = preparedStep.dt();
        int subSteps = preparedStep.subSteps();
        float subDt = (float) (dt / subSteps);
        float plasticRelaxation = 1.0f;

        ensureCapacity(vehicleCount);
        for (int i = 0; i < vehicleCount; i++) {
            workspaces[i].resetStepCounters();
        }
        ElectricSnapshot[] electricSnapshots = preparedStep.electricSnapshots()
                .toArray(new ElectricSnapshot[0]);

        double internalForceMs = 0.0, refitMs = 0.0, candidateMs = 0.0;
        double softMs = 0.0, envMs = 0.0;
        double candidateParallelMs = 0.0, candidateMergeMs = 0.0;
        int lastCandidateTaskCount = 0;
        double refitNodeBoundsMs = 0.0, refitNodeChunkBoundsMs = 0.0, refitChunkSapMs = 0.0;
        double refitLocalSapsMs = 0.0, refitTriangleBoundsMs = 0.0, refitMeshletBoundsMs = 0.0;
        double refitLocalKeyFillMs = 0.0, refitLocalSortMs = 0.0, refitLocalPrefixMs = 0.0;
        int lastSapHits = 0, lastCandidatesStored = 0, lastCandidatesDropped = 0;
        int lastChunkPairTests = 0, lastChunkPairOverlaps = 0, lastChunkPairProductive = 0;
        long lastFinePairTests = 0L;
        int lastNodeChunkCount = 0, lastInflatedNodeChunkCount = 0;
        int lastMeshletCount = 0, lastInflatedMeshletCount = 0;
        double lastMaxNodeChunkInflation = 1.0, lastMaxMeshletInflation = 1.0;

        // Pass 0: substep 0 internal forces + initial broadphase refit in parallel across all vehicles.
        long[] pass0InternalNs = detailedTimings ? new long[vehicleCount] : null;
        long[] pass0RefitNs = detailedTimings ? new long[vehicleCount] : null;
        IntStream.range(0, vehicleCount).parallel().forEach(i -> {
            SoftBodyVehicle vehicle = activeVehicles.get(i);
            vehicle.physicsEventTraceEnabled = false;
            long t0 = detailedTimings ? System.nanoTime() : 0L;
            vehicle.solveInternalForces(subDt, plasticRelaxation, electricSnapshots[i]);
            long t1 = detailedTimings ? System.nanoTime() : 0L;
            vehicle.collisionChunks.refit(subDt * BROADPHASE_RATE, detailedTimings);
            long t2 = detailedTimings ? System.nanoTime() : 0L;
            if (detailedTimings) {
                pass0InternalNs[i] = t1 - t0;
                pass0RefitNs[i] = t2 - t1;
            }
        });
        if (detailedTimings) {
            internalForceMs += maxValue(pass0InternalNs) / 1_000_000.0;
            refitMs += maxValue(pass0RefitNs) / 1_000_000.0;
        }

        for (int blockStart = 0; blockStart < subSteps; blockStart += BROADPHASE_RATE) {
            int blockEnd = Math.min(subSteps, blockStart + BROADPHASE_RATE);

            int activeOffset = 0;
            lastNodeChunkCount = 0;
            lastInflatedNodeChunkCount = 0;
            lastMeshletCount = 0;
            lastInflatedMeshletCount = 0;
            lastMaxNodeChunkInflation = 1.0;
            lastMaxMeshletInflation = 1.0;
            for (int i = 0; i < vehicleCount; i++) {
                SoftBodyVehicle vehicle = activeVehicles.get(i);
                if (vehicle.nodes.count > SoftBodyCollisionManager.MAX_GLOBAL_NODES - activeOffset) {
                    throw new IllegalStateException("Total vehicle node count exceeds collision capacity "
                            + SoftBodyCollisionManager.MAX_GLOBAL_NODES);
                }
                vehicle.globalNodeOffset = activeOffset;
                activeOffset += vehicle.nodes.count;
                if (detailedTimings) {
                    refitNodeBoundsMs += vehicle.collisionChunks.refitNodeBoundsNanos / 1_000_000.0;
                    refitNodeChunkBoundsMs += vehicle.collisionChunks.refitNodeChunkBoundsNanos / 1_000_000.0;
                    refitChunkSapMs += vehicle.collisionChunks.refitChunkSapNanos / 1_000_000.0;
                    refitLocalSapsMs += vehicle.collisionChunks.refitLocalSapsNanos / 1_000_000.0;
                    refitLocalKeyFillMs += vehicle.collisionChunks.refitLocalKeyFillNanos / 1_000_000.0;
                    refitLocalSortMs += vehicle.collisionChunks.refitLocalSortNanos / 1_000_000.0;
                    refitLocalPrefixMs += vehicle.collisionChunks.refitLocalPrefixNanos / 1_000_000.0;
                    refitTriangleBoundsMs += vehicle.collisionChunks.refitTriangleBoundsNanos / 1_000_000.0;
                    refitMeshletBoundsMs += vehicle.collisionChunks.refitMeshletBoundsNanos / 1_000_000.0;
                }
                lastNodeChunkCount += vehicle.collisionChunks.regroupableNodeChunkCount();
                lastInflatedNodeChunkCount += vehicle.collisionChunks.stretchedNodeChunkCount();
                lastMeshletCount += vehicle.collisionChunks.regroupableMeshletCount();
                lastInflatedMeshletCount += vehicle.collisionChunks.stretchedMeshletCount();
                lastMaxNodeChunkInflation = Math.max(lastMaxNodeChunkInflation,
                        vehicle.collisionChunks.maxNodeChunkSpanRatio());
                lastMaxMeshletInflation = Math.max(lastMaxMeshletInflation,
                        vehicle.collisionChunks.maxMeshletSpanRatio());
            }

            int islandCount = partitionIslands(activeVehicles);
            lastIslandCount = islandCount;

            final int bStart = blockStart;
            final int bEnd = blockEnd;
            if (islandCount == 1) {
                stepIsland(workspaces[0], renderWriters, electricSnapshots,
                        bStart, bEnd, subSteps, dt, subDt, plasticRelaxation, detailedTimings);
            } else {
                IntStream.range(0, islandCount).parallel().forEach(islandIndex ->
                        stepIsland(workspaces[islandIndex], renderWriters, electricSnapshots,
                                bStart, bEnd, subSteps, dt, subDt, plasticRelaxation, detailedTimings));
            }

            lastSapHits = 0;
            lastCandidatesStored = 0;
            lastCandidatesDropped = 0;
            lastChunkPairTests = 0;
            lastChunkPairOverlaps = 0;
            lastChunkPairProductive = 0;
            lastFinePairTests = 0L;
            for (int i = 0; i < vehicleCount; i++) {
                SoftBodyVehicle vehicle = activeVehicles.get(i);
                lastSapHits += vehicle.collisionCandidateSapHits;
                lastCandidatesStored += vehicle.collisionCandidateStored;
                lastCandidatesDropped += vehicle.collisionCandidateDropped;
                lastChunkPairTests += vehicle.collisionChunkPairTests;
                lastChunkPairOverlaps += vehicle.collisionChunkPairOverlaps;
                lastChunkPairProductive += vehicle.collisionChunkPairProductive;
                lastFinePairTests += vehicle.collisionFinePairTests;
            }

            int blockTasks = 0;
            long maxInternal = 0L, maxRefit = 0L, maxCand = 0L, maxSoft = 0L, maxEnv = 0L;
            long maxCandParallel = 0L, maxCandMerge = 0L;
            for (int k = 0; k < islandCount; k++) {
                IslandWorkspace ws = workspaces[k];
                blockTasks += ws.lastCandidateTaskCount;
                if (detailedTimings) {
                    if (ws.blockInternalNs > maxInternal) maxInternal = ws.blockInternalNs;
                    if (ws.blockRefitNs > maxRefit) maxRefit = ws.blockRefitNs;
                    if (ws.blockCandidateNs > maxCand) maxCand = ws.blockCandidateNs;
                    if (ws.blockSoftNs > maxSoft) maxSoft = ws.blockSoftNs;
                    if (ws.blockEnvNs > maxEnv) maxEnv = ws.blockEnvNs;
                    if (ws.blockCandParallelNs > maxCandParallel) maxCandParallel = ws.blockCandParallelNs;
                    if (ws.blockCandMergeNs > maxCandMerge) maxCandMerge = ws.blockCandMergeNs;
                }
            }
            lastCandidateTaskCount = blockTasks;
            if (detailedTimings) {
                internalForceMs += maxInternal / 1_000_000.0;
                refitMs += maxRefit / 1_000_000.0;
                candidateMs += maxCand / 1_000_000.0;
                softMs += maxSoft / 1_000_000.0;
                envMs += maxEnv / 1_000_000.0;
                candidateParallelMs += maxCandParallel / 1_000_000.0;
                candidateMergeMs += maxCandMerge / 1_000_000.0;
            }
        }

        long narrowChecks = 0L, narrowAabbPassed = 0L, narrowResolved = 0L, narrowCertificateSkipped = 0L;
        long totalSnapshotNs = 0L;
        for (int i = 0; i < vehicleCount; i++) {
            IslandWorkspace ws = workspaces[i];
            narrowChecks += ws.narrowChecks;
            narrowAabbPassed += ws.narrowAabbPassed;
            narrowResolved += ws.narrowResolved;
            narrowCertificateSkipped += ws.narrowCertificateSkipped;
            totalSnapshotNs += ws.snapshotNs;
        }

        long t3 = detailedTimings ? System.nanoTime() : 0L;
        activeVehicles.parallelStream().forEach(vehicle -> {
            vehicle.updateLocalOriginCache();
            vehicle.updateBeamPrecompression(dt);
            vehicle.sampleMotion(dt);
        });
        long t4 = detailedTimings ? System.nanoTime() : 0L;
        double postUpdateMs = detailedTimings ? (t4 - t3) / 1_000_000.0 : 0.0;

        double[] timings = new double[PhysicsWorld.TIMING_COUNT];
        if (detailedTimings) {
            timings[2] = internalForceMs;
            timings[3] = refitMs;
            timings[4] = candidateMs;
            timings[5] = softMs;
            timings[6] = envMs;
            timings[7] = postUpdateMs;
            timings[PhysicsWorld.RENDER_SNAPSHOT_MS] = totalSnapshotNs / 1_000_000.0;
            timings[9] = candidateMs;
            timings[12] = 0.0;
            timings[42] = refitNodeBoundsMs;
            timings[43] = refitNodeChunkBoundsMs;
            timings[44] = refitChunkSapMs;
            timings[45] = refitLocalSapsMs;
            timings[46] = refitTriangleBoundsMs;
            timings[47] = refitMeshletBoundsMs;
            timings[48] = refitLocalKeyFillMs;
            timings[49] = refitLocalSortMs;
            timings[50] = refitLocalPrefixMs;
            timings[52] = candidateParallelMs;
            timings[53] = candidateMergeMs;
        }
        timings[13] = lastSapHits;
        timings[14] = lastCandidatesStored;
        timings[15] = lastCandidatesDropped;
        timings[16] = narrowChecks;
        timings[17] = narrowAabbPassed;
        timings[18] = narrowResolved;
        timings[37] = narrowCertificateSkipped;
        timings[38] = lastChunkPairTests;
        timings[39] = lastChunkPairOverlaps;
        timings[40] = lastFinePairTests;
        timings[41] = lastChunkPairProductive;
        timings[51] = lastCandidateTaskCount;
        timings[54] = lastNodeChunkCount;
        timings[55] = lastInflatedNodeChunkCount;
        timings[56] = lastMaxNodeChunkInflation;
        timings[57] = lastMeshletCount;
        timings[58] = lastInflatedMeshletCount;
        timings[59] = lastMaxMeshletInflation;
        return new PhysicsWorld.StepResult(preparedStep, timings, System.nanoTime());
    }

    /**
     * Partitions vehicles into connected components where an edge exists iff
     * any active meshlet of one vehicle overlaps any node chunk of the other.
     * Preserves each vehicle's ascending index order within its island.
     */
    private int partitionIslands(List<SoftBodyVehicle> activeVehicles) {
        int n = activeVehicles.size();
        for (int i = 0; i < n; i++) {
            dsuParent[i] = i;
            rootToIsland[i] = -1;
        }
        for (int i = 0; i < n; i++) {
            CollisionChunkIndex ci = activeVehicles.get(i).collisionChunks;
            for (int j = i + 1; j < n; j++) {
                if (dsuFind(i) == dsuFind(j)) continue;
                CollisionChunkIndex cj = activeVehicles.get(j).collisionChunks;
                if (ci.hasAnyChunkOverlap(cj) || cj.hasAnyChunkOverlap(ci)) {
                    dsuUnion(i, j);
                }
            }
        }
        int islandCount = 0;
        for (int i = 0; i < n; i++) {
            int root = dsuFind(i);
            int island = rootToIsland[root];
            if (island < 0) {
                island = islandCount++;
                rootToIsland[root] = island;
                workspaces[island].beginBlock(n);
            }
            workspaces[island].addVehicle(activeVehicles.get(i), i);
        }
        return islandCount;
    }

    private int dsuFind(int x) {
        while (dsuParent[x] != x) {
            dsuParent[x] = dsuParent[dsuParent[x]];
            x = dsuParent[x];
        }
        return x;
    }

    private void dsuUnion(int a, int b) {
        int ra = dsuFind(a);
        int rb = dsuFind(b);
        if (ra != rb) {
            if (ra < rb) dsuParent[rb] = ra;
            else dsuParent[ra] = rb;
        }
    }

    /**
     * Unified block stepper for both 1-vehicle isolated islands and N-vehicle
     * coupled islands.
     */
    private void stepIsland(IslandWorkspace ws,
                            List<PhysicsRenderTimeline.Writer> renderWriters,
                            ElectricSnapshot[] electricSnapshots,
                            int blockStart,
                            int blockEnd,
                            int subSteps,
                            double dt,
                            float subDt,
                            float plasticRelaxation,
                            boolean detailedTimings) {
        int size = ws.vehicles.size();

        generateIslandCandidates(ws, detailedTimings);

        for (int s = blockStart; s < blockEnd; s++) {
            if (s > blockStart) {
                if (s % PhysicsWorld.ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL == 0) {
                    for (int slot = 0; slot < size; slot++) {
                        int idx = ws.vehicleIndices[slot];
                        electricSnapshots[idx] = ws.vehicles.get(slot).electrics.snapshot();
                    }
                }
                long tInt = detailedTimings ? System.nanoTime() : 0L;
                if (size == 1) {
                    ws.vehicles.get(0).solveInternalForces(
                            subDt, plasticRelaxation, electricSnapshots[ws.vehicleIndices[0]]);
                } else {
                    IntStream.range(0, size).parallel().forEach(slot ->
                            ws.vehicles.get(slot).solveInternalForces(
                                    subDt, plasticRelaxation, electricSnapshots[ws.vehicleIndices[slot]]));
                }
                if (detailedTimings) ws.blockInternalNs += System.nanoTime() - tInt;
            }

            ws.narrowChecks += ws.collisionManager.contactCount.get();
            ws.collisionManager.sweptResolvedCount.set(0);
            long tSoft = detailedTimings ? System.nanoTime() : 0L;
            long narrowStats = ws.collisionPipeline.solveSoftBodyContacts(ws.vehicles, subDt);
            if (detailedTimings) ws.blockSoftNs += System.nanoTime() - tSoft;
            ws.narrowAabbPassed += (int) (narrowStats & CollisionPipeline.NARROW_STAT_MASK);
            ws.narrowResolved += (int) ((narrowStats >>> CollisionPipeline.NARROW_STAT_BITS)
                    & CollisionPipeline.NARROW_STAT_MASK);
            ws.narrowCertificateSkipped += (int) (narrowStats >>> (CollisionPipeline.NARROW_STAT_BITS * 2));

            long tEnv = detailedTimings ? System.nanoTime() : 0L;
            int completedSubSteps = s + 1;
            boolean snapshotBoundary = PhysicsWorld.isRenderSnapshotBoundary(completedSubSteps, subSteps);
            int snapshotIndex = snapshotBoundary ? PhysicsWorld.renderSnapshotIndexFor(completedSubSteps) : 0;
            long offsetNs = snapshotBoundary
                    ? Math.round((double) completedSubSteps / subSteps * dt * 1_000_000_000.0)
                    : 0L;

            if (size < ENVIRONMENT_PARALLEL_MIN_VEHICLES) {
                for (int slot = 0; slot < size; slot++) {
                    SoftBodyVehicle vehicle = ws.vehicles.get(slot);
                    ws.collisionPipeline.solveEnvironmentCollisions(vehicle, subDt);
                    if (snapshotBoundary) {
                        long tSnap = detailedTimings ? System.nanoTime() : 0L;
                        NodeContainer nodes = vehicle.nodes;
                        renderWriters.get(ws.vehicleIndices[slot]).publish(snapshotIndex, offsetNs,
                                nodes.posX, nodes.posY, nodes.posZ, nodes.velX, nodes.velY, nodes.velZ);
                        if (detailedTimings) ws.snapshotNs += System.nanoTime() - tSnap;
                    }
                }
            } else {
                long[] snapNs = detailedTimings && snapshotBoundary ? new long[size] : null;
                IntStream.range(0, size).parallel().forEach(slot -> {
                    SoftBodyVehicle vehicle = ws.vehicles.get(slot);
                    ws.collisionPipeline.solveEnvironmentCollisions(vehicle, subDt);
                    if (snapshotBoundary) {
                        long tSnap = detailedTimings ? System.nanoTime() : 0L;
                        NodeContainer nodes = vehicle.nodes;
                        renderWriters.get(ws.vehicleIndices[slot]).publish(snapshotIndex, offsetNs,
                                nodes.posX, nodes.posY, nodes.posZ, nodes.velX, nodes.velY, nodes.velZ);
                        if (snapNs != null) snapNs[slot] = System.nanoTime() - tSnap;
                    }
                });
                if (snapNs != null) {
                    for (long ns : snapNs) ws.snapshotNs += ns;
                }
            }
            if (detailedTimings) ws.blockEnvNs += System.nanoTime() - tEnv;
        }

        // Prefetch the next block's first substep internal forces and broadphase refit.
        if (blockEnd < subSteps) {
            boolean refreshElectrics = blockEnd % PhysicsWorld.ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL == 0;
            if (size == 1) {
                SoftBodyVehicle vehicle = ws.vehicles.get(0);
                int idx = ws.vehicleIndices[0];
                if (refreshElectrics) electricSnapshots[idx] = vehicle.electrics.snapshot();
                long t0 = detailedTimings ? System.nanoTime() : 0L;
                vehicle.solveInternalForces(subDt, plasticRelaxation, electricSnapshots[idx]);
                long t1 = detailedTimings ? System.nanoTime() : 0L;
                vehicle.collisionChunks.refit(subDt * BROADPHASE_RATE, detailedTimings);
                long t2 = detailedTimings ? System.nanoTime() : 0L;
                if (detailedTimings) {
                    ws.blockInternalNs += t1 - t0;
                    ws.blockRefitNs += t2 - t1;
                }
            } else {
                long[] intNs = detailedTimings ? new long[size] : null;
                long[] refNs = detailedTimings ? new long[size] : null;
                IntStream.range(0, size).parallel().forEach(slot -> {
                    SoftBodyVehicle vehicle = ws.vehicles.get(slot);
                    int idx = ws.vehicleIndices[slot];
                    if (refreshElectrics) electricSnapshots[idx] = vehicle.electrics.snapshot();
                    long t0 = detailedTimings ? System.nanoTime() : 0L;
                    vehicle.solveInternalForces(subDt, plasticRelaxation, electricSnapshots[idx]);
                    long t1 = detailedTimings ? System.nanoTime() : 0L;
                    vehicle.collisionChunks.refit(subDt * BROADPHASE_RATE, detailedTimings);
                    long t2 = detailedTimings ? System.nanoTime() : 0L;
                    if (detailedTimings) {
                        intNs[slot] = t1 - t0;
                        refNs[slot] = t2 - t1;
                    }
                });
                if (detailedTimings) {
                    ws.blockInternalNs += maxValue(intNs);
                    ws.blockRefitNs += maxValue(refNs);
                }
            }
        }
    }

    private void generateIslandCandidates(IslandWorkspace ws, boolean detailedTimings) {
        ws.collisionManager.clearContacts();
        long candStarted = detailedTimings ? System.nanoTime() : 0L;
        int size = ws.vehicles.size();
        if (size == 1) {
            SoftBodyVehicle vehicle = ws.vehicles.get(0);
            CollisionPipeline.clearCandidateStats(vehicle);
            ws.ensureCandidateTaskCapacity(1);
            CollisionCandidateBuffer buffer = ws.candidateTaskBuffers[0];
            ws.collisionPipeline.generateChunkCollisionCandidates(
                    vehicle, ws.vehicles, 0, vehicle.collisionChunks.triangleMeshletCount(), buffer);
            long parallelDone = detailedTimings ? System.nanoTime() : 0L;
            int stored = ws.collisionManager.appendContacts(buffer);
            CollisionPipeline.applyCandidateStats(buffer, stored, buffer.dropped + buffer.count - stored);
            long finished = detailedTimings ? System.nanoTime() : 0L;
            ws.lastCandidateTaskCount = 1;
            if (detailedTimings) {
                ws.blockCandParallelNs = parallelDone - candStarted;
                ws.blockCandMergeNs = finished - parallelDone;
                ws.blockCandidateNs = finished - candStarted;
            }
            return;
        }

        int taskCount = ws.configureCandidateTasks();
        IntStream.range(0, taskCount).parallel().forEach(task ->
                ws.collisionPipeline.generateChunkCollisionCandidates(
                        ws.candidateTaskVehicles[task], ws.vehicles,
                        ws.candidateTaskMeshletStarts[task], ws.candidateTaskMeshletEnds[task],
                        ws.candidateTaskBuffers[task]));
        long parallelDone = detailedTimings ? System.nanoTime() : 0L;
        for (int task = 0; task < taskCount; task++) {
            CollisionCandidateBuffer buffer = ws.candidateTaskBuffers[task];
            int stored = ws.collisionManager.appendContacts(buffer);
            CollisionPipeline.applyCandidateStats(buffer, stored, buffer.dropped + buffer.count - stored);
        }
        long finished = detailedTimings ? System.nanoTime() : 0L;
        ws.lastCandidateTaskCount = taskCount;
        if (detailedTimings) {
            ws.blockCandParallelNs = parallelDone - candStarted;
            ws.blockCandMergeNs = finished - parallelDone;
            ws.blockCandidateNs = finished - candStarted;
        }
    }

    private void ensureCapacity(int required) {
        if (dsuParent.length < required) {
            dsuParent = new int[required];
            rootToIsland = new int[required];
        }
        if (workspaces.length < required) {
            int old = workspaces.length;
            workspaces = Arrays.copyOf(workspaces, required);
            for (int i = old; i < required; i++) {
                workspaces[i] = new IslandWorkspace(voxelSnapshot);
            }
        }
    }

    private static long maxValue(long[] values) {
        long max = 0L;
        for (long v : values) {
            if (v > max) max = v;
        }
        return max;
    }

    private static final class IslandWorkspace {
        final SoftBodyCollisionManager collisionManager;
        final CollisionPipeline collisionPipeline;
        final List<SoftBodyVehicle> vehicles = new ArrayList<>();
        int[] vehicleIndices = new int[4];

        CollisionCandidateBuffer[] candidateTaskBuffers = new CollisionCandidateBuffer[0];
        SoftBodyVehicle[] candidateTaskVehicles = new SoftBodyVehicle[0];
        int[] candidateTaskMeshletStarts = new int[0];
        int[] candidateTaskMeshletEnds = new int[0];
        int lastCandidateTaskCount;

        long narrowChecks;
        long narrowAabbPassed;
        long narrowResolved;
        long narrowCertificateSkipped;
        long snapshotNs;

        long blockInternalNs;
        long blockRefitNs;
        long blockCandidateNs;
        long blockCandParallelNs;
        long blockCandMergeNs;
        long blockSoftNs;
        long blockEnvNs;

        IslandWorkspace(VoxelSnapshot voxelSnapshot) {
            this.collisionManager = new SoftBodyCollisionManager(false);
            this.collisionPipeline = new CollisionPipeline(
                    voxelSnapshot, collisionManager, CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
        }

        void resetStepCounters() {
            narrowChecks = 0L;
            narrowAabbPassed = 0L;
            narrowResolved = 0L;
            narrowCertificateSkipped = 0L;
            snapshotNs = 0L;
            lastCandidateTaskCount = 0;
        }

        void beginBlock(int maxVehicles) {
            vehicles.clear();
            if (vehicleIndices.length < maxVehicles) {
                vehicleIndices = new int[maxVehicles];
            }
            blockInternalNs = 0L;
            blockRefitNs = 0L;
            blockCandidateNs = 0L;
            blockCandParallelNs = 0L;
            blockCandMergeNs = 0L;
            blockSoftNs = 0L;
            blockEnvNs = 0L;
            lastCandidateTaskCount = 0;
        }

        void addVehicle(SoftBodyVehicle vehicle, int worldIndex) {
            vehicleIndices[vehicles.size()] = worldIndex;
            vehicles.add(vehicle);
        }

        int configureCandidateTasks() {
            int totalMeshlets = 0;
            for (SoftBodyVehicle vehicle : vehicles) {
                CollisionPipeline.clearCandidateStats(vehicle);
                totalMeshlets += vehicle.collisionChunks.triangleMeshletCount();
            }
            int meshletsPerTask = PhysicsWorld.candidateMeshletsPerTask(
                    totalMeshlets, Runtime.getRuntime().availableProcessors());
            int taskCount = 0;
            for (SoftBodyVehicle vehicle : vehicles) {
                int meshletCount = vehicle.collisionChunks.triangleMeshletCount();
                taskCount += (meshletCount + meshletsPerTask - 1) / meshletsPerTask;
            }
            ensureCandidateTaskCapacity(taskCount);
            int task = 0;
            for (SoftBodyVehicle vehicle : vehicles) {
                int meshletCount = vehicle.collisionChunks.triangleMeshletCount();
                for (int start = 0; start < meshletCount; start += meshletsPerTask) {
                    candidateTaskVehicles[task] = vehicle;
                    candidateTaskMeshletStarts[task] = start;
                    candidateTaskMeshletEnds[task] = Math.min(meshletCount, start + meshletsPerTask);
                    task++;
                }
            }
            return taskCount;
        }

        void ensureCandidateTaskCapacity(int required) {
            if (required <= candidateTaskBuffers.length) return;
            int oldCapacity = candidateTaskBuffers.length;
            int capacity = Math.max(required, Math.max(8, oldCapacity << 1));
            candidateTaskBuffers = Arrays.copyOf(candidateTaskBuffers, capacity);
            candidateTaskVehicles = Arrays.copyOf(candidateTaskVehicles, capacity);
            candidateTaskMeshletStarts = Arrays.copyOf(candidateTaskMeshletStarts, capacity);
            candidateTaskMeshletEnds = Arrays.copyOf(candidateTaskMeshletEnds, capacity);
            for (int task = oldCapacity; task < capacity; task++) {
                candidateTaskBuffers[task] = new CollisionCandidateBuffer();
            }
        }

        void clearAndReleaseReferences() {
            vehicles.clear();
            collisionManager.clearAndReleaseReferences();
            Arrays.fill(candidateTaskVehicles, null);
        }
    }
}
