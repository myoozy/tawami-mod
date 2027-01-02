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
        StepTimingsCollector metrics = new StepTimingsCollector();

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
            metrics.internalForceMs += maxValue(pass0InternalNs) / 1_000_000.0;
            metrics.refitMs += maxValue(pass0RefitNs) / 1_000_000.0;
        }

        for (int blockStart = 0; blockStart < subSteps; blockStart += BROADPHASE_RATE) {
            int blockEnd = Math.min(subSteps, blockStart + BROADPHASE_RATE);

            StepTimingsCollector.assignGlobalNodeOffsets(activeVehicles);
            metrics.collectRefitMetrics(activeVehicles, detailedTimings);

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

            metrics.collectCandidateMetrics(activeVehicles);

            int blockTasks = 0;
            long maxInternal = 0L, maxRefit = 0L, maxCand = 0L, maxSoft = 0L, maxEnv = 0L;
            long maxCandParallel = 0L, maxCandMerge = 0L;
            for (int k = 0; k < islandCount; k++) {
                IslandWorkspace ws = workspaces[k];
                blockTasks += ws.candidateTaskRunner.lastTaskCount;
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
            metrics.lastCandidateTaskCount = blockTasks;
            if (detailedTimings) {
                metrics.internalForceMs += maxInternal / 1_000_000.0;
                metrics.refitMs += maxRefit / 1_000_000.0;
                double candMs = maxCand / 1_000_000.0;
                metrics.broadphaseCandidateMs += candMs;
                metrics.candidateGenerationMs += candMs;
                metrics.softCollisionMs += maxSoft / 1_000_000.0;
                metrics.environmentMs += maxEnv / 1_000_000.0;
                metrics.candidateParallelMs += maxCandParallel / 1_000_000.0;
                metrics.candidateMergeMs += maxCandMerge / 1_000_000.0;
            }
        }

        long totalSnapshotNs = 0L;
        for (int i = 0; i < vehicleCount; i++) {
            IslandWorkspace ws = workspaces[i];
            metrics.narrowChecks += ws.narrowChecks;
            metrics.narrowAabbPassed += ws.narrowAabbPassed;
            metrics.narrowResolved += ws.narrowResolved;
            metrics.narrowCertificateSkipped += ws.narrowCertificateSkipped;
            totalSnapshotNs += ws.snapshotNs;
        }

        long t3 = detailedTimings ? System.nanoTime() : 0L;
        activeVehicles.parallelStream().forEach(vehicle -> {
            vehicle.updateLocalOriginCache();
            vehicle.updateBeamPrecompression(dt);
            vehicle.sampleMotion(dt);
        });
        long t4 = detailedTimings ? System.nanoTime() : 0L;
        if (detailedTimings) {
            metrics.postUpdateMs = (t4 - t3) / 1_000_000.0;
            metrics.renderSnapshotMs = totalSnapshotNs / 1_000_000.0;
        }
        return new PhysicsWorld.StepResult(preparedStep, metrics.toArray(detailedTimings), System.nanoTime());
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
                if (ci.hasAnyChunkOverlap(cj) || cj.hasAnyChunkOverlap(ci)
                        || (EdgeContacts.ENABLED && ci.hasAnyMeshletOverlap(cj))) {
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

            ws.narrowChecks += ws.collisionManager.contactCount.get() + ws.collisionManager.edges.count;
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
        ws.candidateTaskRunner.generateAndAppend(
                ws.collisionPipeline, ws.collisionManager, ws.vehicles, true, detailedTimings);
        if (detailedTimings) {
            ws.blockCandParallelNs = ws.candidateTaskRunner.lastParallelNanos;
            ws.blockCandMergeNs = ws.candidateTaskRunner.lastMergeNanos;
            ws.blockCandidateNs = ws.blockCandParallelNs + ws.blockCandMergeNs;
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
        final CandidateTaskRunner candidateTaskRunner = new CandidateTaskRunner();
        final List<SoftBodyVehicle> vehicles = new ArrayList<>();
        int[] vehicleIndices = new int[4];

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
            this.collisionManager = new SoftBodyCollisionManager();
            this.collisionPipeline = new CollisionPipeline(
                    voxelSnapshot, collisionManager, CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
        }

        void resetStepCounters() {
            narrowChecks = 0L;
            narrowAabbPassed = 0L;
            narrowResolved = 0L;
            narrowCertificateSkipped = 0L;
            snapshotNs = 0L;
            candidateTaskRunner.lastTaskCount = 0;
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
            candidateTaskRunner.lastTaskCount = 0;
        }

        void addVehicle(SoftBodyVehicle vehicle, int worldIndex) {
            vehicleIndices[vehicles.size()] = worldIndex;
            vehicles.add(vehicle);
        }

        void clearAndReleaseReferences() {
            vehicles.clear();
            collisionManager.clearAndReleaseReferences();
            candidateTaskRunner.clearAndReleaseReferences();
        }
    }
}
