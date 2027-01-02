package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;


import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.TimeoutException;
import java.util.stream.IntStream;

/**
 * Core physical world controller for beam-based vehicle simulation
 * Manages nodes, beams, collision caching and physics integration
 */
public class PhysicsWorld {
    private static final ExecutorService EVENT_TRACE_WRITER = Executors.newSingleThreadExecutor(task -> {
        Thread thread = new Thread(task, "Tawami physics trace writer");
        thread.setDaemon(true);
        return thread;
    });
    public static final float GRAVITY = -9.81f;
    public static final float SOUND_SPEED = 340.0f;
    public static final float BLOCK_REBOUND = 0.0f;
    public static final float BLOCK_FRICTION = 1.0f;
    public static final float KINDA_SMALL_NUMBER = 1e-8f;
    public static final float KINDA_BIG_NUMBER = 1e8f;
    public static final int MAX_AABB_SIZE = 10;
    public static final float invPhysicsDT = 2000.0f;
    /** Publish one render snapshot per this many 2000 Hz physics substeps. */
    public static final int RENDER_SNAPSHOT_SUBSTEP_INTERVAL = 10;
    /** Refresh cross-thread electric inputs at 200 Hz of simulated time. */
    public static final int ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL = 10;

    public final VoxelSnapshot voxelSnapshot = new VoxelSnapshot();
    private final PhysicsStepHost host;

    public final SoftBodyCollisionManager collisionManager = new SoftBodyCollisionManager();
    private final PhysicsEventTrace eventTrace = new PhysicsEventTrace();
    private ImpactTrace impacts;
    /** Optional headless experiments at joined barriers. Install only between steps.
     * Stages 0/1/2 follow integration, soft contacts and terrain respectively. */
    interface StageHook {
        void sample(List<SoftBodyVehicle> vehicles, int stage);
    }
    StageHook stageHook;
    static final int RENDER_SNAPSHOT_MS = 60;
    static final int TIMING_COUNT = RENDER_SNAPSHOT_MS + 1;

    private volatile boolean detailedTimingsRequested;
    private final InternalForceProfile traceInternalTotals = new InternalForceProfile();
    private Path eventTraceDirectory;
    private volatile boolean eventTraceWriteInFlight;
    private volatile String eventTraceWriteNotice;
    private final CandidateTaskRunner candidateTaskRunner = new CandidateTaskRunner();
    boolean isolatedVehicleBlocksEnabled = true;
    private final VehicleIslandStepper islandStepper = new VehicleIslandStepper(voxelSnapshot);

    /** Shared collision pipeline: candidate generation, soft-contact solving and environment collision. */
    public final CollisionPipeline collisionPipeline = new CollisionPipeline(voxelSnapshot, collisionManager);

    private int nextVehicleId = 0;

    public final java.util.List<SoftBodyVehicle> vehicles = new java.util.concurrent.CopyOnWriteArrayList<>();

    public PhysicsWorld() { this(PhysicsStepHost.HEADLESS); }

    public PhysicsWorld(PhysicsStepHost host) {
        this.host = java.util.Objects.requireNonNull(host);
        // Empty constructor, data will be injected by JBeam parser
        if (Boolean.getBoolean("tawami.contactVelocityLimit")) {
            collisionPipeline.bufferedVelocityHook = new ContactVelocityLimiter();
        }
    }

    public void configureEventTrace(boolean enabled, Path outputDirectory) {
        eventTrace.configure(enabled);
        eventTraceDirectory = outputDirectory;
        if (enabled) {
            org.slf4j.LoggerFactory.getLogger("tawami").info("Tawami manual substep trace enabled; use its key binding to start and stop");
        }
    }

    public boolean eventTraceAvailable() {
        return eventTrace.available();
    }

    public boolean eventTraceRecording() {
        return eventTrace.enabled();
    }

    /** Enables detailed stage timings for ordinary ticks; event tracing enables them automatically. */
    public void setDetailedTimingsEnabled(boolean enabled) {
        detailedTimingsRequested = enabled;
    }

    /** True when detailed timings are requested or an event trace is recording. */
    public boolean detailedTimingsEnabled() {
        return detailedTimingsRequested || eventTrace.enabled() || PhysicsStepEvent.recording();
    }

    public boolean eventTraceWriting() {
        return eventTraceWriteInFlight;
    }

    /** Read and clear the background writer's result on the client thread. */
    public String takeEventTraceWriteNotice() {
        String notice = eventTraceWriteNotice;
        eventTraceWriteNotice = null;
        return notice;
    }

    /** Called at the client tick barrier, while no physics job is in flight. */
    public boolean toggleEventTrace() {
        if (!eventTrace.available()) return false;
        if (!eventTrace.enabled()) {
            if (eventTraceWriteInFlight) {
                org.slf4j.LoggerFactory.getLogger("tawami").warn("Tawami physics trace is still being written; start ignored");
                return false;
            }
            boolean auto = Boolean.getBoolean("tawami.traceFirstInterVehicle");
            eventTrace.start(auto);
            impacts = auto ? null : new ImpactTrace();
            org.slf4j.LoggerFactory.getLogger("tawami").info("Tawami manual physics trace recording started");
            return true;
        }

        finishEventTrace("manual-stop");
        return false;
    }

    private void finishEventTrace(String reason) {
        PhysicsEventTrace.CompletedCapture capture = eventTrace.stop(reason);
        if (capture != null) {
            org.slf4j.LoggerFactory.getLogger("tawami").info("Tawami manual physics trace recording stopped ({} retained samples)",
                    capture.retainedSamples());
            eventTraceWriteInFlight = true;
            ImpactTrace completed = impacts;
            impacts = null;
            if (completed != null) completed.finish();
            persistEventTrace(capture, completed);
        }
    }

    /** Client-thread boundary, after the previous physics job has joined. */
    public void checkAutomaticTrace(boolean worldPresent) {
        if (!eventTrace.automatic()) return;
        if (!worldPresent || vehicles.isEmpty()) finishEventTrace("world-or-vehicles-removed");
        else if (eventTrace.timedOut(System.nanoTime())) finishEventTrace("no-response-timeout");
    }

    void failEventTrace() {
        if (eventTrace.automatic()) finishEventTrace("physics-failure");
    }

    /** Called only after the physics scheduler has stopped. */
    public void closeEventTrace() {
        if (eventTrace.enabled()) finishEventTrace("client-shutdown");
        if (!eventTraceWriteInFlight) return;
        try {
            EVENT_TRACE_WRITER.submit(() -> { }).get(15, TimeUnit.SECONDS);
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            org.slf4j.LoggerFactory.getLogger("tawami").warn("Interrupted while saving physics trace at shutdown", exception);
        } catch (ExecutionException | TimeoutException exception) {
            org.slf4j.LoggerFactory.getLogger("tawami").warn("Physics trace was not confirmed saved before shutdown", exception);
        }
    }

    public void addVehicle(SoftBodyVehicle vehicle) {
        if (vehicle == null || vehicles.contains(vehicle)) return;

        if (vehicle.vehicleId < 0) {
            vehicle.vehicleId = nextVehicleId++;
        }
        vehicles.add(vehicle);
    }

    /** Stops simulating a vehicle without releasing any of its retained state. */
    public void suspendVehicle(SoftBodyVehicle vehicle) {
        if (vehicle == null) return;
        vehicles.remove(vehicle);
        vehicle.renderTimeline.clear();
    }

    /**
     * Remove a vehicle and release its owned SoA buffers.
     */
    public void removeVehicle(SoftBodyVehicle vehicle) {
        if (vehicle == null) return;

        vehicles.remove(vehicle);
        vehicle.clear();
        islandStepper.clearAndReleaseReferences();

        System.out.println("Vehicle removed safely. ID: " + vehicle.vehicleId);

    }

    public void clear() {
        for (SoftBodyVehicle vehicle : vehicles) {
            vehicle.clear();
        }
        vehicles.clear();
        collisionManager.clearAndReleaseReferences();
        candidateTaskRunner.clearAndReleaseReferences();
        islandStepper.clearAndReleaseReferences();
        System.out.println("Physics world data cleared");
    }

    /**
     * Captures every piece of Minecraft-owned state needed by one physics step.
     * This method must run on the client thread, after the previous prepared
     * step has completed.
     */
    public PreparedStep prepareStep(double dt) {
        long startedNanos = System.nanoTime();
        List<SoftBodyVehicle> activeVehicles = List.copyOf(vehicles);
        int subSteps = (int)Math.ceil(dt * invPhysicsDT);

        if (subSteps > 0) {
            for (SoftBodyVehicle vehicle : activeVehicles) vehicle.applyLatchToggles();
        }
        voxelSnapshot.clear();
        host.capture(activeVehicles, voxelSnapshot, dt);

        int renderSnapshotCount = 1 + Math.ceilDiv(subSteps, RENDER_SNAPSHOT_SUBSTEP_INTERVAL);
        long stepDurationNanos = Math.round(dt * 1_000_000_000.0);
        List<PhysicsRenderTimeline.Writer> renderWriters = new ArrayList<>(activeVehicles.size());
        List<ElectricSnapshot> electricSnapshots = new ArrayList<>(activeVehicles.size());
        for (SoftBodyVehicle vehicle : activeVehicles) {
            vehicle.syncLampElectrics();
            ElectricSnapshot electricSnapshot = vehicle.electrics.snapshot();
            vehicle.driverInputs.latchTargets(electricSnapshot);
            electricSnapshots.add(electricSnapshot);
            NodeContainer nodes = vehicle.nodes;
            renderWriters.add(vehicle.renderTimeline.beginStep(
                    startedNanos,
                    stepDurationNanos,
                    renderSnapshotCount,
                    vehicle.entityX,
                    vehicle.entityY,
                    vehicle.entityZ,
                    nodes.posX,
                    nodes.posY,
                    nodes.posZ,
                    nodes.velX, nodes.velY, nodes.velZ,
                    nodes.count
            ));
        }

        double mcWorldScanMs = (System.nanoTime() - startedNanos) / 1_000_000.0;
        return new PreparedStep(activeVehicles, renderWriters, electricSnapshots,
                dt, subSteps, startedNanos, mcWorldScanMs);
    }

    /**
     * Runs the pure physics portion of a prepared step. Minecraft world,
     * entity, renderer and networking APIs must not be touched from here.
     */
    public StepResult simulatePreparedStep(PreparedStep preparedStep) {
        eventTrace.beginStep();
        StageHook diagnostics = impacts != null ? impacts : stageHook;
        List<SoftBodyVehicle> activeVehicles = preparedStep.activeVehicles();
        double dt = preparedStep.dt();
        int subSteps = preparedStep.subSteps();
        boolean detailedTimings = detailedTimingsEnabled();
        if (canUseIsolatedVehicleBlocks(activeVehicles, subSteps, diagnostics)) {
            return islandStepper.simulate(preparedStep, detailedTimings);
        }
        long[] snapshotNsByVehicle = detailedTimings ? new long[activeVehicles.size()] : null;
        float subDt = (float) (dt / subSteps);
        float plasticRelaxation = 1.0f;
        int broadphaseRate = 10;
        StepTimingsCollector metrics = new StepTimingsCollector();
        List<ElectricSnapshot> electricSnapshots = new ArrayList<>(preparedStep.electricSnapshots());

        int nextRenderSnapshotIndex = 1;
        for (int s = 0; s < subSteps; s++) {
            boolean traceEnabled = eventTrace.enabled();
            long substepStartedNanos = traceEnabled ? System.nanoTime() : 0L;
            int brokenBeamsBefore = 0, breakGroupsBefore = 0, brokenTrianglesBefore = 0;
            if (traceEnabled) {
                for (SoftBodyVehicle vehicle : activeVehicles) {
                    vehicle.physicsEventTraceEnabled = true;
                    brokenBeamsBefore += vehicle.physicsEventTraceBrokenBeamCount();
                    breakGroupsBefore += vehicle.physicsEventTraceBreakGroupCount();
                    brokenTrianglesBefore += vehicle.triangles.brokenCount();
                }
            } else {
                for (SoftBodyVehicle vehicle : activeVehicles) vehicle.physicsEventTraceEnabled = false;
            }

            if (s > 0 && s % ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL == 0) {
                for (int i = 0; i < activeVehicles.size(); i++) {
                    electricSnapshots.set(i, activeVehicles.get(i).electrics.snapshot());
                }
            }

            long ti1 = detailedTimings ? System.nanoTime() : 0L;

            IntStream.range(0, activeVehicles.size()).parallel().forEach(index ->
                    activeVehicles.get(index).solveInternalForces(
                            subDt, plasticRelaxation, electricSnapshots.get(index)));

            long ti2 = detailedTimings ? System.nanoTime() : 0L;
            if (diagnostics != null) diagnostics.sample(activeVehicles, 0);
            long substepInternalNs = detailedTimings ? ti2 - ti1 : 0L;
            if (detailedTimings) metrics.internalForceMs += substepInternalNs / 1_000_000.0;
            long substepSapNs = 0L, substepCandidateNs = 0L;
            long narrowStats = 0L;
            long substepSoftNs = 0L;

            if (s % broadphaseRate == 0) {
                long tii1 = detailedTimings ? System.nanoTime() : 0L;
                StepTimingsCollector.assignGlobalNodeOffsets(activeVehicles);
                for (SoftBodyVehicle vehicle : activeVehicles) {
                    vehicle.collisionChunks.refit(subDt * broadphaseRate, detailedTimings);
                }
                metrics.collectRefitMetrics(activeVehicles, detailedTimings);

                long tii2 = detailedTimings ? System.nanoTime() : 0L;
                if (detailedTimings) {
                    substepSapNs = tii2 - tii1;
                    metrics.refitMs += substepSapNs / 1_000_000.0;
                }

                collisionManager.clearContacts();
                candidateTaskRunner.generateAndAppend(
                        collisionPipeline, collisionManager, activeVehicles, false, detailedTimings);
                metrics.lastCandidateTaskCount = candidateTaskRunner.lastTaskCount;
                if (detailedTimings) {
                    metrics.candidateParallelMs += candidateTaskRunner.lastParallelNanos / 1_000_000.0;
                    metrics.candidateMergeMs += candidateTaskRunner.lastMergeNanos / 1_000_000.0;
                    substepCandidateNs = candidateTaskRunner.lastParallelNanos + candidateTaskRunner.lastMergeNanos;
                    metrics.candidateGenerationMs += substepCandidateNs / 1_000_000.0;
                }

                metrics.collectCandidateMetrics(activeVehicles);
                long tii3 = detailedTimings ? System.nanoTime() : 0L;
                if (detailedTimings) metrics.broadphaseCandidateMs += (tii3 - tii2) / 1_000_000.0;
            }

            metrics.narrowChecks += collisionManager.contactCount.get() + collisionManager.edges.count;
            collisionManager.sweptResolvedCount.set(0);
            long softStarted = detailedTimings ? System.nanoTime() : 0L;
            boolean observeInterVehicle = eventTrace.automatic();
            if (observeInterVehicle) collisionPipeline.observeInterVehicleResponses(true);
            narrowStats = collisionPipeline.solveSoftBodyContacts(activeVehicles, subDt);
            if (observeInterVehicle) {
                eventTrace.observeContact(s, collisionManager.contactCount.get(),
                        collisionPipeline.observedParallelDetection(),
                        collisionPipeline.observedInterVehicleResponses());
                collisionPipeline.observeInterVehicleResponses(false);
            }
            if (detailedTimings) substepSoftNs = System.nanoTime() - softStarted;
            int substepAabbPassed = (int) (narrowStats & CollisionPipeline.NARROW_STAT_MASK);
            int substepResolved = (int) ((narrowStats >>> CollisionPipeline.NARROW_STAT_BITS)
                    & CollisionPipeline.NARROW_STAT_MASK);
            int substepCertificateSkipped = (int) (narrowStats >>> (CollisionPipeline.NARROW_STAT_BITS * 2));
            metrics.narrowAabbPassed += substepAabbPassed;
            metrics.narrowResolved += substepResolved;
            metrics.narrowCertificateSkipped += substepCertificateSkipped;

            if (detailedTimings) metrics.softCollisionMs += substepSoftNs / 1_000_000.0;

            if (diagnostics != null) diagnostics.sample(activeVehicles, 1);
            long ti4 = detailedTimings ? System.nanoTime() : 0L;
            int completedSubSteps = s + 1;
            if (isRenderSnapshotBoundary(completedSubSteps, subSteps)) {
                int snapshotIndex = nextRenderSnapshotIndex++;
                long offsetNs = Math.round((double) completedSubSteps / subSteps * dt * 1_000_000_000.0);
                // Each task owns both the vehicle and its writer until the substep barrier.
                IntStream.range(0, activeVehicles.size()).parallel().forEach(index -> {
                    SoftBodyVehicle vehicle = activeVehicles.get(index);
                    collisionPipeline.solveEnvironmentCollisions(vehicle, subDt);
                    long start = detailedTimings ? System.nanoTime() : 0L;
                    NodeContainer nodes = vehicle.nodes;
                    preparedStep.renderWriters().get(index).publish(snapshotIndex, offsetNs,
                            nodes.posX, nodes.posY, nodes.posZ, nodes.velX, nodes.velY, nodes.velZ);
                    if (detailedTimings) snapshotNsByVehicle[index] += System.nanoTime() - start;
                });
            } else {
                activeVehicles.parallelStream().forEach(vehicle ->
                        collisionPipeline.solveEnvironmentCollisions(vehicle, subDt));
            }

            long ti5 = detailedTimings ? System.nanoTime() : 0L;
            if (diagnostics != null) diagnostics.sample(activeVehicles, 2);
            long substepEnvironmentNs = detailedTimings ? ti5 - ti4 : 0L;
            if (detailedTimings) metrics.environmentMs += substepEnvironmentNs / 1_000_000.0;

            if (traceEnabled) {
                int brokenBeamsAfter = 0, breakGroupsAfter = 0, brokenTrianglesAfter = 0;
                long breakCommitNs = 0L;
                traceInternalTotals.reset();
                for (SoftBodyVehicle vehicle : activeVehicles) {
                    brokenBeamsAfter += vehicle.physicsEventTraceBrokenBeamCount();
                    breakGroupsAfter += vehicle.physicsEventTraceBreakGroupCount();
                    brokenTrianglesAfter += vehicle.triangles.brokenCount();
                    breakCommitNs += vehicle.physicsEventTraceBreakCommitNanos;
                    traceInternalTotals.add(vehicle.internalForceProfile);
                }
                eventTrace.record(s,
                        System.nanoTime() - substepStartedNanos,
                        substepInternalNs, breakCommitNs, substepSapNs, substepCandidateNs,
                        0L, substepSoftNs, substepEnvironmentNs,
                        collisionManager.contactCount.get(), substepCertificateSkipped,
                        substepAabbPassed, substepResolved, collisionManager.sweptResolvedCount.get(),
                        Math.max(0, brokenBeamsAfter - brokenBeamsBefore),
                        Math.max(0, breakGroupsAfter - breakGroupsBefore),
                        Math.max(0, brokenTrianglesAfter - brokenTrianglesBefore), traceInternalTotals);
            }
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
            // Worker durations overlap each other and are included in environment wall time.
            long renderSnapshotNs = 0L;
            for (long ns : snapshotNsByVehicle) renderSnapshotNs += ns;
            metrics.renderSnapshotMs = renderSnapshotNs / 1_000_000.0;
        }
        return new StepResult(preparedStep, metrics.toArray(detailedTimings), System.nanoTime());
    }

    /**
     * Publishes a completed physics step back to Minecraft. This method must
     * run on the client thread before vehicle lifecycle changes for the tick.
     */
    public double[] commitPreparedStep(StepResult result) {
        long commitStartedNanos = System.nanoTime();
        for (SoftBodyVehicle vehicle : result.preparedStep().activeVehicles()) {
            vehicle.publishLights(result.preparedStep().dt());
        }
        host.publish(result.preparedStep().activeVehicles());
        double[] timings = result.timings();
        timings[StepTimingsCollector.COMMIT_MS] = (System.nanoTime() - commitStartedNanos) / 1_000_000.0;
        timings[StepTimingsCollector.WORLD_SCAN_MS] = result.preparedStep().mcWorldScanMs();
        timings[StepTimingsCollector.TOTAL_MS] = (result.finishedNanos() - result.preparedStep().startedNanos()) / 1_000_000.0
                + timings[StepTimingsCollector.COMMIT_MS];
        return timings;
    }

    void recordTraceCompletion(StepResult result, double[] timings, double waitMs) {
        eventTrace.completeStep(timings, waitMs, result.preparedStep().activeVehicles().size());
        if (eventTrace.automaticReady()) finishEventTrace("first-inter-response-plus-4000");
    }

    private void persistEventTrace(PhysicsEventTrace.CompletedCapture capture, ImpactTrace completed) {
        Path outputDirectory = eventTraceDirectory;
        if (outputDirectory == null) {
            eventTraceWriteNotice = "Physics trace could not be saved: no output directory.";
            eventTraceWriteInFlight = false;
            org.slf4j.LoggerFactory.getLogger("tawami").warn("Tawami physics trace completed without an output directory");
            return;
        }
        long capturedAtMillis = System.currentTimeMillis();
        EVENT_TRACE_WRITER.execute(() -> {
            try {
                Files.createDirectories(outputDirectory);
                Path output = outputDirectory.resolve("physics-trace-" + capturedAtMillis + ".csv");
                Files.writeString(output, capture.formatCsv(), StandardCharsets.UTF_8,
                        StandardOpenOption.CREATE_NEW, StandardOpenOption.WRITE);
                Path ticks = outputDirectory.resolve("physics-trace-" + capturedAtMillis + "-ticks.csv");
                Files.writeString(ticks, capture.formatTicksCsv(), StandardCharsets.UTF_8,
                        StandardOpenOption.CREATE_NEW, StandardOpenOption.WRITE);
                if (completed != null) completed.write(outputDirectory, "physics-trace-" + capturedAtMillis);
                org.slf4j.LoggerFactory.getLogger("tawami").info("Tawami physics trace written to {} and {}", output.toAbsolutePath(), ticks.toAbsolutePath());
                eventTraceWriteNotice = "Physics trace saved. You can start the next recording.";
            } catch (IOException exception) {
                org.slf4j.LoggerFactory.getLogger("tawami").error("Failed to write Tawami physics trace", exception);
                eventTraceWriteNotice = "Physics trace save failed. Check latest.log.";
            } finally {
                eventTraceWriteInFlight = false;
            }
        });
    }

    static int candidateMeshletsPerTask(int totalMeshlets, int processors) {
        return CandidateTaskRunner.meshletsPerTask(totalMeshlets, processors);
    }

    /**
     * Synchronous compatibility entry point used by tools and tests.
     */
    public void step(double dt, double[] lastPhycisMsDetail) {
        StepResult result = simulatePreparedStep(prepareStep(dt));
        double[] timings = commitPreparedStep(result);
        System.arraycopy(timings, 0, lastPhycisMsDetail, 0,
                Math.min(timings.length, lastPhycisMsDetail.length));
    }

    public record PreparedStep(
            List<SoftBodyVehicle> activeVehicles,
            List<PhysicsRenderTimeline.Writer> renderWriters,
            List<ElectricSnapshot> electricSnapshots,
            double dt,
            int subSteps,
            long startedNanos,
            double mcWorldScanMs
    ) {
        public PreparedStep(List<SoftBodyVehicle> activeVehicles,
                            List<PhysicsRenderTimeline.Writer> renderWriters,
                            double dt, int subSteps, long startedNanos, double mcWorldScanMs) {
            this(activeVehicles, renderWriters,
                    Collections.nCopies(activeVehicles.size(), ElectricSnapshot.EMPTY),
                    dt, subSteps, startedNanos, mcWorldScanMs);
        }
    }

    public record StepResult(PreparedStep preparedStep, double[] timings, long finishedNanos) {
    }

    static boolean isRenderSnapshotBoundary(int completedSubSteps, int totalSubSteps) {
        return completedSubSteps == totalSubSteps
                || completedSubSteps % RENDER_SNAPSHOT_SUBSTEP_INTERVAL == 0;
    }

    static int renderSnapshotIndexFor(int completedSubSteps) {
        return Math.ceilDiv(completedSubSteps, RENDER_SNAPSHOT_SUBSTEP_INTERVAL);
    }

    int lastIslandCount() {
        return islandStepper.lastIslandCount;
    }

    private boolean canUseIsolatedVehicleBlocks(List<SoftBodyVehicle> activeVehicles,
                                                int subSteps,
                                                StageHook diagnostics) {
        return isolatedVehicleBlocksEnabled
                && activeVehicles.size() > 1
                && subSteps > 0
                && diagnostics == null
                && !eventTrace.enabled()
                && !eventTrace.automatic()
                && collisionPipeline.bufferedVelocityHook == null
                && !collisionPipeline.hasContactDiagnostics();
    }
}
