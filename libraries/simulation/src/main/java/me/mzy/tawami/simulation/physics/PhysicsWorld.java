package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;


import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.Arrays;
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
    /**
     * Candidate task granularity follows the machine's processor count instead
     * of a fixed range, because the optimum moves with core count: a 32-thread
     * machine needs at least that many tasks before the pool can be filled at
     * all, while an 8-thread machine only pays scheduling and merge overhead for
     * ranges that fine. The four-meshlet range measured in this project was
     * taken on a 32-thread machine.
     */
    private static final int CANDIDATE_TASKS_PER_PROCESSOR = 2;
    private static final int CANDIDATE_MIN_MESHLETS_PER_TASK = 1;
    private static final int CANDIDATE_MAX_MESHLETS_PER_TASK = 16;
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
    private CollisionCandidateBuffer[] candidateTaskBuffers = new CollisionCandidateBuffer[0];
    private SoftBodyVehicle[] candidateTaskVehicles = new SoftBodyVehicle[0];
    private int[] candidateTaskMeshletStarts = new int[0];
    private int[] candidateTaskMeshletEnds = new int[0];
    boolean isolatedVehicleBlocksEnabled = true;
    private IsolatedVehicleWorkspace[] isolatedWorkspaces = new IsolatedVehicleWorkspace[0];

    /** Shared collision pipeline: candidate generation, soft-contact solving and environment collision. */
    public final CollisionPipeline collisionPipeline = new CollisionPipeline(voxelSnapshot, collisionManager);

    /** Opt-in one-substep delayed soft-contact stage; null in ordinary play. */
    private final DelayedContactStage delayedContacts;

    /** Package-private test seam for the opt-in wiring. */
    DelayedContactStage delayedContactStage() {
        return delayedContacts;
    }

    /** Read-only status for the client entry point and diagnostics. */
    public boolean delayedContactsEnabled() {
        return delayedContacts != null;
    }

    private int nextVehicleId = 0;

    public final java.util.List<SoftBodyVehicle> vehicles = new java.util.concurrent.CopyOnWriteArrayList<>();

    public PhysicsWorld() { this(PhysicsStepHost.HEADLESS); }

    public PhysicsWorld(PhysicsStepHost host) {
        this.host = java.util.Objects.requireNonNull(host);
        // Empty constructor, data will be injected by JBeam parser
        delayedContacts = DelayedContactStage.enabledByProperty()
                ? new DelayedContactStage(voxelSnapshot, collisionManager)
                : null;
        if (Boolean.getBoolean("tawami.contactVelocityLimit")) {
            if (delayedContacts != null || collisionPipeline.requiresContactColoring()) {
                throw new IllegalArgumentException("Contact velocity limiting requires a buffered, non-delayed solver");
            }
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
            if (auto && (delayedContacts != null || collisionPipeline.requiresContactColoring())) {
                org.slf4j.LoggerFactory.getLogger("tawami").warn("Automatic collision trace requires the ordinary buffered solver");
                return false;
            }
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
        for (IsolatedVehicleWorkspace workspace : isolatedWorkspaces) {
            workspace.collisionManager.clearAndReleaseReferences();
        }

        System.out.println("Vehicle removed safely. ID: " + vehicle.vehicleId);

    }

    public void clear() {
        for (SoftBodyVehicle vehicle : vehicles) {
            vehicle.clear();
        }
        vehicles.clear();
        collisionManager.clearAndReleaseReferences();
        for (IsolatedVehicleWorkspace workspace : isolatedWorkspaces) {
            workspace.collisionManager.clearAndReleaseReferences();
        }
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
            return simulateIsolatedOrMixedBlocks(preparedStep, detailedTimings);
        }
        long[] snapshotNsByVehicle = detailedTimings ? new long[activeVehicles.size()] : null;
        float subDt = (float) (dt / subSteps);
        float plasticRelaxation = 1.0f;
        int broadphaseRate = 10;
        double internalForceMs = 0.0, globalSAPMs = 0.0, dyeCollisionMs = 0.0, softCollisionMs = 0.0, mcCollisionMs = 0.0;
        double candidateGenerationMs = 0.0, colorMs = 0.0;
        double candidateParallelMs = 0.0, candidateMergeMs = 0.0;
        int lastCandidateTaskCount = 0;
        double refitNodeBoundsMs = 0.0, refitNodeChunkBoundsMs = 0.0, refitChunkSapMs = 0.0;
        double refitLocalSapsMs = 0.0, refitTriangleBoundsMs = 0.0, refitMeshletBoundsMs = 0.0;
        double refitLocalKeyFillMs = 0.0, refitLocalSortMs = 0.0, refitLocalPrefixMs = 0.0;
        long narrowChecks = 0L, narrowAabbPassed = 0L, narrowResolved = 0L, narrowCertificateSkipped = 0L;
        int lastSapHits = 0, lastCandidatesStored = 0, lastCandidatesDropped = 0;
        int lastChunkPairTests = 0, lastChunkPairOverlaps = 0, lastChunkPairProductive = 0;
        long lastFinePairTests = 0L;
        int lastNodeChunkCount = 0, lastInflatedNodeChunkCount = 0;
        int lastMeshletCount = 0, lastInflatedMeshletCount = 0;
        double lastMaxNodeChunkInflation = 1.0, lastMaxMeshletInflation = 1.0;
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

            if (delayedContacts != null) {
                delayedContacts.beginSubstep(activeVehicles, subDt);
            }

            long ti1 = detailedTimings ? System.nanoTime() : 0L;

            IntStream.range(0, activeVehicles.size()).parallel().forEach(index ->
                    activeVehicles.get(index).solveInternalForces(
                            subDt, plasticRelaxation, electricSnapshots.get(index)));

            long ti2 = detailedTimings ? System.nanoTime() : 0L;
            if (diagnostics != null) diagnostics.sample(activeVehicles, 0);
            long substepInternalNs = detailedTimings ? ti2 - ti1 : 0L;
            if (detailedTimings) internalForceMs += substepInternalNs / 1_000_000.0;
            long substepSapNs = 0L, substepCandidateNs = 0L, substepColorNs = 0L;
            long narrowStats = 0L;
            long substepSoftNs = 0L;

            if (delayedContacts != null) {
                narrowChecks += collisionManager.contactCount.get();
                collisionManager.sweptResolvedCount.set(0);
                long delayedStarted = detailedTimings ? System.nanoTime() : 0L;
                narrowStats = delayedContacts.applyAfterInternal(activeVehicles, subDt);
                if (detailedTimings) substepSoftNs = System.nanoTime() - delayedStarted;
            }

            if (s % broadphaseRate == 0) {
                long tii1 = detailedTimings ? System.nanoTime() : 0L;
                int activeOffset = 0;
                lastNodeChunkCount = 0;
                lastInflatedNodeChunkCount = 0;
                lastMeshletCount = 0;
                lastInflatedMeshletCount = 0;
                lastMaxNodeChunkInflation = 1.0;
                lastMaxMeshletInflation = 1.0;
                for (SoftBodyVehicle vehicle : activeVehicles) {
                    if (vehicle.nodes.count > SoftBodyCollisionManager.MAX_GLOBAL_NODES - activeOffset) {
                        throw new IllegalStateException("Total vehicle node count exceeds collision capacity "
                                + SoftBodyCollisionManager.MAX_GLOBAL_NODES);
                    }
                    vehicle.globalNodeOffset = activeOffset;
                    activeOffset += vehicle.nodes.count;
                    vehicle.collisionChunks.refit(subDt * broadphaseRate, detailedTimings);
                    refitNodeBoundsMs += vehicle.collisionChunks.refitNodeBoundsNanos / 1_000_000.0;
                    refitNodeChunkBoundsMs += vehicle.collisionChunks.refitNodeChunkBoundsNanos / 1_000_000.0;
                    refitChunkSapMs += vehicle.collisionChunks.refitChunkSapNanos / 1_000_000.0;
                    refitLocalSapsMs += vehicle.collisionChunks.refitLocalSapsNanos / 1_000_000.0;
                    refitLocalKeyFillMs += vehicle.collisionChunks.refitLocalKeyFillNanos / 1_000_000.0;
                    refitLocalSortMs += vehicle.collisionChunks.refitLocalSortNanos / 1_000_000.0;
                    refitLocalPrefixMs += vehicle.collisionChunks.refitLocalPrefixNanos / 1_000_000.0;
                    refitTriangleBoundsMs += vehicle.collisionChunks.refitTriangleBoundsNanos / 1_000_000.0;
                    refitMeshletBoundsMs += vehicle.collisionChunks.refitMeshletBoundsNanos / 1_000_000.0;
                    lastNodeChunkCount += vehicle.collisionChunks.regroupableNodeChunkCount();
                    lastInflatedNodeChunkCount += vehicle.collisionChunks.stretchedNodeChunkCount();
                    lastMeshletCount += vehicle.collisionChunks.regroupableMeshletCount();
                    lastInflatedMeshletCount += vehicle.collisionChunks.stretchedMeshletCount();
                    lastMaxNodeChunkInflation = Math.max(lastMaxNodeChunkInflation,
                            vehicle.collisionChunks.maxNodeChunkSpanRatio());
                    lastMaxMeshletInflation = Math.max(lastMaxMeshletInflation,
                            vehicle.collisionChunks.maxMeshletSpanRatio());
                }

                long tii2 = detailedTimings ? System.nanoTime() : 0L;
                if (detailedTimings) {
                    substepSapNs = tii2 - tii1;
                    globalSAPMs += (tii2 - tii1) / 1_000_000.0;
                }

                if (delayedContacts != null) {
                    delayedContacts.beginCandidateRebuild();
                } else {
                    collisionManager.clearContacts();
                }

                long candidateGenerationStarted = detailedTimings ? System.nanoTime() : 0L;
                int candidateTaskCount = configureCandidateTasks(activeVehicles);
                IntStream.range(0, candidateTaskCount).parallel().forEach(task ->
                        collisionPipeline.generateChunkCollisionCandidates(
                                candidateTaskVehicles[task], activeVehicles,
                                candidateTaskMeshletStarts[task], candidateTaskMeshletEnds[task],
                                candidateTaskBuffers[task]));
                long candidateParallelFinished = detailedTimings ? System.nanoTime() : 0L;
                for (int task = 0; task < candidateTaskCount; task++) {
                    CollisionCandidateBuffer buffer = candidateTaskBuffers[task];
                    if (delayedContacts != null) {
                        delayedContacts.appendGeneratedCandidate(buffer);
                        collisionPipeline.applyCandidateStats(
                                buffer, buffer.count - buffer.dropped, buffer.dropped);
                    } else {
                        int stored = collisionManager.appendContacts(buffer);
                        collisionPipeline.applyCandidateStats(
                                buffer, stored, buffer.dropped + buffer.count - stored);
                    }
                }
                long candidateGenerationFinished = detailedTimings ? System.nanoTime() : 0L;
                if (detailedTimings) {
                    candidateParallelMs += (candidateParallelFinished - candidateGenerationStarted) / 1_000_000.0;
                    candidateMergeMs += (candidateGenerationFinished - candidateParallelFinished) / 1_000_000.0;
                }
                lastCandidateTaskCount = candidateTaskCount;
                if (detailedTimings) {
                    substepCandidateNs = candidateGenerationFinished - candidateGenerationStarted;
                    candidateGenerationMs += substepCandidateNs / 1_000_000.0;
                }

                lastSapHits = 0;
                lastCandidatesStored = 0;
                lastCandidatesDropped = 0;
                lastChunkPairTests = 0;
                lastChunkPairOverlaps = 0;
                lastChunkPairProductive = 0;
                lastFinePairTests = 0L;
                for (SoftBodyVehicle vehicle : activeVehicles) {
                    lastSapHits += vehicle.collisionCandidateSapHits;
                    lastCandidatesStored += vehicle.collisionCandidateStored;
                    lastCandidatesDropped += vehicle.collisionCandidateDropped;
                    lastChunkPairTests += vehicle.collisionChunkPairTests;
                    lastChunkPairOverlaps += vehicle.collisionChunkPairOverlaps;
                    lastChunkPairProductive += vehicle.collisionChunkPairProductive;
                    lastFinePairTests += vehicle.collisionFinePairTests;
                }
                if (delayedContacts != null) {
                    lastCandidatesStored = delayedContacts.candidateCount();
                    lastCandidatesDropped = (int) delayedContacts.candidateDropped();
                }

                long colorStarted = detailedTimings ? System.nanoTime() : 0L;
                if (delayedContacts == null && collisionPipeline.requiresContactColoring()) {
                    collisionManager.buildAndColorBatches();
                }
                long colorFinished = detailedTimings ? System.nanoTime() : 0L;
                if (detailedTimings) {
                    substepColorNs = colorFinished - colorStarted;
                    colorMs += substepColorNs / 1_000_000.0;
                }

                long tii3 = detailedTimings ? System.nanoTime() : 0L;
                if (detailedTimings) dyeCollisionMs += (tii3 - tii2) / 1_000_000.0;
            }

            if (delayedContacts == null) {
                narrowChecks += collisionManager.contactCount.get();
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
            }
            int substepAabbPassed = (int) (narrowStats & CollisionPipeline.NARROW_STAT_MASK);
            int substepResolved = (int) ((narrowStats >>> CollisionPipeline.NARROW_STAT_BITS)
                    & CollisionPipeline.NARROW_STAT_MASK);
            int substepCertificateSkipped = (int) (narrowStats >>> (CollisionPipeline.NARROW_STAT_BITS * 2));
            narrowAabbPassed += substepAabbPassed;
            narrowResolved += substepResolved;
            narrowCertificateSkipped += substepCertificateSkipped;

            if (detailedTimings) softCollisionMs += substepSoftNs / 1_000_000.0;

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
            if (detailedTimings) mcCollisionMs += substepEnvironmentNs / 1_000_000.0;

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
                        substepColorNs, substepSoftNs, substepEnvironmentNs,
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
        double postUpdateMs = detailedTimings ? (t4 - t3) / 1_000_000.0 : 0.0;

        double[] timings = new double[TIMING_COUNT];
        if (detailedTimings) timings[2] = internalForceMs;
        if (detailedTimings) {
            timings[3] = globalSAPMs;
            timings[4] = dyeCollisionMs;
            timings[5] = softCollisionMs;
            timings[6] = mcCollisionMs;
            timings[7] = postUpdateMs;
            // Worker durations overlap each other and are included in environment wall time.
            long renderSnapshotNs = 0L;
            for (long ns : snapshotNsByVehicle) renderSnapshotNs += ns;
            timings[RENDER_SNAPSHOT_MS] = renderSnapshotNs / 1_000_000.0;
            timings[9] = candidateGenerationMs;
            timings[12] = colorMs;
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
        if (detailedTimings) {
            timings[42] = refitNodeBoundsMs;
            timings[43] = refitNodeChunkBoundsMs;
            timings[44] = refitChunkSapMs;
            timings[45] = refitLocalSapsMs;
            timings[46] = refitTriangleBoundsMs;
            timings[47] = refitMeshletBoundsMs;
            timings[48] = refitLocalKeyFillMs;
            timings[49] = refitLocalSortMs;
            timings[50] = refitLocalPrefixMs;
        }
        timings[51] = lastCandidateTaskCount;
        if (detailedTimings) {
            timings[52] = candidateParallelMs;
            timings[53] = candidateMergeMs;
        }
        timings[54] = lastNodeChunkCount;
        timings[55] = lastInflatedNodeChunkCount;
        timings[56] = lastMaxNodeChunkInflation;
        timings[57] = lastMeshletCount;
        timings[58] = lastInflatedMeshletCount;
        timings[59] = lastMaxMeshletInflation;
        timings[19] = collisionManager.activeBatchCount;
        int largestBatch = 0;
        for (int batch = 0; batch < collisionManager.activeBatchCount; batch++) {
            int size = collisionManager.batchSize[batch];
            timings[21 + batch] = size;
            if (size > largestBatch) largestBatch = size;
        }
        timings[20] = largestBatch;
        return new StepResult(preparedStep, timings, System.nanoTime());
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
        timings[8] = (System.nanoTime() - commitStartedNanos) / 1_000_000.0;
        timings[1] = result.preparedStep().mcWorldScanMs();
        timings[0] = (result.finishedNanos() - result.preparedStep().startedNanos()) / 1_000_000.0
                + timings[8];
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

    private int configureCandidateTasks(List<SoftBodyVehicle> activeVehicles) {
        int totalMeshlets = 0;
        for (SoftBodyVehicle vehicle : activeVehicles) {
            CollisionPipeline.clearCandidateStats(vehicle);
            totalMeshlets += vehicle.collisionChunks.triangleMeshletCount();
        }
        int meshletsPerTask = candidateMeshletsPerTask(totalMeshlets,
                Runtime.getRuntime().availableProcessors());

        int taskCount = 0;
        for (SoftBodyVehicle vehicle : activeVehicles) {
            int meshletCount = vehicle.collisionChunks.triangleMeshletCount();
            taskCount += (meshletCount + meshletsPerTask - 1) / meshletsPerTask;
        }
        ensureCandidateTaskCapacity(taskCount);

        int task = 0;
        for (SoftBodyVehicle vehicle : activeVehicles) {
            int meshletCount = vehicle.collisionChunks.triangleMeshletCount();
            for (int start = 0; start < meshletCount; start += meshletsPerTask) {
                candidateTaskVehicles[task] = vehicle;
                candidateTaskMeshletStarts[task] = start;
                candidateTaskMeshletEnds[task] = Math.min(meshletCount,
                        start + meshletsPerTask);
                task++;
            }
        }
        return taskCount;
    }

    /**
     * Chooses how many meshlets one candidate task covers. The target is a small
     * multiple of the processor count, so an uneven tail can still occupy the
     * whole pool; the result is then clamped to keep a task above the measured
     * per-task scheduling overhead and below the coarse ranges that were
     * measured to lose candidate time.
     */
    static int candidateMeshletsPerTask(int totalMeshlets, int processors) {
        int targetTasks = Math.max(1, processors) * CANDIDATE_TASKS_PER_PROCESSOR;
        int perTask = (totalMeshlets + targetTasks - 1) / targetTasks;
        return Math.max(CANDIDATE_MIN_MESHLETS_PER_TASK,
                Math.min(CANDIDATE_MAX_MESHLETS_PER_TASK, perTask));
    }

    private void ensureCandidateTaskCapacity(int required) {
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

    private static boolean isRenderSnapshotBoundary(int completedSubSteps, int totalSubSteps) {
        return completedSubSteps == totalSubSteps
                || completedSubSteps % RENDER_SNAPSHOT_SUBSTEP_INTERVAL == 0;
    }

    private static int renderSnapshotIndexFor(int completedSubSteps) {
        return Math.ceilDiv(completedSubSteps, RENDER_SNAPSHOT_SUBSTEP_INTERVAL);
    }

    private boolean canUseIsolatedVehicleBlocks(List<SoftBodyVehicle> activeVehicles,
                                                int subSteps,
                                                StageHook diagnostics) {
        return isolatedVehicleBlocksEnabled
                && activeVehicles.size() > 1
                && subSteps > 0
                && delayedContacts == null
                && diagnostics == null
                && !eventTrace.enabled()
                && !eventTrace.automatic()
                && !collisionPipeline.requiresContactColoring()
                && collisionPipeline.bufferedVelocityHook == null
                && !collisionPipeline.hasContactDiagnostics();
    }

    private void ensureIsolatedWorkspaceCapacity(int required) {
        if (required <= isolatedWorkspaces.length) return;
        int oldCapacity = isolatedWorkspaces.length;
        isolatedWorkspaces = Arrays.copyOf(isolatedWorkspaces, required);
        for (int i = oldCapacity; i < required; i++) {
            isolatedWorkspaces[i] = new IsolatedVehicleWorkspace(voxelSnapshot);
        }
    }

    private StepResult simulateIsolatedOrMixedBlocks(PreparedStep preparedStep, boolean detailedTimings) {
        List<SoftBodyVehicle> activeVehicles = preparedStep.activeVehicles();
        List<PhysicsRenderTimeline.Writer> renderWriters = preparedStep.renderWriters();
        int vehicleCount = activeVehicles.size();
        double dt = preparedStep.dt();
        int subSteps = preparedStep.subSteps();
        float subDt = (float) (dt / subSteps);
        float plasticRelaxation = 1.0f;
        int broadphaseRate = 10;

        ensureIsolatedWorkspaceCapacity(vehicleCount);
        for (int i = 0; i < vehicleCount; i++) {
            isolatedWorkspaces[i].resetStepMetrics();
        }
        ElectricSnapshot[] electricSnapshots = preparedStep.electricSnapshots()
                .toArray(new ElectricSnapshot[0]);

        double coupledInternalForceMs = 0.0, coupledCandidateMs = 0.0;
        double coupledSoftMs = 0.0, coupledEnvMs = 0.0;
        double candidateParallelMs = 0.0, candidateMergeMs = 0.0;
        int lastCandidateTaskCount = 0;
        double refitNodeBoundsMs = 0.0, refitNodeChunkBoundsMs = 0.0, refitChunkSapMs = 0.0;
        double refitLocalSapsMs = 0.0, refitTriangleBoundsMs = 0.0, refitMeshletBoundsMs = 0.0;
        double refitLocalKeyFillMs = 0.0, refitLocalSortMs = 0.0, refitLocalPrefixMs = 0.0;
        long narrowChecks = 0L, narrowAabbPassed = 0L, narrowResolved = 0L, narrowCertificateSkipped = 0L;
        int lastSapHits = 0, lastCandidatesStored = 0, lastCandidatesDropped = 0;
        int lastChunkPairTests = 0, lastChunkPairOverlaps = 0, lastChunkPairProductive = 0;
        long lastFinePairTests = 0L;
        int lastNodeChunkCount = 0, lastInflatedNodeChunkCount = 0;
        int lastMeshletCount = 0, lastInflatedMeshletCount = 0;
        double lastMaxNodeChunkInflation = 1.0, lastMaxMeshletInflation = 1.0;

        // Pass 0: substep 0 internal forces + initial broadphase refit in parallel across all vehicles.
        IntStream.range(0, vehicleCount).parallel().forEach(i -> {
            SoftBodyVehicle vehicle = activeVehicles.get(i);
            vehicle.physicsEventTraceEnabled = false;
            IsolatedVehicleWorkspace ws = isolatedWorkspaces[i];
            long t0 = detailedTimings ? System.nanoTime() : 0L;
            vehicle.solveInternalForces(subDt, plasticRelaxation, electricSnapshots[i]);
            long t1 = detailedTimings ? System.nanoTime() : 0L;
            vehicle.collisionChunks.refit(subDt * broadphaseRate, detailedTimings);
            long t2 = detailedTimings ? System.nanoTime() : 0L;
            if (detailedTimings) {
                ws.internalNs += t1 - t0;
                ws.refitNs += t2 - t1;
            }
        });

        boolean[] isolated = new boolean[vehicleCount];
        int[] isolatedIndices = new int[vehicleCount];
        int[] coupledIndices = new int[vehicleCount];
        List<SoftBodyVehicle> coupledVehicles = new ArrayList<>(vehicleCount);

        for (int blockStart = 0; blockStart < subSteps; blockStart += broadphaseRate) {
            int blockEnd = Math.min(subSteps, blockStart + broadphaseRate);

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

            Arrays.fill(isolated, true);
            for (int i = 0; i < vehicleCount; i++) {
                CollisionChunkIndex ci = activeVehicles.get(i).collisionChunks;
                for (int j = i + 1; j < vehicleCount; j++) {
                    CollisionChunkIndex cj = activeVehicles.get(j).collisionChunks;
                    if (ci.meshletsOverlapVehicleNodes(cj) || cj.meshletsOverlapVehicleNodes(ci)) {
                        isolated[i] = false;
                        isolated[j] = false;
                    }
                }
            }

            int isolatedCount = 0;
            int coupledCount = 0;
            coupledVehicles.clear();
            for (int i = 0; i < vehicleCount; i++) {
                if (isolated[i]) {
                    isolatedIndices[isolatedCount++] = i;
                } else {
                    coupledIndices[coupledCount++] = i;
                    coupledVehicles.add(activeVehicles.get(i));
                }
            }

            final int bStart = blockStart;
            final int bEnd = blockEnd;
            if (isolatedCount > 0) {
                IntStream.range(0, isolatedCount).parallel().forEach(slot -> {
                    int idx = isolatedIndices[slot];
                    runIsolatedVehicleBlock(
                            activeVehicles.get(idx),
                            renderWriters.get(idx),
                            electricSnapshots,
                            idx,
                            isolatedWorkspaces[idx],
                            bStart, bEnd, subSteps, broadphaseRate,
                            dt, subDt, plasticRelaxation, detailedTimings);
                });
            }

            if (coupledCount > 0) {
                collisionManager.clearContacts();
                long candStarted = detailedTimings ? System.nanoTime() : 0L;
                int candidateTaskCount = configureCandidateTasks(coupledVehicles);
                IntStream.range(0, candidateTaskCount).parallel().forEach(task ->
                        collisionPipeline.generateChunkCollisionCandidates(
                                candidateTaskVehicles[task], coupledVehicles,
                                candidateTaskMeshletStarts[task], candidateTaskMeshletEnds[task],
                                candidateTaskBuffers[task]));
                long candParallelDone = detailedTimings ? System.nanoTime() : 0L;
                for (int task = 0; task < candidateTaskCount; task++) {
                    CollisionCandidateBuffer buffer = candidateTaskBuffers[task];
                    int stored = collisionManager.appendContacts(buffer);
                    CollisionPipeline.applyCandidateStats(
                            buffer, stored, buffer.dropped + buffer.count - stored);
                }
                long candFinished = detailedTimings ? System.nanoTime() : 0L;
                lastCandidateTaskCount = candidateTaskCount;
                if (detailedTimings) {
                    candidateParallelMs += (candParallelDone - candStarted) / 1_000_000.0;
                    candidateMergeMs += (candFinished - candParallelDone) / 1_000_000.0;
                    coupledCandidateMs += (candFinished - candStarted) / 1_000_000.0;
                }

                for (int s = blockStart; s < blockEnd; s++) {
                    if (s > blockStart) {
                        if (s % ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL == 0) {
                            for (int slot = 0; slot < coupledCount; slot++) {
                                int idx = coupledIndices[slot];
                                electricSnapshots[idx] = activeVehicles.get(idx).electrics.snapshot();
                            }
                        }
                        long ti1 = detailedTimings ? System.nanoTime() : 0L;
                        IntStream.range(0, coupledCount).parallel().forEach(slot -> {
                            int idx = coupledIndices[slot];
                            activeVehicles.get(idx).solveInternalForces(
                                    subDt, plasticRelaxation, electricSnapshots[idx]);
                        });
                        if (detailedTimings) coupledInternalForceMs += (System.nanoTime() - ti1) / 1_000_000.0;
                    }

                    narrowChecks += collisionManager.contactCount.get();
                    collisionManager.sweptResolvedCount.set(0);
                    long softStart = detailedTimings ? System.nanoTime() : 0L;
                    long narrowStats = collisionPipeline.solveSoftBodyContacts(coupledVehicles, subDt);
                    if (detailedTimings) coupledSoftMs += (System.nanoTime() - softStart) / 1_000_000.0;
                    narrowAabbPassed += (int) (narrowStats & CollisionPipeline.NARROW_STAT_MASK);
                    narrowResolved += (int) ((narrowStats >>> CollisionPipeline.NARROW_STAT_BITS)
                            & CollisionPipeline.NARROW_STAT_MASK);
                    narrowCertificateSkipped += (int) (narrowStats >>> (CollisionPipeline.NARROW_STAT_BITS * 2));

                    long envStart = detailedTimings ? System.nanoTime() : 0L;
                    int completedSubSteps = s + 1;
                    if (isRenderSnapshotBoundary(completedSubSteps, subSteps)) {
                        int snapshotIndex = renderSnapshotIndexFor(completedSubSteps);
                        long offsetNs = Math.round((double) completedSubSteps / subSteps * dt * 1_000_000_000.0);
                        IntStream.range(0, coupledCount).parallel().forEach(slot -> {
                            int idx = coupledIndices[slot];
                            SoftBodyVehicle vehicle = activeVehicles.get(idx);
                            collisionPipeline.solveEnvironmentCollisions(vehicle, subDt);
                            long snapStart = detailedTimings ? System.nanoTime() : 0L;
                            NodeContainer nodes = vehicle.nodes;
                            renderWriters.get(idx).publish(snapshotIndex, offsetNs,
                                    nodes.posX, nodes.posY, nodes.posZ, nodes.velX, nodes.velY, nodes.velZ);
                            if (detailedTimings) isolatedWorkspaces[idx].snapshotNs += System.nanoTime() - snapStart;
                        });
                    } else {
                        IntStream.range(0, coupledCount).parallel().forEach(slot ->
                                collisionPipeline.solveEnvironmentCollisions(
                                        activeVehicles.get(coupledIndices[slot]), subDt));
                    }
                    if (detailedTimings) coupledEnvMs += (System.nanoTime() - envStart) / 1_000_000.0;
                }

                if (blockEnd < subSteps) {
                    boolean refreshElectrics = blockEnd % ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL == 0;
                    IntStream.range(0, coupledCount).parallel().forEach(slot -> {
                        int idx = coupledIndices[slot];
                        SoftBodyVehicle vehicle = activeVehicles.get(idx);
                        if (refreshElectrics) {
                            electricSnapshots[idx] = vehicle.electrics.snapshot();
                        }
                        long t0 = detailedTimings ? System.nanoTime() : 0L;
                        vehicle.solveInternalForces(subDt, plasticRelaxation, electricSnapshots[idx]);
                        long t1 = detailedTimings ? System.nanoTime() : 0L;
                        vehicle.collisionChunks.refit(subDt * broadphaseRate, detailedTimings);
                        long t2 = detailedTimings ? System.nanoTime() : 0L;
                        if (detailedTimings) {
                            isolatedWorkspaces[idx].internalNs += t1 - t0;
                            isolatedWorkspaces[idx].refitNs += t2 - t1;
                        }
                    });
                }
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
        }

        long maxIsolatedInternalNs = 0L, maxIsolatedRefitNs = 0L, maxIsolatedCandNs = 0L;
        long maxIsolatedSoftNs = 0L, maxIsolatedEnvNs = 0L, totalSnapshotNs = 0L;
        for (int i = 0; i < vehicleCount; i++) {
            IsolatedVehicleWorkspace ws = isolatedWorkspaces[i];
            narrowChecks += ws.narrowChecks;
            narrowAabbPassed += ws.narrowAabbPassed;
            narrowResolved += ws.narrowResolved;
            narrowCertificateSkipped += ws.narrowCertificateSkipped;
            if (detailedTimings) {
                if (ws.internalNs > maxIsolatedInternalNs) maxIsolatedInternalNs = ws.internalNs;
                if (ws.refitNs > maxIsolatedRefitNs) maxIsolatedRefitNs = ws.refitNs;
                if (ws.candidateNs > maxIsolatedCandNs) maxIsolatedCandNs = ws.candidateNs;
                if (ws.softNs > maxIsolatedSoftNs) maxIsolatedSoftNs = ws.softNs;
                if (ws.envNs > maxIsolatedEnvNs) maxIsolatedEnvNs = ws.envNs;
                totalSnapshotNs += ws.snapshotNs;
            }
        }

        long t3 = detailedTimings ? System.nanoTime() : 0L;
        activeVehicles.parallelStream().forEach(vehicle -> {
            vehicle.updateLocalOriginCache();
            vehicle.updateBeamPrecompression(dt);
            vehicle.sampleMotion(dt);
        });
        long t4 = detailedTimings ? System.nanoTime() : 0L;
        double postUpdateMs = detailedTimings ? (t4 - t3) / 1_000_000.0 : 0.0;

        double[] timings = new double[TIMING_COUNT];
        if (detailedTimings) {
            timings[2] = coupledInternalForceMs + maxIsolatedInternalNs / 1_000_000.0;
            timings[3] = maxIsolatedRefitNs / 1_000_000.0;
            double totalCandidateMs = coupledCandidateMs + maxIsolatedCandNs / 1_000_000.0;
            timings[4] = totalCandidateMs;
            timings[5] = coupledSoftMs + maxIsolatedSoftNs / 1_000_000.0;
            timings[6] = coupledEnvMs + maxIsolatedEnvNs / 1_000_000.0;
            timings[7] = postUpdateMs;
            timings[RENDER_SNAPSHOT_MS] = totalSnapshotNs / 1_000_000.0;
            timings[9] = totalCandidateMs;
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
        return new StepResult(preparedStep, timings, System.nanoTime());
    }

    private void runIsolatedVehicleBlock(SoftBodyVehicle vehicle,
                                         PhysicsRenderTimeline.Writer renderWriter,
                                         ElectricSnapshot[] electricSnapshots,
                                         int vehicleIndex,
                                         IsolatedVehicleWorkspace ws,
                                         int blockStart,
                                         int blockEnd,
                                         int subSteps,
                                         int broadphaseRate,
                                         double dt,
                                         float subDt,
                                         float plasticRelaxation,
                                         boolean detailedTimings) {
        long tCand = detailedTimings ? System.nanoTime() : 0L;
        ws.collisionManager.clearContacts();
        ws.collisionPipeline.generateSelfChunkCollisionCandidates(vehicle, ws.candidateBuffer);
        int stored = ws.collisionManager.appendContacts(ws.candidateBuffer);
        CollisionPipeline.clearCandidateStats(vehicle);
        CollisionPipeline.applyCandidateStats(
                ws.candidateBuffer, stored, ws.candidateBuffer.dropped + ws.candidateBuffer.count - stored);
        if (detailedTimings) ws.candidateNs += System.nanoTime() - tCand;

        ElectricSnapshot electricSnapshot = electricSnapshots[vehicleIndex];
        for (int s = blockStart; s < blockEnd; s++) {
            if (s > blockStart) {
                if (s % ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL == 0) {
                    electricSnapshot = vehicle.electrics.snapshot();
                    electricSnapshots[vehicleIndex] = electricSnapshot;
                }
                long tInt = detailedTimings ? System.nanoTime() : 0L;
                vehicle.solveInternalForces(subDt, plasticRelaxation, electricSnapshot);
                if (detailedTimings) ws.internalNs += System.nanoTime() - tInt;
            }

            ws.narrowChecks += ws.collisionManager.contactCount.get();
            ws.collisionManager.sweptResolvedCount.set(0);
            long tSoft = detailedTimings ? System.nanoTime() : 0L;
            long narrowStats = ws.collisionPipeline.solveSelfBodyContacts(vehicle, subDt);
            if (detailedTimings) ws.softNs += System.nanoTime() - tSoft;
            ws.narrowAabbPassed += (int) (narrowStats & CollisionPipeline.NARROW_STAT_MASK);
            ws.narrowResolved += (int) ((narrowStats >>> CollisionPipeline.NARROW_STAT_BITS)
                    & CollisionPipeline.NARROW_STAT_MASK);
            ws.narrowCertificateSkipped += (int) (narrowStats >>> (CollisionPipeline.NARROW_STAT_BITS * 2));

            long tEnv = detailedTimings ? System.nanoTime() : 0L;
            ws.collisionPipeline.solveEnvironmentCollisions(vehicle, subDt);
            int completedSubSteps = s + 1;
            if (isRenderSnapshotBoundary(completedSubSteps, subSteps)) {
                int snapshotIndex = renderSnapshotIndexFor(completedSubSteps);
                long offsetNs = Math.round((double) completedSubSteps / subSteps * dt * 1_000_000_000.0);
                long tSnap = detailedTimings ? System.nanoTime() : 0L;
                NodeContainer nodes = vehicle.nodes;
                renderWriter.publish(snapshotIndex, offsetNs,
                        nodes.posX, nodes.posY, nodes.posZ, nodes.velX, nodes.velY, nodes.velZ);
                if (detailedTimings) ws.snapshotNs += System.nanoTime() - tSnap;
            }
            if (detailedTimings) ws.envNs += System.nanoTime() - tEnv;
        }

        if (blockEnd < subSteps) {
            if (blockEnd % ELECTRIC_SNAPSHOT_SUBSTEP_INTERVAL == 0) {
                electricSnapshot = vehicle.electrics.snapshot();
                electricSnapshots[vehicleIndex] = electricSnapshot;
            }
            long t0 = detailedTimings ? System.nanoTime() : 0L;
            vehicle.solveInternalForces(subDt, plasticRelaxation, electricSnapshot);
            long t1 = detailedTimings ? System.nanoTime() : 0L;
            vehicle.collisionChunks.refit(subDt * broadphaseRate, detailedTimings);
            long t2 = detailedTimings ? System.nanoTime() : 0L;
            if (detailedTimings) {
                ws.internalNs += t1 - t0;
                ws.refitNs += t2 - t1;
            }
        }
    }

    private static final class IsolatedVehicleWorkspace {
        final SoftBodyCollisionManager collisionManager;
        final CollisionPipeline collisionPipeline;
        final CollisionCandidateBuffer candidateBuffer = new CollisionCandidateBuffer();
        long narrowChecks;
        long narrowAabbPassed;
        long narrowResolved;
        long narrowCertificateSkipped;
        long internalNs;
        long refitNs;
        long candidateNs;
        long softNs;
        long envNs;
        long snapshotNs;

        IsolatedVehicleWorkspace(VoxelSnapshot voxelSnapshot) {
            this.collisionManager = new SoftBodyCollisionManager(false);
            this.collisionPipeline = new CollisionPipeline(
                    voxelSnapshot, collisionManager, CollisionPipeline.SoftContactMode.BUFFERED_SERIAL);
        }

        void resetStepMetrics() {
            narrowChecks = 0L;
            narrowAabbPassed = 0L;
            narrowResolved = 0L;
            narrowCertificateSkipped = 0L;
            internalNs = 0L;
            refitNs = 0L;
            candidateNs = 0L;
            softNs = 0L;
            envNs = 0L;
            snapshotNs = 0L;
        }
    }
}
