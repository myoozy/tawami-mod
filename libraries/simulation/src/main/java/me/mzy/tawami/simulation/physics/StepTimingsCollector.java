package me.mzy.tawami.simulation.physics;

import java.util.List;

/**
 * Shared step timing slot definitions and per-step metric aggregation for
 * {@link PhysicsWorld} and {@link VehicleIslandStepper}.
 */
final class StepTimingsCollector {
    static final int TOTAL_MS = 0;
    static final int WORLD_SCAN_MS = 1;
    static final int INTERNAL_FORCE_MS = 2;
    static final int REFIT_MS = 3;
    static final int BROADPHASE_CANDIDATE_MS = 4;
    static final int SOFT_COLLISION_MS = 5;
    static final int ENVIRONMENT_MS = 6;
    static final int POST_UPDATE_MS = 7;
    static final int COMMIT_MS = 8;
    static final int CANDIDATE_GENERATION_MS = 9;
    static final int LAST_SAP_HITS = 13;
    static final int LAST_CANDIDATES_STORED = 14;
    static final int LAST_CANDIDATES_DROPPED = 15;
    static final int NARROW_CHECKS = 16;
    static final int NARROW_AABB_PASSED = 17;
    static final int NARROW_RESOLVED = 18;
    static final int NARROW_CERTIFICATE_SKIPPED = 37;
    static final int LAST_CHUNK_PAIR_TESTS = 38;
    static final int LAST_CHUNK_PAIR_OVERLAPS = 39;
    static final int LAST_FINE_PAIR_TESTS = 40;
    static final int LAST_CHUNK_PAIR_PRODUCTIVE = 41;
    static final int REFIT_NODE_BOUNDS_MS = 42;
    static final int REFIT_NODE_CHUNK_BOUNDS_MS = 43;
    static final int REFIT_CHUNK_SAP_MS = 44;
    static final int REFIT_LOCAL_SAPS_MS = 45;
    static final int REFIT_TRIANGLE_BOUNDS_MS = 46;
    static final int REFIT_MESHLET_BOUNDS_MS = 47;
    static final int REFIT_LOCAL_KEY_FILL_MS = 48;
    static final int REFIT_LOCAL_SORT_MS = 49;
    static final int REFIT_LOCAL_PREFIX_MS = 50;
    static final int LAST_CANDIDATE_TASK_COUNT = 51;
    static final int CANDIDATE_PARALLEL_MS = 52;
    static final int CANDIDATE_MERGE_MS = 53;
    static final int LAST_NODE_CHUNK_COUNT = 54;
    static final int LAST_INFLATED_NODE_CHUNK_COUNT = 55;
    static final int LAST_MAX_NODE_CHUNK_INFLATION = 56;
    static final int LAST_MESHLET_COUNT = 57;
    static final int LAST_INFLATED_MESHLET_COUNT = 58;
    static final int LAST_MAX_MESHLET_INFLATION = 59;

    double internalForceMs;
    double refitMs;
    double broadphaseCandidateMs;
    double candidateGenerationMs;
    double candidateParallelMs;
    double candidateMergeMs;
    double softCollisionMs;
    double environmentMs;
    double postUpdateMs;
    double renderSnapshotMs;

    double refitNodeBoundsMs;
    double refitNodeChunkBoundsMs;
    double refitChunkSapMs;
    double refitLocalSapsMs;
    double refitTriangleBoundsMs;
    double refitMeshletBoundsMs;
    double refitLocalKeyFillMs;
    double refitLocalSortMs;
    double refitLocalPrefixMs;

    long narrowChecks;
    long narrowAabbPassed;
    long narrowResolved;
    long narrowCertificateSkipped;

    int lastSapHits;
    int lastCandidatesStored;
    int lastCandidatesDropped;
    int lastChunkPairTests;
    int lastChunkPairOverlaps;
    int lastChunkPairProductive;
    long lastFinePairTests;
    int lastCandidateTaskCount;

    int lastNodeChunkCount;
    int lastInflatedNodeChunkCount;
    int lastMeshletCount;
    int lastInflatedMeshletCount;
    double lastMaxNodeChunkInflation = 1.0;
    double lastMaxMeshletInflation = 1.0;

    static void assignGlobalNodeOffsets(List<SoftBodyVehicle> activeVehicles) {
        int activeOffset = 0;
        for (SoftBodyVehicle vehicle : activeVehicles) {
            if (vehicle.nodes.count > SoftBodyCollisionManager.MAX_GLOBAL_NODES - activeOffset) {
                throw new IllegalStateException("Total vehicle node count exceeds collision capacity "
                        + SoftBodyCollisionManager.MAX_GLOBAL_NODES);
            }
            vehicle.globalNodeOffset = activeOffset;
            activeOffset += vehicle.nodes.count;
        }
    }

    void collectRefitMetrics(List<SoftBodyVehicle> activeVehicles, boolean detailedTimings) {
        lastNodeChunkCount = 0;
        lastInflatedNodeChunkCount = 0;
        lastMeshletCount = 0;
        lastInflatedMeshletCount = 0;
        lastMaxNodeChunkInflation = 1.0;
        lastMaxMeshletInflation = 1.0;
        for (SoftBodyVehicle vehicle : activeVehicles) {
            CollisionChunkIndex chunks = vehicle.collisionChunks;
            if (detailedTimings) {
                refitNodeBoundsMs += chunks.refitNodeBoundsNanos / 1_000_000.0;
                refitNodeChunkBoundsMs += chunks.refitNodeChunkBoundsNanos / 1_000_000.0;
                refitChunkSapMs += chunks.refitChunkSapNanos / 1_000_000.0;
                refitLocalSapsMs += chunks.refitLocalSapsNanos / 1_000_000.0;
                refitLocalKeyFillMs += chunks.refitLocalKeyFillNanos / 1_000_000.0;
                refitLocalSortMs += chunks.refitLocalSortNanos / 1_000_000.0;
                refitLocalPrefixMs += chunks.refitLocalPrefixNanos / 1_000_000.0;
                refitTriangleBoundsMs += chunks.refitTriangleBoundsNanos / 1_000_000.0;
                refitMeshletBoundsMs += chunks.refitMeshletBoundsNanos / 1_000_000.0;
            }
            lastNodeChunkCount += chunks.regroupableNodeChunkCount();
            lastInflatedNodeChunkCount += chunks.stretchedNodeChunkCount();
            lastMeshletCount += chunks.regroupableMeshletCount();
            lastInflatedMeshletCount += chunks.stretchedMeshletCount();
            lastMaxNodeChunkInflation = Math.max(lastMaxNodeChunkInflation, chunks.maxNodeChunkSpanRatio());
            lastMaxMeshletInflation = Math.max(lastMaxMeshletInflation, chunks.maxMeshletSpanRatio());
        }
    }

    void collectCandidateMetrics(List<SoftBodyVehicle> activeVehicles) {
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
    }

    double[] toArray(boolean detailedTimings) {
        double[] timings = new double[PhysicsWorld.TIMING_COUNT];
        if (detailedTimings) {
            timings[INTERNAL_FORCE_MS] = internalForceMs;
            timings[REFIT_MS] = refitMs;
            timings[BROADPHASE_CANDIDATE_MS] = broadphaseCandidateMs;
            timings[SOFT_COLLISION_MS] = softCollisionMs;
            timings[ENVIRONMENT_MS] = environmentMs;
            timings[POST_UPDATE_MS] = postUpdateMs;
            timings[PhysicsWorld.RENDER_SNAPSHOT_MS] = renderSnapshotMs;
            timings[CANDIDATE_GENERATION_MS] = candidateGenerationMs;
            timings[REFIT_NODE_BOUNDS_MS] = refitNodeBoundsMs;
            timings[REFIT_NODE_CHUNK_BOUNDS_MS] = refitNodeChunkBoundsMs;
            timings[REFIT_CHUNK_SAP_MS] = refitChunkSapMs;
            timings[REFIT_LOCAL_SAPS_MS] = refitLocalSapsMs;
            timings[REFIT_TRIANGLE_BOUNDS_MS] = refitTriangleBoundsMs;
            timings[REFIT_MESHLET_BOUNDS_MS] = refitMeshletBoundsMs;
            timings[REFIT_LOCAL_KEY_FILL_MS] = refitLocalKeyFillMs;
            timings[REFIT_LOCAL_SORT_MS] = refitLocalSortMs;
            timings[REFIT_LOCAL_PREFIX_MS] = refitLocalPrefixMs;
            timings[CANDIDATE_PARALLEL_MS] = candidateParallelMs;
            timings[CANDIDATE_MERGE_MS] = candidateMergeMs;
        }
        timings[LAST_SAP_HITS] = lastSapHits;
        timings[LAST_CANDIDATES_STORED] = lastCandidatesStored;
        timings[LAST_CANDIDATES_DROPPED] = lastCandidatesDropped;
        timings[NARROW_CHECKS] = narrowChecks;
        timings[NARROW_AABB_PASSED] = narrowAabbPassed;
        timings[NARROW_RESOLVED] = narrowResolved;
        timings[NARROW_CERTIFICATE_SKIPPED] = narrowCertificateSkipped;
        timings[LAST_CHUNK_PAIR_TESTS] = lastChunkPairTests;
        timings[LAST_CHUNK_PAIR_OVERLAPS] = lastChunkPairOverlaps;
        timings[LAST_FINE_PAIR_TESTS] = lastFinePairTests;
        timings[LAST_CHUNK_PAIR_PRODUCTIVE] = lastChunkPairProductive;
        timings[LAST_CANDIDATE_TASK_COUNT] = lastCandidateTaskCount;
        timings[LAST_NODE_CHUNK_COUNT] = lastNodeChunkCount;
        timings[LAST_INFLATED_NODE_CHUNK_COUNT] = lastInflatedNodeChunkCount;
        timings[LAST_MAX_NODE_CHUNK_INFLATION] = lastMaxNodeChunkInflation;
        timings[LAST_MESHLET_COUNT] = lastMeshletCount;
        timings[LAST_INFLATED_MESHLET_COUNT] = lastInflatedMeshletCount;
        timings[LAST_MAX_MESHLET_INFLATION] = lastMaxMeshletInflation;
        return timings;
    }
}
