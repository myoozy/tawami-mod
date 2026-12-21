package me.mzy.tawami.simulation.physics;

import java.util.Locale;
import jdk.jfr.Event;
import jdk.jfr.Name;

/**
 * Optional allocation-free substep ring buffer for manually bounded impact-spike diagnosis.
 * A completed capture is formatted only after recording has stopped.
 */
final class PhysicsEventTrace {
    @Name("me.mzy.tawami.PhysicsCaptureAnchor")
    static final class CaptureAnchor extends Event {
        long captureId;
        long monotonicNanos;
        long utcMillis;
    }
    /** Ten seconds at the current 2000 Hz physics rate. */
    private static final int DEFAULT_CAPACITY = 20_000;

    private final int capacity;
    private final long[] stepIds, tickStepIds, tickEndNanos;
    private final int[] tickVehicles;
    private final double[] tickWaitMs;
    private final double[][] tickTimings;
    private long captureId, anchorNanos, anchorUtcMillis, currentStepId, nextStepId, tickCount;
    private int tickWriteIndex, tickSize;
    private final int[] tickCandidatePeak, tickParallelSubsteps;
    private int currentCandidatePeak, currentParallelSubsteps;
    private boolean automatic, automaticReady;
    private long startedNanos, triggerSequence = -1, triggerStep, triggerNanos;
    private int triggerSubstep, triggerResponses;
    private static final int POST_TRIGGER_SAMPLES = 4000;
    private final long[] sequence;
    private final int[] substep;
    private final long[] totalNs;
    private final long[] internalNs;
    private final long[] breakCommitNs;
    private final long[] sapNs;
    private final long[] candidateNs;
    private final long[] colorNs;
    private final long[] softNs;
    private final long[] environmentNs;
    private final int[] contacts;
    private final int[] certificateSkipped;
    private final int[] aabbPassed;
    private final int[] resolved;
    private final int[] sweptResolved;
    private final int[] brokenBeams;
    private final int[] breakGroups;
    private final int[] brokenTriangles;
    private final long[][] internalDetails;

    private boolean available;
    private boolean recording;
    private long nextSequence;
    private int writeIndex;
    private int size;

    PhysicsEventTrace() {
        this(DEFAULT_CAPACITY);
    }

    PhysicsEventTrace(int capacity) {
        this.capacity = capacity;
        stepIds = new long[capacity];
        tickStepIds = new long[capacity];
        tickEndNanos = new long[capacity];
        tickVehicles = new int[capacity];
        tickCandidatePeak = new int[capacity];
        tickParallelSubsteps = new int[capacity];
        tickWaitMs = new double[capacity];
        tickTimings = new double[capacity][PhysicsWorld.TIMING_COUNT];
        sequence = new long[capacity];
        substep = new int[capacity];
        totalNs = new long[capacity];
        internalNs = new long[capacity];
        breakCommitNs = new long[capacity];
        sapNs = new long[capacity];
        candidateNs = new long[capacity];
        colorNs = new long[capacity];
        softNs = new long[capacity];
        environmentNs = new long[capacity];
        contacts = new int[capacity];
        certificateSkipped = new int[capacity];
        aabbPassed = new int[capacity];
        resolved = new int[capacity];
        sweptResolved = new int[capacity];
        brokenBeams = new int[capacity];
        breakGroups = new int[capacity];
        brokenTriangles = new int[capacity];
        internalDetails = new long[InternalForceProfile.METRICS.length][capacity];
    }

    void configure(boolean available) {
        this.available = available;
        recording = false;
        reset();
    }

    boolean start() {
        return start(false);
    }

    boolean start(boolean automatic) {
        if (!available || recording) return false;
        reset();
        this.automatic = automatic;
        captureId = System.currentTimeMillis();
        CaptureAnchor anchor = new CaptureAnchor();
        anchorUtcMillis = System.currentTimeMillis();
        anchorNanos = System.nanoTime();
        startedNanos = anchorNanos;
        if (anchor.isEnabled()) {
            anchor.captureId = captureId;
            anchor.monotonicNanos = anchorNanos;
            anchor.utcMillis = anchorUtcMillis;
            anchor.commit();
        }
        recording = true;
        return true;
    }

    CompletedCapture stop() {
        return stop("manual-stop");
    }

    CompletedCapture stop(String reason) {
        if (!recording) return null;
        recording = false;
        return new CompletedCapture(this, reason, writeIndex, size, nextSequence);
    }

    private void reset() {
        nextSequence = 0L;
        writeIndex = 0;
        size = 0;
        tickWriteIndex = tickSize = 0;
        tickCount = nextStepId = currentStepId = 0;
        triggerSequence = -1;
        triggerStep = triggerNanos = 0;
        triggerSubstep = triggerResponses = 0;
        automaticReady = false;
        currentCandidatePeak = currentParallelSubsteps = 0;
    }

    boolean enabled() {
        return recording;
    }

    boolean available() {
        return available;
    }

    void beginStep() {
        if (recording) {
            currentStepId = ++nextStepId;
            currentCandidatePeak = currentParallelSubsteps = 0;
        }
    }

    boolean automatic() { return recording && automatic; }
    boolean automaticReady() { return automatic() && automaticReady; }
    boolean timedOut(long now) { return automatic() && triggerSequence < 0 && now - startedNanos >= 20_000_000_000L; }

    void observeContact(int tickSubstep, int count, boolean parallel, int interResponses) {
        if (!automatic()) return;
        currentCandidatePeak = Math.max(currentCandidatePeak, count);
        if (parallel) currentParallelSubsteps++;
        if (triggerSequence < 0 && interResponses > 0) {
            triggerSequence = nextSequence;
            triggerStep = currentStepId;
            triggerSubstep = tickSubstep;
            triggerResponses = interResponses;
            triggerNanos = System.nanoTime();
        }
    }

    void completeStep(double[] timings, double waitMs, int vehicles) {
        if (!recording || timings == null || currentStepId == 0) return;
        int index = tickWriteIndex;
        tickStepIds[index] = currentStepId;
        tickEndNanos[index] = System.nanoTime();
        tickVehicles[index] = vehicles;
        tickWaitMs[index] = waitMs;
        tickCandidatePeak[index] = automatic ? currentCandidatePeak : -1;
        tickParallelSubsteps[index] = automatic ? currentParallelSubsteps : -1;
        System.arraycopy(timings, 0, tickTimings[index], 0, Math.min(PhysicsWorld.TIMING_COUNT, timings.length));
        tickWriteIndex = (index + 1) % capacity;
        if (tickSize < capacity) tickSize++;
        tickCount++;
        currentStepId = 0;
    }

    void record(int tickSubstep,
                  long total, long internal, long breakCommit, long sap, long candidate, long color,
                  long soft, long environment, int contactCount, int certSkipped,
                  int passedAabb, int resolvedCount, int sweptResolvedCount, int beamBreaks,
                  int newBreakGroups, int triangleBreaks, InternalForceProfile profile) {
        if (!recording) return;
        if (automaticReady) return;

        int index = writeIndex;
        sequence[index] = nextSequence++;
        stepIds[index] = currentStepId;
        substep[index] = tickSubstep;
        totalNs[index] = total;
        internalNs[index] = internal;
        breakCommitNs[index] = breakCommit;
        sapNs[index] = sap;
        candidateNs[index] = candidate;
        colorNs[index] = color;
        softNs[index] = soft;
        environmentNs[index] = environment;
        contacts[index] = contactCount;
        certificateSkipped[index] = certSkipped;
        aabbPassed[index] = passedAabb;
        resolved[index] = resolvedCount;
        sweptResolved[index] = sweptResolvedCount;
        brokenBeams[index] = beamBreaks;
        breakGroups[index] = newBreakGroups;
        brokenTriangles[index] = triangleBreaks;
        for (int metric = 0; metric < internalDetails.length; metric++) {
            internalDetails[metric][index] = profile == null ? 0L : profile.values[metric];
        }
        writeIndex = (writeIndex + 1) % capacity;
        if (size < capacity) size++;
        if (automatic && triggerSequence >= 0 && nextSequence - triggerSequence > POST_TRIGGER_SAMPLES) {
            automaticReady = true;
        }
    }

    private String formatCsv(String completedTriggerReason, int completedWriteIndex,
                             int completedSize, long completedTotalSamples) {
        StringBuilder output = new StringBuilder(completedSize * 100);
        output.append("[Tawami physics trace] trigger=").append(completedTriggerReason)
                .append(" retained_samples=").append(completedSize)
                .append(" total_samples=").append(completedTotalSamples)
                .append(" schema=3 capture_id=").append(captureId)
                .append(" pid=").append(ProcessHandle.current().pid())
                .append(" anchor_nanos=").append(anchorNanos)
                .append(" anchor_utc_ms=").append(anchorUtcMillis).append('\n');
        if (automatic) output.insert(output.indexOf("\n"), " trigger_step=" + triggerStep
                + " trigger_substep=" + triggerSubstep + " trigger_sequence=" + triggerSequence
                + " trigger_nanos=" + triggerNanos + " trigger_inter_responses=" + triggerResponses);
        output.append("sequence,tick_substep,total_us,internal_us,break_commit_us,sap_us,candidate_us,color_us,")
                .append("soft_us,environment_us,contacts,cert_skip,aabb_passed,resolved,ccd_resolved,")
                .append("broken_beams,new_break_groups,broken_triangles,step_id");
        for (InternalForceProfile.Metric metric : InternalForceProfile.METRICS) {
            output.append(',').append(metric.column);
        }
        output.append('\n');
        int first = (completedWriteIndex - completedSize + capacity) % capacity;
        for (int entry = 0; entry < completedSize; entry++) {
            int index = (first + entry) % capacity;
            output.append(sequence[index]).append(',').append(substep[index]).append(',')
                    .append(micros(totalNs[index])).append(',')
                    .append(micros(internalNs[index])).append(',')
                    .append(micros(breakCommitNs[index])).append(',')
                    .append(micros(sapNs[index])).append(',')
                    .append(micros(candidateNs[index])).append(',')
                    .append(micros(colorNs[index])).append(',')
                    .append(micros(softNs[index])).append(',')
                    .append(micros(environmentNs[index])).append(',')
                    .append(contacts[index]).append(',').append(certificateSkipped[index]).append(',')
                    .append(aabbPassed[index]).append(',').append(resolved[index]).append(',')
                    .append(sweptResolved[index]).append(',')
                    .append(brokenBeams[index]).append(',').append(breakGroups[index]).append(',')
                    .append(brokenTriangles[index]).append(',').append(stepIds[index]);
            for (InternalForceProfile.Metric metric : InternalForceProfile.METRICS) {
                long value = internalDetails[metric.ordinal()][index];
                output.append(',');
                if (metric.nanos) output.append(micros(value));
                else output.append(value);
            }
            output.append('\n');
        }
        return output.toString();
    }

    /**
     * A disarmed capture whose comparatively expensive CSV formatting can run away
     * from both the physics worker and render thread. The owning trace remains
     * immutable after its one-shot capture completes.
     */
    static final class CompletedCapture {
        private final PhysicsEventTrace trace;
        private final String triggerReason;
        private final int writeIndex;
        private final int size;
        private final long totalSamples;

        private CompletedCapture(PhysicsEventTrace trace, String triggerReason, int writeIndex,
                                 int size, long totalSamples) {
            this.trace = trace;
            this.triggerReason = triggerReason;
            this.writeIndex = writeIndex;
            this.size = size;
            this.totalSamples = totalSamples;
        }

        String formatCsv() {
            return trace.formatCsv(triggerReason, writeIndex, size, totalSamples);
        }

        String formatTicksCsv() {
            StringBuilder output = new StringBuilder();
            output.append("schema=3 capture_id=").append(trace.captureId)
                    .append(" pid=").append(ProcessHandle.current().pid())
                    .append(" anchor_nanos=").append(trace.anchorNanos)
                    .append(" anchor_utc_ms=").append(trace.anchorUtcMillis)
                    .append(" retained_ticks=").append(trace.tickSize)
                    .append(" total_ticks=").append(trace.tickCount)
                    .append(" trigger_reason=").append(triggerReason)
                    .append(" trigger_step=").append(trace.triggerStep)
                    .append(" trigger_substep=").append(trace.triggerSubstep)
                    .append(" trigger_sequence=").append(trace.triggerSequence)
                    .append(" trigger_nanos=").append(trace.triggerNanos)
                    .append(" trigger_inter_responses=").append(trace.triggerResponses).append('\n');
            output.append("step_id,end_nanos,vehicles,wait_ms,candidate_peak,parallel_substeps");
            for (int i = 0; i < PhysicsWorld.RENDER_SNAPSHOT_MS; i++) output.append(",timing_").append(i);
            output.append(",renderSnapshot_ms");
            output.append('\n');
            int first = (trace.tickWriteIndex - trace.tickSize + trace.capacity) % trace.capacity;
            for (int i = 0; i < trace.tickSize; i++) {
                int index = (first + i) % trace.capacity;
                output.append(trace.tickStepIds[index]).append(',').append(trace.tickEndNanos[index])
                        .append(',').append(trace.tickVehicles[index]).append(',').append(trace.tickWaitMs[index])
                        .append(',').append(trace.tickCandidatePeak[index]).append(',').append(trace.tickParallelSubsteps[index]);
                for (double value : trace.tickTimings[index]) output.append(',').append(value);
                output.append('\n');
            }
            return output.toString();
        }

        int retainedSamples() {
            return size;
        }
    }

    private static String micros(long nanos) {
        return String.format(Locale.ROOT, "%.3f", nanos / 1_000.0);
    }
}
