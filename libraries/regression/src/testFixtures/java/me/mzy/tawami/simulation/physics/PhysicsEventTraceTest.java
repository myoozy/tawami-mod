package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;
import jdk.jfr.Configuration;
import jdk.jfr.Recording;
import jdk.jfr.consumer.RecordingFile;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.assertEquals;

class PhysicsEventTraceTest {
    @Test
    void headlessHookVisitsJoinedStagesInOrderWithoutEnablingTrace() {
        PhysicsWorld world = new PhysicsWorld();
        var stages = new java.util.ArrayList<Integer>();
        world.stageHook = (vehicles, stage) -> stages.add(stage);
        runStep(world);
        world.stageHook = null;
        runStep(world);
        assertEquals(java.util.List.of(0, 1, 2), stages);
        assertTrue(!world.detailedTimingsEnabled());
    }

    @Test
    void manualCaptureRunsUntilStoppedAndRetainsNewestSamples() {
        PhysicsEventTrace trace = new PhysicsEventTrace(4);
        trace.configure(true);
        assertTrue(trace.start());

        record(trace, 0, 0);
        record(trace, 1, 0);
        record(trace, 2, 3);
        record(trace, 3, 0);
        record(trace, 4, 0);
        assertTrue(trace.enabled());
        PhysicsEventTrace.CompletedCapture capture = trace.stop();

        assertNotNull(capture);
        String dump = capture.formatCsv();
        assertTrue(dump.contains("trigger=manual-stop"));
        assertTrue(dump.contains("retained_samples=4 total_samples=5"));
        assertTrue(dump.contains("sequence,tick_substep"));
        assertTrue(dump.lines().noneMatch(line -> line.startsWith("0,0,")));
        assertTrue(dump.contains("1,1,"));
        assertTrue(dump.contains("4,4,"));
        assertTrue(!trace.enabled());
    }

    @Test
    void disabledTraceCannotStart() {
        PhysicsEventTrace trace = new PhysicsEventTrace(4);
        trace.configure(false);

        assertTrue(!trace.start());
        assertNull(trace.stop());
    }

    @Test
    void completedStepsRemainPairedAfterSubstepWrapAndEmptyCompletion() {
        PhysicsEventTrace trace = new PhysicsEventTrace(4);
        trace.configure(true);
        trace.start();
        trace.completeStep(null, 99, 0);
        trace.beginStep();
        record(trace, 0, 0);
        record(trace, 1, 0);
        double[] timings = new double[PhysicsWorld.TIMING_COUNT];
        timings[PhysicsWorld.RENDER_SNAPSHOT_MS] = 0.125;
        timings[0] = 42;
        trace.completeStep(timings, 3.5, 2);
        trace.beginStep();
        record(trace, 0, 0);
        record(trace, 1, 0);
        record(trace, 2, 0);
        trace.completeStep(timings, 1, 1);
        PhysicsEventTrace.CompletedCapture capture = trace.stop();
        String samples = capture.formatCsv();
        String ticks = capture.formatTicksCsv();
        assertTrue(samples.contains("schema=3 capture_id="));
        assertTrue(samples.contains("retained_samples=4 total_samples=5"));
        assertTrue(ticks.contains(",timing_59,renderSnapshot_ms"));
        assertTrue(ticks.lines().anyMatch(line -> line.endsWith(",0.125")));
        assertTrue(ticks.contains("retained_ticks=2 total_ticks=2"));
        assertTrue(ticks.contains("1,") && ticks.contains(",2,3.5,-1,-1,42.0"));
        assertTrue(ticks.contains("2,") && ticks.contains(",1,1.0,-1,-1,42.0"));
    }

    @Test
    void profileRecordingContainsCaptureAnchor() throws Exception {
        Path file = Files.createTempFile("tawami-anchor-", ".jfr");
        try (Recording recording = new Recording(Configuration.getConfiguration("profile"))) {
            recording.start();
            PhysicsEventTrace trace = new PhysicsEventTrace(4);
            trace.configure(true);
            trace.start();
            String metadata = trace.stop().formatTicksCsv().lines().findFirst().orElseThrow();
            recording.stop();
            recording.dump(file);
            var anchors = RecordingFile.readAllEvents(file).stream()
                    .filter(event -> event.getEventType().getName().equals("me.mzy.tawami.PhysicsCaptureAnchor"))
                    .toList();
            assertTrue(anchors.size() == 1);
            assertTrue(metadata.contains("capture_id=" + anchors.getFirst().getLong("captureId")));
            assertTrue(metadata.contains("anchor_nanos=" + anchors.getFirst().getLong("monotonicNanos")));
        } finally {
            Files.deleteIfExists(file);
        }
    }

    @Test
    void automaticCaptureRetainsFirstResponseAndExactly4000FollowingSamples() {
        PhysicsEventTrace trace = new PhysicsEventTrace(5000);
        trace.configure(true);
        trace.start(true);
        trace.beginStep();
        for (int i = 0; i < 6000; i++) record(trace, i % 100, 0);
        trace.observeContact(0, 2050, true, 0);
        assertTrue(!trace.automaticReady());
        trace.observeContact(1, 2100, true, 2);
        record(trace, 1, 2);
        for (int i = 0; i < 4000; i++) record(trace, i % 100, 0);
        assertTrue(trace.automaticReady());
        record(trace, 2, 0);
        trace.completeStep(new double[60], 1.5, 2);
        var capture = trace.stop("first-inter-response-plus-4000");
        String samples = capture.formatCsv();
        assertTrue(samples.contains("total_samples=10001"));
        assertTrue(samples.contains("trigger_sequence=6000"));
        assertTrue(samples.contains("trigger_inter_responses=2"));
        assertTrue(samples.lines().anyMatch(line -> line.startsWith("6000,1,")));
        assertTrue(capture.formatTicksCsv().contains(",2,1.5,2100,2,"));
        assertTrue(trace.start(true));
        assertTrue(!trace.automaticReady());
        assertTrue(trace.stop().formatCsv().contains("trigger_sequence=-1"));
    }

    @Test
    void noResponseTimesOutWithoutTreatingItAsAContact() {
        PhysicsEventTrace trace = new PhysicsEventTrace(4);
        trace.configure(true);
        trace.start(true);
        assertTrue(trace.timedOut(System.nanoTime() + 21_000_000_000L));
        assertTrue(trace.stop("no-response-timeout").formatCsv().contains("trigger_sequence=-1"));
    }

    @Test
    void physicsWorldDetailedTimingsAreOptInAndAutomaticForEventTrace() throws Exception {
        PhysicsWorld world = new PhysicsWorld();
        assertTrue(!world.detailedTimingsEnabled());
        double[] ordinary = runStep(world);
        assertTrue(ordinary[0] > 0.0, "total tick timing remains available");
        assertEquals(0.0, ordinary[2], "detailed substep timings default to zero");
        assertEquals(0.0, ordinary[3], "detailed broadphase timing defaults to zero");

        world.setDetailedTimingsEnabled(true);
        assertTrue(world.detailedTimingsEnabled());
        double[] manual = runStep(world);
        assertTrue(manual[3] > 0.0, "manual timing opt-in measures the broadphase stage");

        world.setDetailedTimingsEnabled(false);
        Path outputDirectory = Files.createTempDirectory("tawami-trace-timings-");
        try {
            world.configureEventTrace(true, outputDirectory);
            assertTrue(world.toggleEventTrace());
            assertTrue(world.detailedTimingsEnabled(), "recording enables detailed timings automatically");
            double[] traced = runStep(world);
            assertTrue(traced[3] > 0.0, "trace timing includes detailed broadphase measurements");
            assertTrue(!world.toggleEventTrace());
            world.closeEventTrace();
            assertTrue(!world.detailedTimingsEnabled(), "stopping the trace restores the configured setting");
            assertEquals(0.0, runStep(world)[3], "ordinary timing is disabled again after trace capture");
        } finally {
            world.closeEventTrace();
            try (var paths = Files.walk(outputDirectory)) {
                for (Path path : paths.sorted(java.util.Comparator.reverseOrder()).toList()) {
                    Files.deleteIfExists(path);
                }
            }
        }
    }

    private static double[] runStep(PhysicsWorld world) {
        PhysicsWorld.PreparedStep prepared = world.prepareStep(0.0005);
        PhysicsWorld.StepResult result = world.simulatePreparedStep(prepared);
        return world.commitPreparedStep(result);
    }

    private static void record(PhysicsEventTrace trace, int substep, int resolved) {
        trace.record(substep,
                200L, 100L, 0L, 0L, 0L, 0L, 50L, 25L,
                10, 0, 2, resolved, 0, 0, 0, 0, null);
    }
}
