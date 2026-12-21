package me.mzy.tawami.simulation.physics;

import jdk.jfr.Category;
import jdk.jfr.Event;
import jdk.jfr.EventType;
import jdk.jfr.Label;
import jdk.jfr.Name;
import jdk.jfr.StackTrace;

/** Marks preparation through worker completion, with collection timings added after the join. */
@Name(PhysicsStepEvent.NAME)
@Label("Tawami Physics Step")
@Category({"Tawami", "Physics"})
@StackTrace(false)
final class PhysicsStepEvent extends Event {
    static final String NAME = "tawami.PhysicsStep";
    private static final boolean REQUESTED = Boolean.getBoolean("tawami.physicsStepJfr");
    private static final EventType TYPE = REQUESTED ? EventType.getEventType(PhysicsStepEvent.class) : null;

    @Label("Total (ms)") double totalMillis;
    @Label("Preparation (ms)") double preparationMillis;
    @Label("Internal Forces (ms)") double internalMillis;
    @Label("Broadphase (ms)") double broadphaseMillis;
    @Label("Soft Contacts (ms)") double softContactsMillis;
    @Label("Terrain Contacts (ms)") double terrainContactsMillis;
    @Label("Render Snapshot (ms)") double renderSnapshotMillis;
    @Label("Barrier Wait (ms)") double waitMillis;
    @Label("Publication (ms)") double publicationMillis;
    int vehicles;
    long candidateChecks;
    long contactResponses;
    long droppedCandidates;

    static boolean recording() {
        return REQUESTED && TYPE.isEnabled();
    }

    void finish(AsyncPhysicsScheduler.Completion completion, int vehicleCount) {
        double[] timings = completion.timings();
        totalMillis = timings[0];
        preparationMillis = completion.preparationMs();
        internalMillis = timings[2];
        broadphaseMillis = timings[3] + timings[4];
        softContactsMillis = timings[5];
        terrainContactsMillis = timings[6];
        renderSnapshotMillis = timings[PhysicsWorld.RENDER_SNAPSHOT_MS];
        waitMillis = completion.waitMs();
        publicationMillis = completion.publicationMs();
        vehicles = vehicleCount;
        candidateChecks = (long) timings[16];
        contactResponses = (long) timings[18];
        droppedCandidates = (long) timings[15];
        commit();
    }
}
