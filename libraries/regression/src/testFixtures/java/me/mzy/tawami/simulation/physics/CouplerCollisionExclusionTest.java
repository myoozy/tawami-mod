package me.mzy.tawami.simulation.physics;

import java.util.List;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class CouplerCollisionExclusionTest {
    private static final float DT = 0.0005f;

    @Test
    void bothAttachedEndpointsSkipSelfContactWithoutChangingAuthoredFlags() {
        for (CollisionPipeline.SoftContactMode mode : CollisionPipeline.SoftContactMode.values()) {
            for (int endpoint = 0; endpoint <= 1; endpoint++) {
                Scene s = scene(mode, 0, endpoint);
                s.manager.recordSeparationCertificate(0, 1.0f, 0, 0, 0, 0, 0, 0, 0, 0, 0);
                s.manager.rememberContactSide(0, -1.0f);
                long stats = s.pipeline.solveSoftBodyContacts(List.of(s.vehicle), DT);
                assertEquals(0L, stats);
                assertEquals(0.01f, s.vehicle.nodes.posZ[endpoint]);
                assertTrue(s.vehicle.nodes.selfCollision[endpoint]);
                assertEquals(0.0f, s.manager.contactSide(0));
                assertFalse(s.manager.separationCertificateStillValid(0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
                assertEquals(1, s.manager.contactCount.get(), "keep the candidate for immediate release handling");
            }
        }
    }

    @Test
    void breakAndResetRestoreContactWithoutRebuildingCandidateList() {
        for (CollisionPipeline.SoftContactMode mode : CollisionPipeline.SoftContactMode.values()) {
            Scene broken = scene(mode, 0, 0);
            broken.pipeline.solveSoftBodyContacts(List.of(broken.vehicle), DT);
            broken.vehicle.couplers.breakByGroup("attachment");
            assertResolved(broken.pipeline.solveSoftBodyContacts(List.of(broken.vehicle), DT));
            assertEquals(1.0f, broken.manager.contactSide(0));
            assertTrue(broken.vehicle.nodes.posZ[0] > 0.01f);

            Scene latching = scene(mode, 0, 0);
            latching.pipeline.solveSoftBodyContacts(List.of(latching.vehicle), DT);
            latching.vehicle.couplers.reset();
            assertEquals(CouplerContainer.LATCHING, latching.vehicle.couplers.state[0]);
            assertResolved(latching.pipeline.solveSoftBodyContacts(List.of(latching.vehicle), DT));

            Scene cleared = scene(mode, 0, 0);
            cleared.pipeline.solveSoftBodyContacts(List.of(cleared.vehicle), DT);
            cleared.vehicle.couplers.clear();
            assertResolved(cleared.pipeline.solveSoftBodyContacts(List.of(cleared.vehicle), DT));
        }
    }

    @Test
    void attachedPointStillCollidesWithAnotherVehicle() {
        for (CollisionPipeline.SoftContactMode mode : CollisionPipeline.SoftContactMode.values()) {
            Scene s = scene(mode, 0, 0);
            SoftBodyVehicle other = new SoftBodyVehicle(null);
            other.globalNodeOffset = 1000;
            other.nodes.count = 3;
            set(other.nodes, 0, 0, 0, 0, 1000);
            set(other.nodes, 1, 1, 0, 0, 1000);
            set(other.nodes, 2, 0, 1, 0, 1000);
            s.manager.clearContacts();
            s.manager.addContact(s.vehicle, 0, other, 0, 1, 2);
            assertResolved(s.pipeline.solveSoftBodyContacts(List.of(s.vehicle, other), DT));
            assertTrue(s.vehicle.nodes.posZ[0] > 0.01f);
        }
    }

    @Test
    void attachingATriangleVertexDoesNotDisableTheWholeTriangle() {
        for (CollisionPipeline.SoftContactMode mode : CollisionPipeline.SoftContactMode.values()) {
            Scene s = scene(mode, 2, 0);
            assertResolved(s.pipeline.solveSoftBodyContacts(List.of(s.vehicle), DT));
            assertTrue(s.vehicle.nodes.posZ[0] > 0.01f);
        }
    }

    @Test
    void onlyTheExclusiveEndpointRegainsSelfContactWhenOnePairIsReleased() {
        for (CollisionPipeline.SoftContactMode mode : CollisionPipeline.SoftContactMode.values()) {
            Scene s = scene(mode, 0, 0);
            var vehicle = s.vehicle;
            var couplers = vehicle.couplers;
            vehicle.nodes.count = 6;
            set(vehicle.nodes, 5, .25f, .25f, .01f, 1);
            couplers.add(spec(null), 1, 5, "second");
            couplers.solveVelocityConstraints(vehicle.nodes, DT);
            assertEquals(CouplerContainer.ATTACHED, couplers.state[1]);
            s.manager.addContact(vehicle, 1, vehicle, 2, 3, 4);
            s.manager.addContact(vehicle, 5, vehicle, 2, 3, 4);
            assertEquals(0L, s.pipeline.solveSoftBodyContacts(List.of(vehicle), DT));

            assertTrue(couplers.toggleLatchGroup("second"));
            couplers.solveVelocityConstraints(vehicle.nodes, DT);
            assertEquals(CouplerContainer.ATTACHED, couplers.state[0]);
            assertEquals(CouplerContainer.RELEASED, couplers.state[1]);
            assertResolved(s.pipeline.solveSoftBodyContacts(List.of(vehicle), DT));
            assertEquals(0.01f, vehicle.nodes.posZ[0]);
            assertEquals(0.01f, vehicle.nodes.posZ[1]);
            assertTrue(vehicle.nodes.posZ[5] > 0.01f);
        }
    }

    @Test
    void parallelSizedMixedCandidatesKeepExternalContactsAndSkipOnlySelfContacts() {
        for (CollisionPipeline.SoftContactMode mode : CollisionPipeline.SoftContactMode.values()) {
            Scene s = scene(mode, 0, 0);
            SoftBodyVehicle other = new SoftBodyVehicle(null);
            other.globalNodeOffset = 1000;
            other.nodes.count = 3;
            set(other.nodes, 0, 0, 0, 0, 1000);
            set(other.nodes, 1, 1, 0, 0, 1000);
            set(other.nodes, 2, 0, 1, 0, 1000);
            s.manager.clearContacts();
            for (int i = 0; i < 2100; i++) {
                if (i % 2 == 0) s.manager.addContact(s.vehicle, 0, s.vehicle, 2, 3, 4);
                else s.manager.addContact(s.vehicle, 0, other, 0, 1, 2);
            }
            long stats = s.pipeline.solveSoftBodyContacts(List.of(s.vehicle, other), DT);
            assertEquals(1050L, (stats >>> CollisionPipeline.NARROW_STAT_BITS) & CollisionPipeline.NARROW_STAT_MASK);
            assertEquals(0.0f, s.manager.contactSide(0));
            assertEquals(1.0f, s.manager.contactSide(1));
            assertTrue(Float.isFinite(s.vehicle.nodes.posZ[0]));
        }
    }

    private static Scene scene(CollisionPipeline.SoftContactMode mode, int coupledNode, int point) {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        v.nodes.count = 5;
        set(v.nodes, 0, .25f, .25f, .01f, 1);
        set(v.nodes, 2, 0, 0, 0, 1000);
        set(v.nodes, 3, 1, 0, 0, 1000);
        set(v.nodes, 4, 0, 1, 0, 1000);
        set(v.nodes, 1, v.nodes.posX[coupledNode], v.nodes.posY[coupledNode], v.nodes.posZ[coupledNode], 1);
        v.couplers.add(spec("attachment"), coupledNode, 1);
        v.couplers.solveVelocityConstraints(v.nodes, DT);
        assertEquals(CouplerContainer.ATTACHED, v.couplers.state[0]);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(v, point, v, 2, 3, 4);
        return new Scene(v, manager, new CollisionPipeline(new VoxelSnapshot(), manager, mode));
    }

    private static PhysicsSpecs.CouplerSpec spec(String group) {
        return new PhysicsSpecs.CouplerSpec("a", "b", 1e9f, .1f, .005f, .2f, group);
    }

    private static void set(NodeContainer n, int i, float x, float y, float z, float mass) {
        n.posX[i] = n.prevPosX[i] = x;
        n.posY[i] = n.prevPosY[i] = y;
        n.posZ[i] = n.prevPosZ[i] = z;
        n.mass[i] = mass;
        n.selfCollision[i] = true;
    }

    private static void assertResolved(long stats) {
        assertEquals(1L, (stats >>> CollisionPipeline.NARROW_STAT_BITS) & CollisionPipeline.NARROW_STAT_MASK);
    }

    private record Scene(SoftBodyVehicle vehicle, SoftBodyCollisionManager manager, CollisionPipeline pipeline) { }
}
