package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class SoftBodyCollisionManagerTest {
    @Test
    void taskBuffersAppendInStableOrderWithoutAtomicPerContactWrites() {
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        SoftBodyVehicle nodeVehicle = vehicleAtOffset(0);
        SoftBodyVehicle triangleVehicle = vehicleAtOffset(1_000);
        CollisionCandidateBuffer first = new CollisionCandidateBuffer();
        CollisionCandidateBuffer second = new CollisionCandidateBuffer();

        first.reset(triangleVehicle);
        first.add(nodeVehicle, 7, triangleVehicle, 10, 11, 12);
        first.add(nodeVehicle, 8, triangleVehicle, 20, 21, 22);
        second.reset(triangleVehicle);
        second.add(nodeVehicle, 9, triangleVehicle, 30, 31, 32);

        assertEquals(2, manager.appendContacts(first));
        assertEquals(1, manager.appendContacts(second));
        assertEquals(3, manager.contactCount.get());
        assertEquals(7, manager.contactNodeId[0]);
        assertEquals(8, manager.contactNodeId[1]);
        assertEquals(9, manager.contactNodeId[2]);
        assertEquals(10, manager.contactTriA[0]);
        assertEquals(20, manager.contactTriA[1]);
        assertEquals(30, manager.contactTriA[2]);
    }

    @Test
    void separationCertificateIgnoresCommonTranslationButObservesRelativeMotion() {
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(vehicleAtOffset(0), 0, vehicleAtOffset(1_000), 0, 1, 2);
        manager.recordSeparationCertificate(0, 0.5f,
                0.0f, 0.0f, 2.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f);

        assertTrue(manager.separationCertificateStillValid(0,
                0.0f, 0.0f, 2.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f));
        assertFalse(manager.separationCertificateStillValid(0,
                0.0f, 0.0f, 1.4f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f));
    }

    @Test
    void contactSideExpiresOnBroadphaseContactRebuild() {
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        SoftBodyVehicle nodeVehicle = vehicleAtOffset(0);
        SoftBodyVehicle triangleVehicle = vehicleAtOffset(1_000);

        manager.addContact(nodeVehicle, 7, triangleVehicle, 10, 11, 12);
        manager.rememberContactSide(0, -1.0f);
        assertEquals(-1.0f, manager.contactSide(0));

        manager.clearContacts();
        manager.addContact(nodeVehicle, 7, triangleVehicle, 10, 11, 12);

        assertEquals(0.0f, manager.contactSide(0));

        manager.rememberContactSide(0, 1.0f);
        manager.clearContacts();
        CollisionCandidateBuffer buffer = new CollisionCandidateBuffer();
        buffer.reset(triangleVehicle);
        buffer.add(nodeVehicle, 7, triangleVehicle, 10, 11, 12);
        assertEquals(1, manager.appendContacts(buffer));
        assertEquals(0.0f, manager.contactSide(0));
    }

    @Test
    void geometricSeparationDiscardsSideEvenWithoutPositiveCertificateSlack() {
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(vehicleAtOffset(0), 0, vehicleAtOffset(1_000), 0, 1, 2);
        for (float slack : new float[]{0.5f, 0.0f}) {
            manager.rememberContactSide(0, -1.0f);
            manager.recordSeparationCertificate(0, slack,
                    0.0f, 0.0f, 2.0f,
                    1.0f, 0.0f, 0.0f,
                    0.0f, 1.0f, 0.0f);
            assertEquals(0.0f, manager.contactSide(0));
        }
    }

    @Test
    void pointTriangleDistanceHandlesFaceEdgeAndVertexRegions() {
        assertEquals(4.0f, CollisionPipeline.pointTriangleDistanceSquared(
                0.25f, 0.25f, 2.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f), 1e-6f);
        assertEquals(0.5f, CollisionPipeline.pointTriangleDistanceSquared(
                1.0f, 1.0f, 0.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f), 1e-6f);
        assertEquals(1.0f, CollisionPipeline.pointTriangleDistanceSquared(
                -1.0f, 0.0f, 0.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f), 1e-6f);
    }

    @Test
    void sweptPointDetectsARealCrossingAndRejectsAPlaneCrossingOutsideTriangle() {
        float hit = CollisionPipeline.sweptPointTriangleHitTime(
                0.25f, 0.25f, 1.0f,
                0.0f, 0.0f, 0.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f,
                0.25f, 0.25f, -1.0f,
                0.0f, 0.0f, 0.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f);
        assertEquals(0.5f, hit, 0.001f);

        float miss = CollisionPipeline.sweptPointTriangleHitTime(
                2.0f, 2.0f, 1.0f,
                0.0f, 0.0f, 0.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f,
                2.0f, 2.0f, -1.0f,
                0.0f, 0.0f, 0.0f,
                1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f);
        assertTrue(miss < 0.0f);
    }

    private static SoftBodyVehicle vehicleAtOffset(int globalNodeOffset) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.globalNodeOffset = globalNodeOffset;
        return vehicle;
    }
}
