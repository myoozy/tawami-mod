package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CollisionShortTermSideTest {
    @Test
    void residualPenetrationKeepsPushingTowardOriginalSideWithinCurrentList() {
        SoftBodyVehicle point = pointAt(0.1f);
        SoftBodyVehicle triangle = triangle();
        // A slanted face keeps a deeply penetrating point inside its current AABB.
        triangle.nodes.posZ[1] = triangle.nodes.prevPosZ[1] = 1.0f;
        triangle.nodes.posZ[2] = triangle.nodes.prevPosZ[2] = 1.0f;
        SoftBodyCollisionManager manager = contact(point, triangle);
        CollisionPipeline pipeline = pipeline(manager);
        manager.rememberContactSide(0, 1.0f);

        float before = relativeDistance(point, triangle);
        pipeline.solveSoftBodyContacts(List.of(point, triangle), 0.0005f);
        float after = relativeDistance(point, triangle);
        assertTrue(after > before);
        assertTrue(after < 0.0f, "ordinary push cap leaves residual penetration for this case");
        copyPreviousPositions(point);
        copyPreviousPositions(triangle);
        pipeline.solveSoftBodyContacts(List.of(point, triangle), 0.0005f);
        assertEquals(CollisionPipeline.SOFT_CONTACT_THICKNESS,
                relativeDistance(point, triangle), 1e-5f);
    }

    @Test
    void goingAroundEdgeReleasesSideBeforeApproachingBackFace() {
        SoftBodyVehicle point = pointAt(0.01f);
        SoftBodyVehicle triangle = triangle();
        SoftBodyCollisionManager manager = contact(point, triangle);
        CollisionPipeline pipeline = pipeline(manager);
        List<SoftBodyVehicle> vehicles = List.of(point, triangle);
        pipeline.solveSoftBodyContacts(vehicles, 0.0005f);
        assertEquals(1.0f, manager.contactSide(0));

        point.nodes.posX[0] = point.nodes.prevPosX[0] = 2.0f;
        point.nodes.posZ[0] = point.nodes.prevPosZ[0] = -0.01f;
        System.arraycopy(triangle.nodes.posZ, 0, triangle.nodes.prevPosZ, 0, 3);
        pipeline.solveSoftBodyContacts(vehicles, 0.0005f);
        assertEquals(0.0f, manager.contactSide(0));

        point.nodes.posX[0] = point.nodes.prevPosX[0] = 0.25f;
        point.nodes.posZ[0] = point.nodes.prevPosZ[0] = triangle.nodes.posZ[0] - 0.01f;
        pipeline.solveSoftBodyContacts(vehicles, 0.0005f);
        assertEquals(-1.0f, manager.contactSide(0));
        assertEquals(-CollisionPipeline.SOFT_CONTACT_THICKNESS,
                relativeDistance(point, triangle), 1e-5f);
    }

    @Test
    void crossingStillResolvesAfterContactListRebuild() {
        SoftBodyVehicle point = pointAt(-1.0f);
        point.nodes.prevPosZ[0] = 1.0f;
        SoftBodyVehicle triangle = triangle();
        SoftBodyCollisionManager manager = contact(point, triangle);
        manager.rememberContactSide(0, -1.0f);
        manager.clearContacts();
        manager.addContact(point, 0, triangle, 0, 1, 2);

        pipeline(manager).solveSoftBodyContacts(List.of(point, triangle), 0.0005f);
        assertEquals(1, manager.sweptResolvedCount.get());
        assertEquals(1.0f, manager.contactSide(0));
        assertEquals(CollisionPipeline.SOFT_CONTACT_THICKNESS,
                relativeDistance(point, triangle), 1e-5f);
    }

    private static SoftBodyVehicle pointAt(float z) {
        SoftBodyVehicle point = new SoftBodyVehicle(null);
        point.nodes.count = 1;
        point.nodes.mass[0] = 1.0f;
        point.nodes.posX[0] = point.nodes.prevPosX[0] = 0.25f;
        point.nodes.posY[0] = point.nodes.prevPosY[0] = 0.25f;
        point.nodes.posZ[0] = point.nodes.prevPosZ[0] = z;
        return point;
    }

    private static SoftBodyVehicle triangle() {
        SoftBodyVehicle triangle = new SoftBodyVehicle(null);
        triangle.globalNodeOffset = 1_000;
        triangle.nodes.count = 3;
        triangle.nodes.posX[1] = triangle.nodes.prevPosX[1] = 1.0f;
        triangle.nodes.posY[2] = triangle.nodes.prevPosY[2] = 1.0f;
        for (int node = 0; node < 3; node++) triangle.nodes.mass[node] = 1_000_000.0f;
        return triangle;
    }

    private static SoftBodyCollisionManager contact(SoftBodyVehicle point, SoftBodyVehicle triangle) {
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(point, 0, triangle, 0, 1, 2);
        return manager;
    }

    private static CollisionPipeline pipeline(SoftBodyCollisionManager manager) {
        return new CollisionPipeline(new VoxelSnapshot(), manager);
    }

    private static float relativeDistance(SoftBodyVehicle point, SoftBodyVehicle triangle) {
        NodeContainer nodes = triangle.nodes;
        float bx = nodes.posX[1] - nodes.posX[0], by = nodes.posY[1] - nodes.posY[0];
        float bz = nodes.posZ[1] - nodes.posZ[0];
        float cx = nodes.posX[2] - nodes.posX[0], cy = nodes.posY[2] - nodes.posY[0];
        float cz = nodes.posZ[2] - nodes.posZ[0];
        float nx = by * cz - bz * cy, ny = bz * cx - bx * cz, nz = bx * cy - by * cx;
        float distance = (point.nodes.posX[0] - nodes.posX[0]) * nx
                + (point.nodes.posY[0] - nodes.posY[0]) * ny
                + (point.nodes.posZ[0] - nodes.posZ[0]) * nz;
        return distance / (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
    }

    private static void copyPreviousPositions(SoftBodyVehicle vehicle) {
        NodeContainer nodes = vehicle.nodes;
        System.arraycopy(nodes.posX, 0, nodes.prevPosX, 0, nodes.count);
        System.arraycopy(nodes.posY, 0, nodes.prevPosY, 0, nodes.count);
        System.arraycopy(nodes.posZ, 0, nodes.prevPosZ, 0, nodes.count);
    }
}
