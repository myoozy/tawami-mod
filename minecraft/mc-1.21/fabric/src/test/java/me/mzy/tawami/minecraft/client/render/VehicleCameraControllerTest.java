package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.PhysicsSpecs;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.VehicleCameraData;
import me.mzy.tawami.simulation.physics.SeatCameraAnchor;
import net.minecraft.util.math.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehicleCameraControllerTest {
    @Test
    void seatEyeUsesPublishedRenderNodesInsteadOfLivePhysics() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("ref", 0, 0, 0));
        vehicle.addNode(node("left", 1, 0, 0));
        vehicle.addNode(node("back", 0, 0, 1));
        vehicle.cameras.setSeatDriver(SeatCameraAnchor.bind(vehicle.nodes, 0, 1, 2, 0.2, 1.1, 0.3));
        vehicle.renderTimeline.beginStep(0, 50_000_000L, 2,
                new float[]{10, 11, 10}, new float[]{2, 2, 2}, new float[]{20, 20, 21}, 3);
        float[] eye = new float[3];
        assertTrue(VehicleCameraController.sampleSeatDriver(vehicle, 0, eye));
        assertArrayEquals(new float[]{10.2f, 3.1f, 20.3f}, eye, 1e-5f);
    }

    @Test
    void derivesMinecraftYawFromDeformedRefBackAxis() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("ref", 0.0f, 0.0f, 0.0f));
        vehicle.addNode(node("back", 0.0f, 0.0f, -1.0f));
        vehicle.cameras.setRefNodes(new VehicleCameraData.RefNodes(0, 1, 0, 0));

        assertEquals(0.0f, VehicleCameraController.resolveVehicleYaw(vehicle, 0.0f), 0.0001f);

        vehicle.nodes.posX[1] = 1.0f;
        vehicle.nodes.posZ[1] = 0.0f;
        assertEquals(90.0f, VehicleCameraController.resolveVehicleYaw(vehicle, 0.0f), 0.0001f);
    }

    @Test
    void firstPersonSeatEyeGetsSmallDownwardOffset() {
        Vec3d lifted = VehicleCameraController.seatEyePosition(new Vec3d(10.0, 2.0, 20.0),
                new float[]{0.2f, 1.1f, 0.3f});
        assertEquals(10.2, lifted.x, 1e-6);
        assertEquals(3.1 + VehicleCameraController.DRIVER_EYE_LIFT, lifted.y, 1e-6);
        assertEquals(20.3, lifted.z, 1e-6);
        assertTrue(VehicleCameraController.DRIVER_EYE_LIFT < 0.0);
    }

    @Test
    void exteriorCameraLiftScalesWithHeightAndStaysBounded() {
        assertEquals(VehicleCameraController.EXTERIOR_CAMERA_LIFT_MIN,
                VehicleCameraController.exteriorCameraLift(0.0), 1e-9);
        assertEquals(VehicleCameraController.EXTERIOR_CAMERA_LIFT_MIN,
                VehicleCameraController.exteriorCameraLift(Double.NaN), 1e-9);
        double car = VehicleCameraController.exteriorCameraLift(1.4);
        assertTrue(car > 0.4 && car < 0.6);
        assertEquals(VehicleCameraController.EXTERIOR_CAMERA_LIFT_MAX,
                VehicleCameraController.exteriorCameraLift(10.0), 1e-9);
    }

    private static PhysicsSpecs.NodeSpec node(String name, float x, float y, float z) {
        return new PhysicsSpecs.NodeSpec(
                name, x, y, z, 1.0f, 0.5f, -1.0f,
                0, false, false, List.of());
    }
}
