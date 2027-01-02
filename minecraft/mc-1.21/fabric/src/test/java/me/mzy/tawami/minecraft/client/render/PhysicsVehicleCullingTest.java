package me.mzy.tawami.minecraft.client.render;

import net.minecraft.util.math.Box;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.function.Predicate;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PhysicsVehicleCullingTest {

    @Test
    void rendersWhenOnlyDetachedPartIsInFrustumAndNearCamera() {
        Box mainBody = new Box(-2, 0, -1, 2, 2, 1);
        Box detachedDoor = new Box(118, 0, -1, 120, 1.5, 1);
        // Camera stands right next to the detached door, looking away from the main body.
        Predicate<Box> onlyDetachedVisible = box -> box.maxX > 100.0;

        assertTrue(PhysicsVehicleRenderer.shouldRenderAnyPart(
                List.of(mainBody, detachedDoor),
                onlyDetachedVisible,
                122.0, 1.6, 0.0,
                false,
                1.0
        ));
    }

    @Test
    void cullsWhenAllPartsAreOutsideFrustum() {
        Box mainBody = new Box(-2, 0, -1, 2, 2, 1);
        Box detachedDoor = new Box(40, 0, -1, 42, 1.5, 1);

        assertFalse(PhysicsVehicleRenderer.shouldRenderAnyPart(
                List.of(mainBody, detachedDoor),
                box -> false,
                20.0, 1.6, 0.0,
                false,
                1.0
        ));
    }

    @Test
    void cullsWhenVisiblePartExceedsRenderDistance() {
        Box detachedDoor = new Box(200, 0, -1, 201, 1, 1);

        assertFalse(PhysicsVehicleRenderer.shouldRenderAnyPart(
                List.of(detachedDoor),
                box -> true,
                0.0, 1.6, 0.0,
                false,
                1.0
        ));
    }
}
