package me.mzy.tawami.minecraft.client;

import me.mzy.tawami.minecraft.client.ClientVehicleManager.Activity;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ClientVehicleActivityTest {
    @Test
    void renderingDoesNotRequireSimulation() {
        assertFalse(Activity.HIDDEN.renders());
        assertFalse(Activity.HIDDEN.simulates());
        assertTrue(Activity.DISPLAY_ONLY.renders());
        assertFalse(Activity.DISPLAY_ONLY.simulates());
        assertTrue(Activity.SIMULATED.renders());
        assertTrue(Activity.SIMULATED.simulates());
    }
}
