package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class JBeamAssemblerSlotTransformTest {

    @Test
    void bulkTransformReflectsAngleAndOffsetChangesDuringAssembly() {
        SlotTransform slot = new SlotTransform();
        double[] result = new double[3];
        slot.transformNode(1, 0, 0, result);
        assertArrayEquals(new double[]{1, 0, 0}, result, 1e-12);

        slot.rotZ = 90;
        slot.transformNode(1, 0, 0, result);
        assertArrayEquals(new double[]{0, 1, 0}, result, 1e-12);

        slot.offsetX = 0.25;
        slot.posZ = 0.2;
        slot.transformNode(-1, 0, 0, result);
        assertArrayEquals(new double[]{0, -1.25, 0.2}, result, 1e-12);

        slot.rotX = 90;
        assertArrayEquals(new double[]{0, 0, 1.45}, slot.transformNode(1, 0, 0), 1e-12);
        slot.offsetX = 0;
        slot.rotY = 90;
        assertArrayEquals(new double[]{1, 0, 0.2}, slot.transformNode(0, 0, 1), 1e-12);
    }

    @Test
    void acceptsEmptyStringNodeOffsetSentinel() {
        JsonObject root = part("""
                {
                  "slots2": [
                    ["type", "default"],
                    ["engine", "engine_part", {"nodeOffset": ""}]
                  ]
                }
                """);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root",
                Map.of(),
                Map.of("root", root, "engine_part", new JsonObject()),
                new SoftBodyVehicle(null)));
    }

    @Test
    void resolvesExportedVehicleRootByMainSlotType() {
        JsonObject exportedRoot = part("""
                {
                  "slotType": "main",
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["automation_node", 1, 2, 3]
                  ]
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "fixture_export",
                Map.of(),
                Map.of("fixture_export_core", exportedRoot),
                vehicle));
        assertEquals(1, vehicle.nodes.count);
        assertTrue(vehicle.nodes.nameToIndex.containsKey("automation_node"));
    }

    @Test
    void missingRootPartFailsInsteadOfProducingEmptyVehicle() {
        assertFalse(new JBeamAssembler().assembleVehicle(
                "missing",
                Map.of(),
                Map.of("unrelated", new JsonObject()),
                new SoftBodyVehicle(null)));
    }





    private static JsonObject part(String json) {
        return JsonParser.parseString(json).getAsJsonObject();
    }
}
