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

    @Test
    void resolvesPathQualifiedSlotKeysBeforeBareSlotNameAndDefault() {
        JsonObject root = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["frame_body", "body_std"]
                  ]
                }
                """);
        JsonObject body = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["rear_axle", "axle_std"]
                  ]
                }
                """);
        JsonObject axle = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["final_gear", "gear_missing_default"]
                  ]
                }
                """);
        JsonObject gearAlt = part("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["gear_node", 0, 0, 0]
                  ]
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root",
                Map.of(
                        "/frame_body/rear_axle/final_gear/", "gear_alt",
                        "final_gear", "gear_wrong_bare"
                ),
                Map.of("root", root, "body_std", body, "axle_std", axle, "gear_alt", gearAlt),
                vehicle));
        assertTrue(vehicle.nodes.nameToIndex.containsKey("gear_node"));
    }

    @Test
    void deduplicatesUntransformedDuplicatePartMountsWhileKeepingTransformedCopies() {
        JsonObject root = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["branch_a", "branch_a"],
                    ["branch_b", "branch_b"],
                    ["wing_l", "wing_shared", {"nodeOffset": {"x": -1, "y": 0, "z": 0}}],
                    ["wing_r", "wing_shared", {"nodeOffset": {"x": 1, "y": 0, "z": 0}}]
                  ]
                }
                """);
        JsonObject branchA = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["shared_diff", "shared_diff"]
                  ]
                }
                """);
        JsonObject branchB = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["shared_diff", "shared_diff"]
                  ]
                }
                """);
        JsonObject sharedDiff = part("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["d1", 0, 0, 0],
                    ["d2", 0, 1, 0]
                  ],
                  "beams": [
                    ["id1:", "id2:"],
                    ["d1", "d2"]
                  ]
                }
                """);
        JsonObject wingShared = part("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["w1", 0, 0, 0],
                    ["w2", 0, 1, 0]
                  ],
                  "beams": [
                    ["id1:", "id2:"],
                    ["w1", "w2"]
                  ]
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root",
                Map.of(),
                Map.of(
                        "root", root,
                        "branch_a", branchA,
                        "branch_b", branchB,
                        "shared_diff", sharedDiff,
                        "wing_shared", wingShared
                ),
                vehicle));
        // shared_diff is mounted twice untransformed -> 1 beam; wing_shared is mounted twice with offsets -> 2 beams.
        assertEquals(3, vehicle.normalBeams.count);
    }

    @Test
    void duplicateUntransformedMountsResolveChildSelectionsOnBothPaths() {
        JsonObject root = part("""
                {"slots": [["type", "default"], ["left", "shared"], ["right", "shared"]]}
                """);
        JsonObject shared = part("""
                {
                  "slots2": [["name", "default"], ["insert", ""]],
                  "nodes": [["id", "posX", "posY", "posZ"], ["s1", 0, 0, 0], ["s2", 0, 1, 0]],
                  "beams": [["id1:", "id2:"], ["s1", "s2"]]
                }
                """);
        JsonObject blue = part("""
                {"nodes": [["id", "posX", "posY", "posZ"], ["blue_node", 1, 0, 0]]}
                """);
        JsonObject green = part("""
                {"nodes": [["id", "posX", "posY", "posZ"], ["green_node", -1, 0, 0]]}
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root",
                Map.of("/left/insert/", "blue", "/right/insert", "green"),
                Map.of("root", root, "shared", shared, "blue", blue, "green", green),
                vehicle));
        assertTrue(vehicle.nodes.nameToIndex.containsKey("blue_node"));
        assertTrue(vehicle.nodes.nameToIndex.containsKey("green_node"));
        assertEquals(1, vehicle.normalBeams.count);
    }

    private static JsonObject part(String json) {
        return JsonParser.parseString(json).getAsJsonObject();
    }
}
