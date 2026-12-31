// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class JBeamComponentsAssemblyTest {

    @Test
    void nodesBeamsAndWheelsResolveVehicleWideComponentsAndNestedExpressions() {
        JsonObject root = part("""
                {
                  "variables": [
                    ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                    ["$baseShift", "range", "m", "Chassis", 0.2, 0.0, 1.0, "Shift", "Synthetic shift"]
                  ],
                  "components": {
                    "axle": {
                      "offsetZ": "$=$baseShift + 0.3",
                      "addedWeight": 4.0,
                      "beamSpring": 125000.0
                    }
                  },
                  "slots": [
                    ["type", "default"],
                    ["axle_slot", "synthetic_axle"]
                  ]
                }
                """);
        JsonObject axle = part("""
                {
                  "slotType": "axle_slot",
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    {"nodeWeight": "$=10 + $components.axle.addedWeight"},
                    ["axL", -0.5, 0.0, "$=0.5 + $components.axle.offsetZ"],
                    ["axR",  0.5, 0.0, "$=0.5 + $components.axle.offsetZ"]
                  ],
                  "beams": [
                    ["id1:", "id2:"],
                    {"beamSpring": "$=$components.axle.beamSpring", "beamDamp": 500},
                    ["axL", "axR"]
                  ]
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root", Map.of(), Map.of("root", root, "synthetic_axle", axle), vehicle));

        Integer left = vehicle.nodes.nameToIndex.get("axL");
        Integer right = vehicle.nodes.nameToIndex.get("axR");
        assertNotNull(left, "axL should not be skipped when coordinates reference $components");
        assertNotNull(right, "axR should not be skipped when coordinates reference $components");
        // JBeam Z maps to Tawami Y.
        assertEquals(1.0f, vehicle.nodes.posY[left], 1e-5f);
        assertEquals(1.0f, vehicle.nodes.posY[right], 1e-5f);
        assertEquals(14.0f, vehicle.nodes.mass[left], 1e-4f);
        assertEquals(1, vehicle.normalBeams.count);
        assertEquals(125000.0f, vehicle.normalBeams.spring[0], 1e-3f);
    }

    @Test
    void slotVariablesResolveInNodeCoordinates() {
        JsonObject root = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["wing_slot", "synthetic_wing", {"variables": {"$xPos": 0.75}}]
                  ]
                }
                """);
        JsonObject wing = part("""
                {
                  "slotType": "wing_slot",
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["wL", "$=-$xPos", 0.0, 0.5],
                    ["wR", "$=$xPos",  0.0, 0.5]
                  ]
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root", Map.of(), Map.of("root", root, "synthetic_wing", wing), vehicle));

        Integer left = vehicle.nodes.nameToIndex.get("wL");
        Integer right = vehicle.nodes.nameToIndex.get("wR");
        assertNotNull(left);
        assertNotNull(right);
        assertEquals(-0.75f, vehicle.nodes.posX[left], 1e-5f);
        assertEquals(0.75f, vehicle.nodes.posX[right], 1e-5f);
    }

    @Test
    void slotNodeMoveAndOffsetResolveComponentsFromSiblingParts() {
        JsonObject root = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["wheel_slot", "synthetic_wheel", {"nodeMove": {"x": 0.0, "y": 0.0, "z": "$=0.5 + $components.lift.height"}, "nodeOffset": {"x": "$=$components.lift.track", "y": 0.0, "z": 0.0}}],
                    ["lift_slot", "synthetic_lift"]
                  ]
                }
                """);
        JsonObject lift = part("""
                {
                  "slotType": "lift_slot",
                  "components": {
                    "lift": {
                      "height": 0.25,
                      "track": 0.1
                    }
                  }
                }
                """);
        JsonObject wheel = part("""
                {
                  "slotType": "wheel_slot",
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["hubL", -0.5, 0.0, 0.0],
                    ["hubR",  0.5, 0.0, 0.0]
                  ]
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root", Map.of(), Map.of("root", root, "synthetic_lift", lift, "synthetic_wheel", wheel), vehicle));

        Integer left = vehicle.nodes.nameToIndex.get("hubL");
        Integer right = vehicle.nodes.nameToIndex.get("hubR");
        assertNotNull(left);
        assertNotNull(right);
        // JBeam X gets symmetric nodeOffset (+/-0.1), JBeam Z maps to Tawami Y (0.5 + 0.25 = 0.75).
        assertEquals(-0.6f, vehicle.nodes.posX[left], 1e-5f);
        assertEquals(0.6f, vehicle.nodes.posX[right], 1e-5f);
        assertEquals(0.75f, vehicle.nodes.posY[left], 1e-5f);
        assertEquals(0.75f, vehicle.nodes.posY[right], 1e-5f);
    }

    @Test
    void disabledStructuralRowsAreSkippedAndCrossPartSlidenodesBindLaterRails() {
        JsonObject root = part("""
                {
                  "slots": [
                    ["type", "default"],
                    ["slider_slot", "synthetic_slider"],
                    ["rail_slot", "synthetic_rail"]
                  ],
                  "components": {
                    "enableExtra": false
                  },
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["r0", 0.0, 0.0, 0.0],
                    ["r1", 1.0, 0.0, 0.0],
                    {"disable": true},
                    ["disabledNode", 2.0, 0.0, 0.0],
                    {"disable": ""},
                    ["condDisabledNode", 3.0, 0.0, 0.0, {"disable": "$=$components.enableExtra ~= true"}]
                  ],
                  "beams": [
                    ["id1:", "id2:"],
                    ["r0", "r1"],
                    ["r0", "r1", {"disable": true}]
                  ],
                  "flexbodies": [
                    ["mesh", "[group]:"],
                    ["kept_mesh", ["g"]],
                    ["skipped_mesh", ["g"], {"disable": "$=$components.enableExtra ~= true"}]
                  ]
                }
                """);
        JsonObject slider = part("""
                {
                  "slotType": "slider_slot",
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["s0", 0.5, 0.0, 0.0]
                  ],
                  "slidenodes": [
                    ["id:", "railName"],
                    ["s0", "late_rail"]
                  ]
                }
                """);
        JsonObject rail = part("""
                {
                  "slotType": "rail_slot",
                  "rails": {
                    "late_rail": {"links:": ["r0", "r1"]}
                  }
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root", Map.of(),
                Map.of("root", root, "synthetic_slider", slider, "synthetic_rail", rail),
                vehicle));

        assertFalse(vehicle.nodes.nameToIndex.containsKey("disabledNode"));
        assertFalse(vehicle.nodes.nameToIndex.containsKey("condDisabledNode"));
        assertEquals(1, vehicle.normalBeams.count);
        assertEquals(1, vehicle.flexbodies.meshCount);
        assertEquals("kept_mesh", vehicle.flexbodies.meshName[0]);
        assertEquals(1, vehicle.slidenodes.count);
    }

    @Test
    void tableScopedSlotModifiersAndComponentStringExpressionsResolveWithoutSeatVariables() {
        JsonObject root = part("""
                {
                  "slots": [
                    ["type", "default"],
                    {"nodeMove": {"x": 0.0, "y": 1.0, "z": 0.0}},
                    ["rear_slot", "synthetic_rear"],
                    {"nodeMove": ""},
                    ["front_slot", "synthetic_front"]
                  ],
                  "components": {
                    "rearMount": {
                      "anchor": "rAnchor"
                    }
                  },
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["rAnchor", 0.0, 1.0, 0.0]
                  ]
                }
                """);
        JsonObject rear = part("""
                {
                  "slotType": "rear_slot",
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["lamp0", 0.0, 0.0, 0.5]
                  ],
                  "beams": [
                    ["id1:", "id2:"],
                    ["lamp0", "$=$components.rearMount.anchor"]
                  ]
                }
                """);
        JsonObject front = part("""
                {
                  "slotType": "front_slot",
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["front0", 0.0, 0.0, 0.0]
                  ]
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root", Map.of(),
                Map.of("root", root, "synthetic_rear", rear, "synthetic_front", front),
                vehicle));

        Integer lamp = vehicle.nodes.nameToIndex.get("lamp0");
        Integer frontNode = vehicle.nodes.nameToIndex.get("front0");
        assertNotNull(lamp);
        assertNotNull(frontNode);
        // JBeam Y=1.0 maps to Tawami Z=-1.0 for rear_slot; reset clears nodeMove for front_slot.
        assertEquals(-1.0f, vehicle.nodes.posZ[lamp], 1e-5f);
        assertEquals(0.0f, vehicle.nodes.posZ[frontNode], 1e-5f);
        // Beam endpoint resolved from "$=$components.rearMount.anchor" even with empty seatVariables.
        assertEquals(1, vehicle.normalBeams.count);
    }

    private static JsonObject part(String json) {
        return JsonParser.parseString(json).getAsJsonObject();
    }
}
