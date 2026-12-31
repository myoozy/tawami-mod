// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class SlideNodeStabilityTest {

    @Test
    void stiffUndampedSlidenodesOnStiffBeamMeshStayStable() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        // Frame rail endpoints + sliding carriage nodes connected by stiff beams (analogous to
        // a sliding fifth wheel mounted on frame rails).
        vehicle.addNode(new PhysicsSpecs.NodeSpec("r0", 0.0f, 0.0f, 0.0f, 15.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("r1", 2.0f, 0.0f, 0.0f, 15.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("s0", 0.8f, 0.0f, 0.0f, 8.0f, 1.0f, 1.0f, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("s1", 1.2f, 0.0f, 0.0f, 8.0f, 1.0f, 1.0f, 2, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("s2", 1.0f, 0.3f, 0.0f, 8.0f, 1.0f, 1.0f, 2, false, false, List.of()));

        String[][] pairs = {{"r0", "r1"}, {"s0", "s1"}, {"s0", "s2"}, {"s1", "s2"}};
        for (String[] pair : pairs) {
            vehicle.addBeam(new PhysicsSpecs.BeamSpec(
                    BeamContainer.BEAM_NORMAL, pair[0], pair[1], null,
                    List.of(), Float.POSITIVE_INFINITY, List.of(), 0, false,
                    2.0e7f, 1000.0f, -1.0f, 5.0e5f, 1.0e6f,
                    1.0f, 0.0f, false, 0.0f,
                    1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
                    0.0f, 0.0f, 0.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f,
                    0.0f, 0.0f, 0.0f, Float.MAX_VALUE, null));
        }

        // Stack very stiff, zero-damping slidenodes on both carriage feet.
        vehicle.addSlideNode(new PhysicsSpecs.SlideNodeSpec("s0", new String[]{"r0", "r1"}, 5.0e7f, 0.0f));
        vehicle.addSlideNode(new PhysicsSpecs.SlideNodeSpec("s1", new String[]{"r0", "r1"}, 5.0e7f, 0.0f));
        vehicle.finalizePhysicsSetup();

        // Perturb one sliding node radially off the rail and step 2000 substeps at 2000 Hz (zero gravity).
        vehicle.nodes.posY[2] += 0.01f;
        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(vehicle);
        float dt = 0.0005f;
        for (int step = 0; step < 2000; step++) {
            solver.solve(dt, 0.0f, ElectricSnapshot.EMPTY, 0.0f);
        }

        for (int i = 0; i < vehicle.nodes.count; i++) {
            assertTrue(Float.isFinite(vehicle.nodes.posX[i]) && Float.isFinite(vehicle.nodes.posY[i])
                    && Float.isFinite(vehicle.nodes.posZ[i]));
            double speed = Math.sqrt(vehicle.nodes.velX[i] * vehicle.nodes.velX[i]
                    + vehicle.nodes.velY[i] * vehicle.nodes.velY[i]
                    + vehicle.nodes.velZ[i] * vehicle.nodes.velZ[i]);
            assertTrue(speed < 0.5, "Node " + vehicle.nodes.names[i] + " should stay stable, speed=" + speed);
        }
    }

    @Test
    void slidenodeParserRespectsPositionalSpringWithInlineObjectAndAttachedFlag() {
        JsonObject root = JsonParser.parseString("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["r0", 0.0, 0.0, 0.0],
                    ["r1", 1.0, 0.0, 0.0],
                    ["sA", 0.4, 0.0, 0.0],
                    ["sB", 0.6, 0.0, 0.0]
                  ],
                  "rails": {
                    "rail_0": {"links:": ["r0", "r1"]}
                  },
                  "slidenodes": [
                    ["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"],
                    ["sA", "rail_0", true, true, 0.0, 250000, "FLT_MAX", "FLT_MAX", {"note": "inline"}],
                    ["sB", "rail_0", false, true, 0.0, 250000, "FLT_MAX", "FLT_MAX"]
                  ]
                }
                """).getAsJsonObject();
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(), Map.of("root", root), vehicle));
        assertEquals(1, vehicle.slidenodes.count);
        assertEquals(250000.0f, vehicle.slidenodes.spring[0], 1e-3f);
    }
}
