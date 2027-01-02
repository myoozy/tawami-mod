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

    @Test
    void axialBeamsDoNotCrushSlidenodeRadialStiffnessCap() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        // Light coilover-like slider (2 kg) riding a vertical rail [rTop, rBot] with
        // several stiff axial beams attached along the rail direction.
        vehicle.addNode(new PhysicsSpecs.NodeSpec("rTop", 0.0f, 1.0f, 0.0f, 2.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("rBot", 0.0f, 0.0f, 0.0f, 2.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("collar", 0.0f, 0.85f, 0.0f, 2.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("mid", 0.0f, 0.55f, 0.0f, 2.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("low", 0.0f, 0.15f, 0.0f, 2.0f, 1.0f, 1.0f, 1, false, false, List.of()));

        String[][] axialPairs = {{"rTop", "collar"}, {"collar", "mid"}, {"mid", "low"}, {"low", "rBot"}};
        for (String[] pair : axialPairs) {
            vehicle.addBeam(new PhysicsSpecs.BeamSpec(
                    BeamContainer.BEAM_NORMAL, pair[0], pair[1], null,
                    List.of(), Float.POSITIVE_INFINITY, List.of(), 0, false,
                    2_001_000.0f, 50.0f, -1.0f, 100_000.0f, 500_000.0f,
                    1.0f, 0.0f, false, 0.0f,
                    1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
                    0.0f, 0.0f, 0.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f,
                    0.0f, 0.0f, 0.0f, Float.MAX_VALUE, null));
        }

        // Support beam parallel to the rail (collar-mid) plus two extra slidenodes on the same rail.
        vehicle.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_SUPPORT, "collar", "mid", null,
                List.of(), Float.POSITIVE_INFINITY, List.of(), 0, false,
                1_501_000.0f, 50.0f, -1.0f, 100_000.0f, 500_000.0f,
                1.0f, 0.0f, false, 0.0f,
                1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
                0.0f, 0.0f, 0.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f,
                0.0f, 0.0f, 0.0f, Float.MAX_VALUE, null));

        vehicle.addSlideNode(new PhysicsSpecs.SlideNodeSpec("collar", new String[]{"rTop", "rBot"}, 1_001_000.0f, 0.0f));
        vehicle.addSlideNode(new PhysicsSpecs.SlideNodeSpec("mid", new String[]{"rTop", "rBot"}, 1_001_000.0f, 0.0f));
        vehicle.addSlideNode(new PhysicsSpecs.SlideNodeSpec("low", new String[]{"rTop", "rBot"}, 1_001_000.0f, 0.0f));
        vehicle.finalizePhysicsSetup();

        assertTrue(vehicle.slidenodes.stabilitySpringCap[0] >= 1_001_000.0f,
                "Expected collar radial cap >= 1001000, got " + vehicle.slidenodes.stabilitySpringCap[0]);
    }

    @Test
    void slidenodeStaysAttachedWhenRadialDamperSaturatesBudget() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        // Analogous to air bumpstop slider bs2 on rail [bs3, bs1] with a heavy
        // perpendicular bounded damper (bs2-mount) that saturates the node's budget.
        vehicle.addNode(new PhysicsSpecs.NodeSpec("bs3", 0.0f, 1.0f, 0.0f, 3.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("bs1", 0.0f, 0.0f, 0.0f, 3.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("bs2", 0.0f, 0.5f, 0.0f, 3.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("mount", 0.5f, 0.5f, 0.0f, 10.0f, 1.0f, 1.0f, 1, false, false, List.of()));

        vehicle.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "bs2", "mount", null,
                List.of(), Float.POSITIVE_INFINITY, List.of(), 0, false,
                500.0f, 100.0f, 250.0f, 100_000.0f, 500_000.0f,
                1.0f, 0.0f, false, 0.0f,
                1.0f, 1.0f, -1.0f, -1.0f, 0.01f,
                0.0f, 0.0f, 0.0f, 0.1f, -1.0f, 15_000.0f, 100.0f, 15_000.0f,
                0.0f, 0.0f, 0.0f, Float.MAX_VALUE, null));
        vehicle.addSlideNode(new PhysicsSpecs.SlideNodeSpec("bs2", new String[]{"bs3", "bs1"}, 2_001_000.0f, 0.0f));
        vehicle.finalizePhysicsSetup();

        // Pull bs2 sideways away from the rail and confirm the slidenode still restores it
        // even though the perpendicular damper alone consumed the directional budget.
        assertEquals(0.0f, vehicle.slidenodes.stabilitySpringCap[0], 1.0f);
        int bs2 = vehicle.nodes.nameToIndex.get("bs2");
        int bs3 = vehicle.nodes.nameToIndex.get("bs3");
        int bs1 = vehicle.nodes.nameToIndex.get("bs1");
        vehicle.nodes.posX[bs2] = 0.25f;
        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(vehicle);
        for (int step = 0; step < 2000; step++) {
            solver.solve(0.0005f, 0.0f, ElectricSnapshot.EMPTY, 0.0f);
        }
        float railMidX = 0.5f * (vehicle.nodes.posX[bs3] + vehicle.nodes.posX[bs1]);
        float radialOffset = Math.abs(vehicle.nodes.posX[bs2] - railMidX);
        assertTrue(radialOffset < 0.02f,
                "Expected bs2 to stay attached to rail, radialOffset=" + radialOffset);
    }

    @Test
    void endpointSlidenodeKeepsRadialCapAndFixToRailZerosRestOffset() {
        JsonObject root = JsonParser.parseString("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    {"nodeWeight": 3.0},
                    ["rA", 0.0, 1.0, 0.0],
                    ["rB", 0.0, 0.0, 0.0],
                    ["sFixed", 0.0, -0.03, 0.0],
                    ["sOffset", 0.05, 0.5, 0.0]
                  ],
                  "rails": {
                    "rail_0": {"links:": ["rA", "rB"]}
                  },
                  "slidenodes": [
                    ["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"],
                    ["sFixed", "rail_0", true, true, 0.0, 2001000, "FLT_MAX", "FLT_MAX"],
                    ["sOffset", "rail_0", true, false, 0.0, 2001000, "FLT_MAX", "FLT_MAX"]
                  ]
                }
                """).getAsJsonObject();
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(), Map.of("root", root), vehicle));
        assertEquals(2, vehicle.slidenodes.count);
        // sFixed starts 3cm past rB (t=1, wA=0): fixToRail=true must zero restDist and keep full radial cap.
        assertEquals(0.0f, vehicle.slidenodes.restDist[0], 1e-6f);
        assertTrue(vehicle.slidenodes.stabilitySpringCap[0] >= 2_001_000.0f,
                "Inactive rail endpoint must not zero slidenode cap, got " + vehicle.slidenodes.stabilitySpringCap[0]);
        // sOffset has fixToRail=false: preserves its 5cm rest distance from the rail.
        assertEquals(0.05f, vehicle.slidenodes.restDist[1], 1e-5f);
    }
}
