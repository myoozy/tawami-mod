// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class JBeamRotatorsParserTest {

    @Test
    void parsesRotatorAsNonCollidingHubWithBrakeMetadataAndPowertrainCoupling() {
        JsonObject root = JsonParser.parseString("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    {"nodeWeight": 20},
                    ["axL1", -0.4, 0.0, 0.5],
                    ["axL2", -0.2, 0.0, 0.5],
                    ["axR1",  0.2, 0.0, 0.5],
                    ["axR2",  0.4, 0.0, 0.5],
                    ["armL", -0.3, 0.2, 0.5],
                    ["armR",  0.3, 0.2, 0.5]
                  ],
                  "beams": [
                    ["id1:", "id2:"],
                    {"beamSpring": 100000, "beamDamp": 200},
                    ["axL1", "axL2"], ["axR1", "axR2"], ["axL2", "axR1"],
                    ["axL1", "armL"], ["axL2", "armL"], ["axR1", "armR"], ["axR2", "armR"]
                  ],
                  "rotators": [
                    ["name", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                    {"radius": 0.18, "brakeTorque": 1500, "parkingTorque": 2000},
                    ["brake_L", ["drum_L"], "axL1", "axL2", 9999, "armL", 1],
                    ["brake_R", ["drum_R"], "axR1", "axR2", 9999, "armR", -1]
                  ],
                  "powertrain": [
                    ["type", "name", "inputName", "inputIndex"],
                    ["combustionEngine", "mainEngine", "dummy", 0],
                    ["frictionClutch", "clutch", "mainEngine", 1],
                    ["manualGearbox", "gearbox", "clutch", 1],
                    ["differential", "diff", "gearbox", 1],
                    ["shaft", "brake_L", "diff", 1, {"connectedWheel": "brake_L"}],
                    ["shaft", "brake_R", "diff", 2, {"connectedWheel": "brake_R"}]
                  ],
                  "mainEngine": {"inertia": 0.2, "idleRPM": 900, "maxRPM": 6000, "torque": 80},
                  "clutch": {"clutchTorque": 150},
                  "gearbox": {"gearRatios": [-2, 0, 2]},
                  "diff": {"gearRatio": 3, "diffType": "open"}
                }
                """).getAsJsonObject();

        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(), Map.of("root", root), vehicle));

        Integer leftIdx = vehicle.wheels.nameToIndex.get("brake_L");
        Integer rightIdx = vehicle.wheels.nameToIndex.get("brake_R");
        assertNotNull(leftIdx);
        assertNotNull(rightIdx);
        assertEquals(0.0f, vehicle.wheels.tireRadius[leftIdx], 1e-6f);
        assertEquals(1500.0f, vehicle.wheels.brakeTorque[leftIdx], 1e-4f);
        assertEquals(2000.0f, vehicle.wheels.parkingTorque[rightIdx], 1e-4f);
        assertEquals(vehicle.nodes.nameToIndex.get("armL"), vehicle.wheels.nodeArmNode[leftIdx]);

        // Rotator surrogate hub nodes must not collide with chassis or ground.
        int base = leftIdx * vehicle.wheels.MAX_RAYS;
        for (int r = 0; r < vehicle.wheels.numRays[leftIdx]; r++) {
            assertFalse(vehicle.nodes.collision[vehicle.wheels.hubInnerNodes[base + r]]);
            assertFalse(vehicle.nodes.collision[vehicle.wheels.hubOuterNodes[base + r]]);
        }

        // Powertrain should compile cleanly with the rotator endpoints.
        assertEquals(1, vehicle.powertrain.driveCount(), vehicle.powertrain.diagnostic());
    }
}
