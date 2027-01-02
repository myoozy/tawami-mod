package me.mzy.tawami.simulation.physics;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamParser;
import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PressuredBeamTest {

    @Test
    void parsesPressuredBeamPropertiesAndProducesStaticOutwardForce() {
        SoftBodyVehicle vehicle = twoNodeVerticalVehicle(0.24f);
        JsonArray beams = JsonParser.parseString("""
                [
                  ["id1:", "id2:"],
                  {"beamPrecompression":1, "beamType":"|PRESSURED"},
                  {"beamSpring":100, "beamDamp":0, "beamDeform":100000, "beamStrength":250000},
                  ["bot", "top", {"pressurePSI":60, "surface":0.05, "volumeCoef":1, "pressureLimitPSI":300, "name":"bag_FL"}]
                ]
                """).getAsJsonArray();
        JBeamAssembler.PartEntry part = new JBeamAssembler.PartEntry(
                new JsonObject(), 0, "test", null, Map.of());

        JBeamParser.parseBeams(beams, vehicle, part);

        assertEquals(0, vehicle.normalBeams.count);
        assertEquals(1, vehicle.pressuredBeams.count);
        assertEquals(60.0f, vehicle.pressuredBeams.pressurePsi[0], 1e-4f);
        assertEquals(0.05f, vehicle.pressuredBeams.surface[0], 1e-6f);
        assertEquals(1.0f, vehicle.pressuredBeams.volumeCoef[0], 1e-6f);
        assertEquals(300.0f, vehicle.pressuredBeams.pressureLimitPsi[0], 1e-4f);
        assertEquals("bag_FL", vehicle.pressuredBeams.name[0]);

        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(vehicle);
        solver.solve(0.0005f, 0.0f, ElectricSnapshot.EMPTY, 0.0f);

        // At rest length, F = 60 PSI * 6894.7573 Pa/PSI * 0.05 m^2 ~= 20684 N pushing nodes apart.
        float expectedForce = 60.0f * PressuredBeamContainer.PSI_TO_PA * 0.05f;
        assertEquals(-expectedForce, vehicle.nodes.forceY[0], 10.0f, "bottom node must be pushed downward");
        assertEquals(expectedForce, vehicle.nodes.forceY[1], 10.0f, "top node must be pushed upward");
    }

    @Test
    void compressingPressuredBeamRaisesPressureAndHonorsPressureLimitAndZeroVolumeCoef() {
        SoftBodyVehicle vehicle = twoNodeVerticalVehicle(0.24f);
        JsonArray beams = JsonParser.parseString("""
                [
                  ["id1:", "id2:"],
                  {"beamPrecompression":1, "beamType":"|PRESSURED"},
                  {"beamSpring":0, "beamDamp":0, "beamDeform":100000, "beamStrength":250000},
                  ["bot", "top", {"pressurePSI":50, "surface":0.05, "volumeCoef":0.0, "lengthOffset":0.11, "pressureLimitPSI":120}]
                ]
                """).getAsJsonArray();
        JBeamAssembler.PartEntry part = new JBeamAssembler.PartEntry(
                new JsonObject(), 0, "test", null, Map.of());
        JBeamParser.parseBeams(beams, vehicle, part);

        VehicleInternalForceSolver solver = new VehicleInternalForceSolver(vehicle);
        float restForce = 50.0f * PressuredBeamContainer.PSI_TO_PA * 0.05f;

        // Compress halfway: dist = 0.12 m (v0 = 0.35, vCurr = 0.23 -> pressure rises)
        vehicle.nodes.posY[1] = 0.12f;
        solver.solve(0.0005f, 0.0f, ElectricSnapshot.EMPTY, 0.0f);
        float compressedForce = vehicle.nodes.forceY[1];
        assertTrue(compressedForce > restForce * 1.4f,
                "Compressing pressured beam must increase outward force: " + compressedForce);

        // Extreme compression must clamp to pressureLimitPSI (120 PSI).
        vehicle.nodes.posY[1] = 0.01f;
        vehicle.nodes.velY[0] = 0.0f;
        vehicle.nodes.velY[1] = 0.0f;
        solver.solve(0.0005f, 0.0f, ElectricSnapshot.EMPTY, 0.0f);
        float limitForce = 120.0f * PressuredBeamContainer.PSI_TO_PA * 0.05f;
        assertEquals(limitForce, vehicle.nodes.forceY[1], 10.0f,
                "Pressure must clamp to pressureLimitPSI");
    }

    private static SoftBodyVehicle twoNodeVerticalVehicle(float height) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("bot", 0.0f, 0.0f, 0.0f, 30.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("top", 0.0f, height, 0.0f, 30.0f, 1.0f, 1.0f, 1, false, false, List.of()));
        return vehicle;
    }
}
