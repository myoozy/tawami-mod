package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.*;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamParser;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class JBeamTorsionHydroTest {
    @Test
    void parsesMockCoupeStyleTorsionHydrosAsDrivenTorsionBars() {
        SoftBodyVehicle vehicle = vehicleWithTorsionNodes();
        JsonArray section = JsonParser.parseString("""
                [
                  ["id1:", "id2:", "id3:", "id4:"],
                  {"spring":340000, "damp":5, "deform":1000000000, "strength":10000},
                  ["a", "b", "c", "d", {"factor":0.83, "steeringWheelLock":550,
                                                "inRate":5, "outRate":5,
                                                "inputSource":"steering_input"}],
                  ["e", "b", "c", "f", {"factor":-0.57, "inputSource":"door"}]
                ]
                """).getAsJsonArray();
        JBeamAssembler.PartEntry part = new JBeamAssembler.PartEntry(
                new JsonObject(), 0, "test", null, Map.of());

        JBeamParser.parseTorsionHydros(section, vehicle, part);

        assertEquals(2, vehicle.torsionbars.count);
        assertEquals(2, vehicle.torsionHydros.count);
        assertEquals(340000.0f, vehicle.torsionbars.spring[0]);
        assertEquals(5.0f, vehicle.torsionbars.damp[0]);
        assertEquals(10000.0f, vehicle.torsionbars.strength[0]);

        HydroActuatorController controls = vehicle.torsionHydros.controls;
        assertEquals(-0.83f, controls.inLimit[0], 1.0e-6f);
        assertEquals(0.83f, controls.outLimit[0], 1.0e-6f);
        assertEquals(550.0f, controls.steeringWheelLock[0]);
        assertEquals("steering_input", controls.inputSource[0]);
        assertEquals(-1.0f, controls.inputFactor[1]);
        assertEquals("door", controls.inputSource[1]);
        assertEquals(vehicle.electrics.signalId("door"), controls.inputSignalId[1]);
    }

    @Test
    void electricInputRateLimitsTheTorsionBarTargetAngle() {
        SoftBodyVehicle vehicle = vehicleWithTorsionNodes();
        vehicle.addTorsionHydro(torsionHydro(0.83f, 5.0f));

        vehicle.electrics.set("steering_input", 1.0f);
        vehicle.torsionHydros.update(0.1f, vehicle.torsionbars, vehicle.electrics.snapshot());

        assertEquals(0.83f, vehicle.torsionHydros.controls.command[0], 1.0e-6f);
        assertEquals(0.5f, vehicle.torsionHydros.controls.state[0], 1.0e-6f);
        assertEquals(0.5f, vehicle.torsionbars.actuationAngle[0], 1.0e-6f);

        vehicle.electrics.set("steering_input", 0.0f);
        vehicle.torsionHydros.update(0.05f, vehicle.torsionbars, vehicle.electrics.snapshot());
        assertEquals(0.25f, vehicle.torsionbars.actuationAngle[0], 1.0e-6f,
                "autoCenterRate should drive the target angle back toward neutral");

        vehicle.reset();
        assertEquals(0.0f, vehicle.torsionbars.actuationAngle[0], 1.0e-6f);
    }

    @Test
    void torsionSolverUsesTheActuatedTargetAngle() {
        SoftBodyVehicle vehicle = vehicleWithTorsionNodes();
        vehicle.addTorsionHydro(torsionHydro(0.25f, 10.0f));
        vehicle.electrics.set("steering_input", 1.0f);

        vehicle.solveInternalForces(0.01f, 0.0f, vehicle.electrics.snapshot());

        double totalForce = 0.0;
        for (int i = 0; i < vehicle.nodes.count; i++) {
            totalForce += Math.abs(vehicle.nodes.forceX[i]);
            totalForce += Math.abs(vehicle.nodes.forceY[i]);
            totalForce += Math.abs(vehicle.nodes.forceZ[i]);
        }
        assertTrue(totalForce > 0.0, "changing the target angle must generate torsion forces");
    }

    @Test
    void parsesPrecompressedOneSidedTorsionLimiterWithoutLockingItsNeutralSide() {
        SoftBodyVehicle vehicle = vehicleWithTorsionNodes();
        JsonArray section = JsonParser.parseString("""
                [
                  ["id1:", "id2:", "id3:", "id4:"],
                  {"deform":25000, "strength":25000},
                  ["a", "b", "c", "d", {"precompressionAngle":1.03,
                                                "precompressionTime":0.05,
                                                "spring":290000, "damp":0,
                                                "spring2":0, "damp2":0}]
                ]
                """).getAsJsonArray();
        JBeamAssembler.PartEntry part = new JBeamAssembler.PartEntry(
                new JsonObject(), 0, "test", null, Map.of());

        JBeamParser.parseTorsionbars(section, vehicle, part);

        assertEquals(290000.0f, vehicle.torsionbars.spring[0]);
        assertEquals(0.0f, vehicle.torsionbars.spring2[0]);
        assertEquals(1.03f, vehicle.torsionbars.precompressionAngle[0]);
        assertEquals(0.05f, vehicle.torsionbars.precompressionTime[0]);

        vehicle.solveInternalForces(0.025f, 0.0f, vehicle.electrics.snapshot());
        assertEquals(0.515f, vehicle.torsionbars.precompressionState[0], 1.0e-6f);
        for (int i = 0; i < vehicle.nodes.count; i++) {
            assertEquals(0.0f, vehicle.nodes.forceX[i], 1.0e-5f);
            assertEquals(0.0f, vehicle.nodes.forceZ[i], 1.0e-5f);
        }
    }

    @Test
    void steeringTorsionHydroRotatesPitmanArmLeftAndDrivesPropSmoothlyFromRest() {
        // Engine space (Y-up, +Z forward, +X left):
        // n2->n3 points +Y (up); pitman arm tip n4 sits behind (-Z) the steering box.
        // Turning left (steering_input = -1.0, factor = -0.55) must move n4 rightward (-X).
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("frameR", -0.4f, 0.2f,  1.3f));
        vehicle.addNode(node("boxBot",  0.3f, 0.2f,  1.25f));
        vehicle.addNode(node("boxTop",  0.3f, 0.4f,  1.25f));
        vehicle.addNode(node("pitman",  0.3f, 0.3f,  1.10f));
        // Prop reference frame nodes (ref, x, y)
        vehicle.addNode(node("ref", 0.0f, 0.0f, 0.0f));
        vehicle.addNode(node("rx",  1.0f, 0.0f, 0.0f));
        vehicle.addNode(node("ry",  0.0f, 1.0f, 0.0f));

        PhysicsSpecs.TorsionBarSpec bar = new PhysicsSpecs.TorsionBarSpec(
                "frameR", "boxBot", "boxTop", "pitman",
                5000.0f, 50.0f, 5000.0f, 50.0f,
                Float.MAX_VALUE, Float.MAX_VALUE, 0.0f, 0.0f);
        vehicle.addTorsionHydro(new PhysicsSpecs.TorsionHydroSpec(
                bar, "steering_input", -0.55f, 0.55f, -1.0f, 0.0f, -1.0f, 1.0f,
                10.0f, 10.0f, 10.0f, 540.0f));
        vehicle.props.register(new PhysicsSpecs.PropSpec(
                "steering", "wheel", 4, 5, 6,
                PhysicsSpecs.Vec3.ZERO, PhysicsSpecs.Vec3.ZERO, false,
                new PhysicsSpecs.Vec3(0.0f, 0.0f, 1.0f), PhysicsSpecs.Vec3.ZERO,
                -1000.0f, 1000.0f, 0.0f, 1.0f,
                PhysicsSpecs.Vec3.ZERO, true, PhysicsSpecs.Vec3.ZERO, false, true), 0);

        // At rest, PropRuntime must see zero steering delta (not 2*restAngle).
        int n = vehicle.nodes.count;
        float[] px = new float[n + 3];
        float[] py = new float[n + 3];
        float[] pz = new float[n + 3];
        System.arraycopy(vehicle.nodes.posX, 0, px, 0, n);
        System.arraycopy(vehicle.nodes.posY, 0, py, 0, n);
        System.arraycopy(vehicle.nodes.posZ, 0, pz, 0, n);
        PropRuntime.appendRenderNodes(vehicle.props, vehicle, px, py, pz, n);
        // With zero rotation, local X axis stays +X (1, 0, 0).
        assertEquals(1.0f, px[n + 1] - px[n], 1e-4f, "steering prop must be neutral at rest");
        assertEquals(0.0f, py[n + 1] - py[n], 1e-4f, "steering prop must have zero roll at rest");

        // Command full left turn (steering_input = -1.0): pitman tip must be driven rightward (-X).
        vehicle.electrics.set("steering_input", -1.0f);
        vehicle.solveInternalForces(0.01f, 0.0f, vehicle.electrics.snapshot());
        assertTrue(vehicle.nodes.forceX[3] < -10.0f,
                "Expected left steering command to push rear-facing pitman arm toward -X (right), got forceX="
                        + vehicle.nodes.forceX[3]);
    }

    private static SoftBodyVehicle vehicleWithTorsionNodes() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("a", 0, 1, 0));
        vehicle.addNode(node("b", 0, 0, 0));
        vehicle.addNode(node("c", 1, 0, 0));
        vehicle.addNode(node("d", 1, 0, 1));
        vehicle.addNode(node("e", 0, -1, 0));
        vehicle.addNode(node("f", 1, 0, -1));
        return vehicle;
    }

    private static PhysicsSpecs.NodeSpec node(String name, float x, float y, float z) {
        return new PhysicsSpecs.NodeSpec(name, x, y, z, 1, 1, 1,
                0, true, false, List.of());
    }

    private static PhysicsSpecs.TorsionHydroSpec torsionHydro(float factor, float rate) {
        float extent = Math.abs(factor);
        PhysicsSpecs.TorsionBarSpec torsionBar = new PhysicsSpecs.TorsionBarSpec(
                "a", "b", "c", "d", 1000, 10, 1000, 10,
                Float.MAX_VALUE, Float.MAX_VALUE, 0.0f, 0.0f);
        return new PhysicsSpecs.TorsionHydroSpec(
                torsionBar, "steering_input", -extent, extent,
                factor < 0 ? -1.0f : 1.0f, 0.0f, -1.0f, 1.0f,
                rate, rate, rate, null);
    }
}
