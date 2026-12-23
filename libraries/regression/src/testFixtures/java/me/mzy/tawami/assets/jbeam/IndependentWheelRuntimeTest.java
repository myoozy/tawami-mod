/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.*;

import me.mzy.tawami.assets.jbeam.JBeamPressureWheelsParser;
import com.google.gson.JsonObject;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Integration checks between the independent wheel mesh and physics containers. */
class IndependentWheelRuntimeTest {
    private static final String WHEEL = "runtimeWheel";
    private static final double POSITION_TOLERANCE = 2.0e-6;

    @Test
    void hubFirstThenTireReusesHubNodesAndHubConstraints() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        int[] axle = addAxle(vehicle, false);

        JBeamPressureWheelsParser.PreparedWheel hubOnly = prepare(vehicle, false, false, false, false, false, false);
        vehicle.wheels.generateHub(hubOnly.hub());
        int wheel = vehicle.wheels.nameToIndex.get(WHEEL);
        int hubNodeCount = vehicle.nodes.count;
        int[] hubOuter = copyWheelNodes(vehicle.wheels.hubOuterNodes, wheel, vehicle.wheels.numRays[wheel]);
        int[] hubInner = copyWheelNodes(vehicle.wheels.hubInnerNodes, wheel, vehicle.wheels.numRays[wheel]);
        List<BeamSnapshot> hubBeams = snapshotBeams(vehicle);

        JBeamPressureWheelsParser.PreparedWheel withTire = prepare(vehicle, true, false, false, false, false, false);
        assertNotNull(withTire.tire());
        vehicle.wheels.generateTire(withTire.tire());

        assertEquals(hubNodeCount + 2 * vehicle.wheels.numRays[wheel], vehicle.nodes.count,
                "attaching a tire should add only its two rings");
        assertArrayEquals(hubOuter, copyWheelNodes(vehicle.wheels.hubOuterNodes, wheel, vehicle.wheels.numRays[wheel]));
        assertArrayEquals(hubInner, copyWheelNodes(vehicle.wheels.hubInnerNodes, wheel, vehicle.wheels.numRays[wheel]));
        assertBeamPrefixUnchanged(hubBeams, snapshotBeams(vehicle));
        assertEquals(axle[0], vehicle.wheels.node1[wheel]);
        assertEquals(axle[1], vehicle.wheels.node2[wheel]);
    }

    @Test
    void preparedRuntimeCapsRaysAndUsesIndependentWidthsAndOffset() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        addAxle(vehicle, false);
        JBeamPressureWheelsParser.PreparedWheel prepared = prepare(vehicle, true, false, false, false, false, false);
        assertEquals(WheelContainer.MAX_RAYS, prepared.hub().rays());
        assertEquals(WheelContainer.MAX_RAYS, prepared.tire().rays());

        vehicle.wheels.generateHub(prepared.hub());
        vehicle.wheels.generateTire(prepared.tire());
        int wheel = vehicle.wheels.nameToIndex.get(WHEEL);
        PressureWheelMesh.Mesh mesh = expectedMesh(vehicle, prepared);
        assertEquals(WheelContainer.MAX_RAYS, mesh.rays());
        assertEquals(0.34, prepared.hub().width(), 1.0e-9);
        assertEquals(0.62, prepared.tire().width(), 1.0e-9);
        assertEquals(0.11, prepared.hub().offset(), 1.0e-9);
        assertEquals(0.11, prepared.tire().offset(), 1.0e-9);
        assertGeneratedCoordinatesMatch(vehicle, wheel, mesh);

        NodeContainer nodes = vehicle.nodes;
        double centerY = (nodes.posY[prepared.hub().node1()] + nodes.posY[prepared.hub().node2()]) * 0.5;
        double offset = prepared.hub().offset();
        assertEquals(offset - prepared.hub().width() * 0.5,
                nodes.posY[vehicle.wheels.hubOuterNodes[wheel * WheelContainer.MAX_RAYS]] - centerY, POSITION_TOLERANCE);
        assertEquals(offset + prepared.hub().width() * 0.5,
                nodes.posY[vehicle.wheels.hubInnerNodes[wheel * WheelContainer.MAX_RAYS]] - centerY, POSITION_TOLERANCE);
        assertEquals(offset - prepared.tire().width() * 0.5,
                nodes.posY[vehicle.wheels.tireOuterNodes[wheel * WheelContainer.MAX_RAYS]] - centerY, POSITION_TOLERANCE);
        assertEquals(offset + prepared.tire().width() * 0.5,
                nodes.posY[vehicle.wheels.tireInnerNodes[wheel * WheelContainer.MAX_RAYS]] - centerY, POSITION_TOLERANCE);
    }

    @Test
    void runtimeRegistrationAndEveryContainerEdgeMatchIndependentMesh() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        int[] axle = addAxle(vehicle, true);
        JBeamPressureWheelsParser.PreparedWheel prepared = prepare(vehicle, true, true, true, true, true, true);
        vehicle.wheels.generateHub(prepared.hub());
        vehicle.wheels.generateTire(prepared.tire());
        int wheel = vehicle.wheels.nameToIndex.get(WHEEL);
        PressureWheelMesh.Mesh mesh = expectedMesh(vehicle, prepared);

        assertGeneratedCoordinatesMatch(vehicle, wheel, mesh);
        assertAllNodesRegisteredByRole(vehicle, wheel, axle);
        assertAllGeneratedBeamsBoundToWheel(vehicle, wheel);
        assertTopologyMatchesMesh(vehicle, wheel, prepared, mesh);
    }

    @Test
    void ordinaryReinforcementWinsWhenOrdinaryAndLFlagsAreBothSet() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        addAxle(vehicle, false);
        JBeamPressureWheelsParser.PreparedWheel prepared = prepare(vehicle, true, true, true, false, false, false);
        assertTrue(prepared.tire().enableTireLBeams());
        assertTrue(prepared.tire().enableTireReinfBeams());
        vehicle.wheels.generateHub(prepared.hub());
        vehicle.wheels.generateTire(prepared.tire());

        PressureWheelMesh.Mesh mesh = expectedMesh(vehicle, prepared);
        assertTopologyMatchesMesh(vehicle, vehicle.wheels.nameToIndex.get(WHEEL), prepared, mesh);
        assertEquals(0, vehicle.lBeams.count, "ordinary reinforcement takes precedence over the L family");
        assertTrue(vehicle.normalBeams.count > 0);
    }

    @Test
    void firstWheelPressureRangeAtTriangleZeroProducesRadialExpansionWithoutNetWrench() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        addAxle(vehicle, false);
        JBeamPressureWheelsParser.PreparedWheel prepared = prepare(vehicle, true, false, false, false, false, false);
        vehicle.wheels.generateHub(prepared.hub());
        vehicle.wheels.generateTire(prepared.tire());
        int wheel = vehicle.wheels.nameToIndex.get(WHEEL);
        assertEquals(0, vehicle.wheels.tireTriangleIdxStart[wheel]);
        assertTrue(vehicle.wheels.tireTriangleIdxEnd[wheel] >= 0);
        assertTrue(vehicle.wheels.initialVolume[wheel] > 0.0f);
        assertEquals(vehicle.triangles.count - 1, vehicle.wheels.tireTriangleIdxEnd[wheel]);

        int nodeCount = vehicle.nodes.count;
        double[] startX = new double[nodeCount], startY = new double[nodeCount], startZ = new double[nodeCount];
        double[] startVx = new double[nodeCount], startVy = new double[nodeCount], startVz = new double[nodeCount];
        double massTotal = 0.0;
        for (int node = 0; node < nodeCount; node++) {
            startX[node] = vehicle.nodes.posX[node];
            startY[node] = vehicle.nodes.posY[node];
            startZ[node] = vehicle.nodes.posZ[node];
            startVx[node] = vehicle.nodes.velX[node];
            startVy[node] = vehicle.nodes.velY[node];
            startVz[node] = vehicle.nodes.velZ[node];
            massTotal += vehicle.nodes.mass[node];
        }
        double centerX = (vehicle.nodes.posX[prepared.hub().node1()] + vehicle.nodes.posX[prepared.hub().node2()]) * 0.5;
        double centerY = (vehicle.nodes.posY[prepared.hub().node1()] + vehicle.nodes.posY[prepared.hub().node2()]) * 0.5;
        double centerZ = (vehicle.nodes.posZ[prepared.hub().node1()] + vehicle.nodes.posZ[prepared.hub().node2()]) * 0.5;

        vehicle.solveInternalForces(0.0005f, 0.0f);

        double resultantX = 0.0, resultantY = 0.0, resultantZ = 0.0;
        double momentX = 0.0, momentY = 0.0, momentZ = 0.0;
        double pressureForceMagnitude = 0.0;
        for (int node = 0; node < nodeCount; node++) {
            double fx = vehicle.nodes.mass[node] * (vehicle.nodes.velX[node] - startVx[node]) / 0.0005;
            double fy = vehicle.nodes.mass[node] * (vehicle.nodes.velY[node] - startVy[node]) / 0.0005
                    - PhysicsWorld.GRAVITY * vehicle.nodes.mass[node];
            double fz = vehicle.nodes.mass[node] * (vehicle.nodes.velZ[node] - startVz[node]) / 0.0005;
            resultantX += fx; resultantY += fy; resultantZ += fz;
            pressureForceMagnitude += Math.sqrt(fx * fx + fy * fy + fz * fz);
            double rx = startX[node] - centerX, ry = startY[node] - centerY, rz = startZ[node] - centerZ;
            momentX += ry * fz - rz * fy;
            momentY += rz * fx - rx * fz;
            momentZ += rx * fy - ry * fx;
        }
        assertTrue(pressureForceMagnitude > 1.0, "pressure should produce a nontrivial internal force field");
        double wrenchTolerance = pressureForceMagnitude * 2.0e-3 + 1.0e-4;
        assertTrue(Math.sqrt(resultantX * resultantX + resultantY * resultantY + resultantZ * resultantZ) < wrenchTolerance,
                "closed pressure surface should have near-zero resultant force");
        assertTrue(Math.sqrt(momentX * momentX + momentY * momentY + momentZ * momentZ) < wrenchTolerance,
                "closed pressure surface should have near-zero resultant moment");

        double radialImpulse = 0.0;
        int base = wheel * WheelContainer.MAX_RAYS;
        for (int slot = 0; slot < vehicle.wheels.numRays[wheel]; slot++) {
            for (int node : new int[]{vehicle.wheels.tireOuterNodes[base + slot], vehicle.wheels.tireInnerNodes[base + slot]}) {
                double rx = startX[node] - centerX, rz = startZ[node] - centerZ;
                double radialLength = Math.hypot(rx, rz);
                double dvx = vehicle.nodes.velX[node] - startVx[node];
                double dvz = vehicle.nodes.velZ[node] - startVz[node];
                radialImpulse += vehicle.nodes.mass[node] * (dvx * rx + dvz * rz) / radialLength;
            }
        }
        assertTrue(radialImpulse > 0.0, "positive tire pressure should expand the tire radially");
    }

    @Test
    void compressedTireRespondsToCurrentGeometryRegardlessOfPreviousVolume() {
        SoftBodyVehicle[] rigs = {new SoftBodyVehicle(null), new SoftBodyVehicle(null)};
        for (SoftBodyVehicle rig : rigs) {
            addAxle(rig, false);
            var wheel = prepare(rig, true, false, false, false, false, false);
            rig.wheels.generateHub(wheel.hub());
            rig.wheels.generateTire(wheel.tire());
            for (int i = 0; i < rig.nodes.count; i++) rig.nodes.posX[i] *= 0.95f;
        }
        rigs[1].wheels.prevVolume[0] *= 0.95f;
        for (SoftBodyVehicle rig : rigs) {
            rig.solveInternalForces(0.0005f, 0);
            assertEquals(0.95, rig.wheels.prevVolume[0] / rig.wheels.initialVolume[0], 1e-5);
        }
        for (int i = 0; i < rigs[0].nodes.count; i++) {
            assertEquals(rigs[0].nodes.velX[i], rigs[1].nodes.velX[i]);
            assertEquals(rigs[0].nodes.velY[i], rigs[1].nodes.velY[i]);
            assertEquals(rigs[0].nodes.velZ[i], rigs[1].nodes.velZ[i]);
        }
    }

    @Test
    void hubOnlyWheelHasNoTirePressureRange() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        addAxle(vehicle, false);
        JBeamPressureWheelsParser.PreparedWheel prepared = prepare(vehicle, false, false, false, false, false, false);
        assertEquals(null, prepared.tire());
        vehicle.wheels.generateHub(prepared.hub());
        int wheel = vehicle.wheels.nameToIndex.get(WHEEL);

        assertEquals(0.0f, vehicle.wheels.tireRadius[wheel]);
        assertEquals(0, vehicle.triangles.count);
        assertTrue(vehicle.wheels.tireRadius[wheel] <= 0.0f && vehicle.triangles.count == 0,
                "hub-only wheel must not own tire pressure faces");
    }

    @Test
    void resetRetainsBuiltWheelAndClearAllowsSameNamesToBeBuiltAgain() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        addAxle(vehicle, false);
        JBeamPressureWheelsParser.PreparedWheel first = prepare(vehicle, true, false, false, false, false, false);
        vehicle.wheels.generateHub(first.hub());
        vehicle.wheels.generateTire(first.tire());
        TopologyCounts original = topologyCounts(vehicle);
        vehicle.wheels.prevVolume[0] *= 0.5f;
        vehicle.wheels.normalSign[0] = -1;
        vehicle.reset();
        assertEquals(original, topologyCounts(vehicle), "simulation reset preserves authored wheel topology");
        assertEquals(vehicle.wheels.initialVolume[0],vehicle.wheels.prevVolume[0]);
        assertEquals(1,vehicle.wheels.normalSign[0]);

        vehicle.clear();
        addAxle(vehicle, false);
        JBeamPressureWheelsParser.PreparedWheel rebuilt = prepare(vehicle, true, false, false, false, false, false);
        vehicle.wheels.generateHub(rebuilt.hub());
        vehicle.wheels.generateTire(rebuilt.tire());
        assertEquals(0, vehicle.wheels.nameToIndex.get(WHEEL));
        assertEquals(original, topologyCounts(vehicle), "clear followed by assembly should not leave stale wheel names or nodes");
    }

    private static int[] addAxle(SoftBodyVehicle vehicle, boolean withStabilizer) {
        vehicle.addNode(node("axleOne", 0.0f, -0.5f, 0.0f, 1.0f));
        vehicle.addNode(node("axleTwo", 0.0f, 0.5f, 0.0f, 1.0f));
        if (withStabilizer) vehicle.addNode(node("stabilizer", 0.0f, 0.0f, 0.9f, 1.0f));
        return new int[]{vehicle.nodes.nameToIndex.get("axleOne"), vehicle.nodes.nameToIndex.get("axleTwo")};
    }

    private static PhysicsSpecs.NodeSpec node(String name, float x, float y, float z, float mass) {
        return new PhysicsSpecs.NodeSpec(name, x, y, z, mass, 0.8f, 0.8f, 0, false, false, List.of());
    }

    private static JBeamPressureWheelsParser.PreparedWheel prepare(SoftBodyVehicle vehicle, boolean hasTire,
            boolean lReinforcement, boolean ordinaryReinforcement, boolean sideReinforcement,
            boolean treadReinforcement, boolean peripheryReinforcement) {
        JsonObject fields = new JsonObject();
        fields.addProperty("name", WHEEL);
        fields.addProperty("node1", "axleOne");
        fields.addProperty("node2", "axleTwo");
        fields.addProperty("nodeS", vehicle.nodes.nameToIndex.containsKey("stabilizer") ? "stabilizer" : "");
        fields.addProperty("numRays", 24);
        fields.addProperty("radius", 0.37);
        fields.addProperty("hubRadius", 0.22);
        fields.addProperty("hubWidth", 0.34);
        fields.addProperty("tireWidth", 0.62);
        fields.addProperty("wheelOffset", 0.11);
        fields.addProperty("hasTire", hasTire);
        fields.addProperty("pressurePSI", 30.0);
        fields.addProperty("beamSpring", 0.0);
        fields.addProperty("beamDamp", 0.0);
        fields.addProperty("hubBeamSpring", 0.0);
        fields.addProperty("hubBeamDamp", 0.0);
        fields.addProperty("hubTreadBeamSpring", 0.0);
        fields.addProperty("hubPeripheryBeamSpring", 0.0);
        fields.addProperty("hubSideBeamSpring", 0.0);
        fields.addProperty("hubReinfBeamSpring", 0.0);
        fields.addProperty("enableTireLBeams", lReinforcement);
        fields.addProperty("enableTireReinfBeams", ordinaryReinforcement);
        fields.addProperty("enableTireSideReinfBeams", sideReinforcement);
        fields.addProperty("enableTreadReinfBeams", treadReinforcement);
        fields.addProperty("enableTirePeripheryReinfBeams", peripheryReinforcement);
        JBeamPressureWheelsParser.PreparedWheel prepared =
                JBeamPressureWheelsParser.prepare(fields, vehicle, Map.of());
        assertNotNull(prepared);
        return prepared;
    }

    private static PressureWheelMesh.Mesh expectedMesh(SoftBodyVehicle vehicle,
                                                         JBeamPressureWheelsParser.PreparedWheel prepared) {
        NodeContainer nodes = vehicle.nodes;
        PhysicsSpecs.WheelHubSpec hub = prepared.hub();
        PhysicsSpecs.WheelTireSpec tire = prepared.tire();
        PressureWheelMesh.Point axleOne = point(nodes, hub.node1());
        PressureWheelMesh.Point axleTwo = point(nodes, hub.node2());
        // Runtime contract: +Y radial reference except when nearly axle-parallel, then +Z.
        PressureWheelMesh.Point radial = new PressureWheelMesh.Point(0, 0, 1);
        PressureWheelMesh.Frame frame = new PressureWheelMesh.Frame(axleOne, axleTwo, radial);
        PressureWheelMesh.Dimensions dimensions = new PressureWheelMesh.Dimensions(hub.rays(), hub.radius(),
                tire == null ? hub.radius() : tire.radius(), hub.width(), tire == null ? hub.width() : tire.width(),
                hub.offset(), tire != null);
        PressureWheelMesh.Options options = new PressureWheelMesh.Options(
                tire != null && tire.enableTireLBeams(),
                tire != null && tire.enableTireReinfBeams(),
                tire != null && tire.enableTireSideReinfBeams(),
                tire != null && tire.enableTreadReinfBeams(),
                tire != null && tire.enableTirePeripheryReinfBeams(), hub.nodeS() != null);
        return PressureWheelMesh.generate(frame, dimensions, options);
    }

    private static PressureWheelMesh.Point point(NodeContainer nodes, int index) {
        return new PressureWheelMesh.Point(nodes.posX[index], nodes.posY[index], nodes.posZ[index]);
    }

    private static void assertGeneratedCoordinatesMatch(SoftBodyVehicle vehicle, int wheel,
                                                          PressureWheelMesh.Mesh mesh) {
        int rays = mesh.rays(), base = wheel * WheelContainer.MAX_RAYS;
        int[][] runtimeRings = {
                vehicle.wheels.hubOuterNodes, vehicle.wheels.hubInnerNodes,
                vehicle.wheels.tireOuterNodes, vehicle.wheels.tireInnerNodes
        };
        NodeContainer nodes = vehicle.nodes;
        for (int ring = 0; ring < mesh.vertices().size() / rays; ring++) {
            for (int slot = 0; slot < rays; slot++) {
                int node = runtimeRings[ring][base + slot];
                assertTrue(node >= 0 && node < nodes.count, "generated ring node index must be valid");
                PressureWheelMesh.Point expected = mesh.vertices().get(mesh.index(ring, slot)).position();
                assertEquals(expected.x(), nodes.posX[node], POSITION_TOLERANCE, "ring=" + ring + ", slot=" + slot + " x");
                assertEquals(expected.y(), nodes.posY[node], POSITION_TOLERANCE, "ring=" + ring + ", slot=" + slot + " y");
                assertEquals(expected.z(), nodes.posZ[node], POSITION_TOLERANCE, "ring=" + ring + ", slot=" + slot + " z");
            }
        }
    }

    private static int[] copyWheelNodes(int[] values, int wheel, int rays) {
        int[] copy = new int[rays];
        System.arraycopy(values, wheel * WheelContainer.MAX_RAYS, copy, 0, rays);
        return copy;
    }

    private static void assertArrayEquals(int[] expected, int[] actual) {
        assertEquals(expected.length, actual.length);
        for (int i = 0; i < expected.length; i++) assertEquals(expected[i], actual[i], "slot=" + i);
    }

    private static void assertAllNodesRegisteredByRole(SoftBodyVehicle vehicle, int wheel, int[] axle) {
        for (int node : axle) assertEquals(-1, vehicle.nodes.wheelId[node], "axle nodes are not tire nodes");
        int base = wheel * WheelContainer.MAX_RAYS;
        for (int slot = 0; slot < vehicle.wheels.numRays[wheel]; slot++) {
            assertEquals(-1, vehicle.nodes.wheelId[vehicle.wheels.hubOuterNodes[base + slot]], "hub nodes retain ordinary friction");
            assertEquals(-1, vehicle.nodes.wheelId[vehicle.wheels.hubInnerNodes[base + slot]], "hub nodes retain ordinary friction");
            assertEquals(wheel, vehicle.nodes.wheelId[vehicle.wheels.tireOuterNodes[base + slot]], "tire nodes bind to their wheel");
            assertEquals(wheel, vehicle.nodes.wheelId[vehicle.wheels.tireInnerNodes[base + slot]], "tire nodes bind to their wheel");
        }
    }

    private static void assertAllGeneratedBeamsBoundToWheel(SoftBodyVehicle vehicle, int wheel) {
        for (BeamContainer beams : allBeamContainers(vehicle)) {
            for (int i = 0; i < beams.count; i++) {
                assertEquals(wheel, beams.wheelId[i], "wheel-generated constraints should track their wheel");
            }
        }
    }

    private static void assertTopologyMatchesMesh(SoftBodyVehicle vehicle, int wheel,
                                                   JBeamPressureWheelsParser.PreparedWheel prepared,
                                                   PressureWheelMesh.Mesh mesh) {
        int rays = mesh.rays(), base = wheel * WheelContainer.MAX_RAYS;
        int[] vertexNode = new int[mesh.vertices().size()];
        int[][] rings = {vehicle.wheels.hubOuterNodes, vehicle.wheels.hubInnerNodes,
                vehicle.wheels.tireOuterNodes, vehicle.wheels.tireInnerNodes};
        for (int ring = 0; ring < mesh.vertices().size() / rays; ring++) {
            for (int slot = 0; slot < rays; slot++) vertexNode[mesh.index(ring, slot)] = rings[ring][base + slot];
        }
        Map<PressureWheelMesh.Kind, Map<BeamEdge, Integer>> expected = new EnumMap<>(PressureWheelMesh.Kind.class);
        for (PressureWheelMesh.Kind kind : PressureWheelMesh.Kind.values()) expected.put(kind, new HashMap<>());
        for (PressureWheelMesh.Link link : mesh.links()) {
            int a = resolveEndpoint(link.first(), vertexNode, prepared.hub());
            int b = resolveEndpoint(link.second(), vertexNode, prepared.hub());
            Integer c = link.third() == null ? null : resolveEndpoint(link.third(), vertexNode, prepared.hub());
            BeamEdge edge = c == null ? BeamEdge.undirected(a, b) : new BeamEdge(a, b, c);
            expected.get(link.kind()).merge(edge, 1, Integer::sum);
        }

        Map<PressureWheelMesh.Kind, Map<BeamEdge, Integer>> actual = new EnumMap<>(PressureWheelMesh.Kind.class);
        for (PressureWheelMesh.Kind kind : PressureWheelMesh.Kind.values()) actual.put(kind, new HashMap<>());
        collectTwoEnded(vehicle.normalBeams, PressureWheelMesh.Kind.STANDARD, actual);
        collectTwoEnded(vehicle.anisotropicBeams, PressureWheelMesh.Kind.SIDEWALL, actual);
        for (int i = 0; i < vehicle.lBeams.count; i++) {
            actual.get(PressureWheelMesh.Kind.THREE_ROLE).merge(
                    new BeamEdge(vehicle.lBeams.node1[i], vehicle.lBeams.node2[i], vehicle.lBeams.node3[i]), 1, Integer::sum);
        }
        assertEquals(expected, actual, "runtime endpoint multisets should match independent topology per BeamContainer kind");

        List<Face> expectedFaces = new ArrayList<>();
        for (PressureWheelMesh.Face face : mesh.faces()) {
            expectedFaces.add(new Face(vertexNode[face.first()], vertexNode[face.second()], vertexNode[face.third()]));
        }
        List<Face> actualFaces = new ArrayList<>();
        for (int i = vehicle.wheels.tireTriangleIdxStart[wheel]; i <= vehicle.wheels.tireTriangleIdxEnd[wheel]; i++) {
            actualFaces.add(new Face(vehicle.triangles.node1[i], vehicle.triangles.node2[i], vehicle.triangles.node3[i]));
        }
        assertEquals(expectedFaces, actualFaces, "runtime pressure faces should preserve independent ordered winding");
        assertEquals(vehicle.wheels.numRays[wheel] * 8, actualFaces.size());
    }

    private static int resolveEndpoint(int endpoint, int[] vertexNode, PhysicsSpecs.WheelHubSpec hub) {
        return switch (endpoint) {
            case PressureWheelMesh.AXLE_ONE -> hub.node1();
            case PressureWheelMesh.AXLE_TWO -> hub.node2();
            case PressureWheelMesh.STABILIZER -> hub.nodeS() == null ? -1 : hub.nodeS();
            default -> vertexNode[endpoint];
        };
    }

    private static void collectTwoEnded(BeamContainer beams, PressureWheelMesh.Kind kind,
                                        Map<PressureWheelMesh.Kind, Map<BeamEdge, Integer>> target) {
        for (int i = 0; i < beams.count; i++) {
            target.get(kind).merge(BeamEdge.undirected(beams.node1[i], beams.node2[i]), 1, Integer::sum);
        }
    }

    private static BeamContainer[] allBeamContainers(SoftBodyVehicle vehicle) {
        return new BeamContainer[]{vehicle.normalBeams, vehicle.supportBeams, vehicle.boundedBeams,
                vehicle.lBeams, vehicle.anisotropicBeams};
    }

    private static List<BeamSnapshot> snapshotBeams(SoftBodyVehicle vehicle) {
        List<BeamSnapshot> result = new ArrayList<>();
        for (BeamContainer beams : allBeamContainers(vehicle)) {
            for (int i = 0; i < beams.count; i++) {
                int third = beams instanceof LBeamContainer l ? l.node3[i] : -1;
                result.add(new BeamSnapshot(beams.getClass(), beams.node1[i], beams.node2[i], third, beams.wheelId[i]));
            }
        }
        return result;
    }

    private static void assertBeamPrefixUnchanged(List<BeamSnapshot> before, List<BeamSnapshot> after) {
        assertTrue(after.size() >= before.size());
        for (int i = 0; i < before.size(); i++) assertEquals(before.get(i), after.get(i), "existing hub constraint " + i);
    }

    private static TopologyCounts topologyCounts(SoftBodyVehicle vehicle) {
        return new TopologyCounts(vehicle.nodes.count, vehicle.wheels.count, vehicle.triangles.count,
                vehicle.normalBeams.count, vehicle.supportBeams.count, vehicle.boundedBeams.count,
                vehicle.lBeams.count, vehicle.anisotropicBeams.count);
    }

    private record BeamEdge(int first, int second, Integer third) {
        static BeamEdge undirected(int first, int second) {
            return first <= second ? new BeamEdge(first, second, null) : new BeamEdge(second, first, null);
        }
    }
    private record Face(int first, int second, int third) {}
    private record BeamSnapshot(Class<?> family, int first, int second, int third, int wheelId) {}
    private record TopologyCounts(int nodes, int wheels, int triangles, int normal, int support,
                                  int bounded, int lbeam, int anisotropic) {}
}
