/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.*;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamPressureWheelsParser;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Independent fixtures for the public field contract and the existing generator boundary. */
class PressureWheelInputContractTest {
    @Test void documentedDimensionsAndBrakeDefaultsKeepTheirUnits() {
        var p = prepare("{}");
        assertEquals(.5, p.tire().radius());
        assertEquals(.325, p.hub().radius());
        assertEquals(.4, p.hub().width(), 1e-7);
        assertEquals(.4, p.tire().width(), 1e-7);
        assertEquals(10, p.hub().rays());
        assertEquals(0, p.tire().brakeTorque());
        assertEquals(10, p.tire().brakeSpring());
        assertEquals(1.75, p.tire().stribeckExponent());
        assertEquals(25, p.tire().nodeWeight());
        assertEquals(25, p.hub().nodeWeight());
        var authored = prepare("""
                {"pressurePSI":17,"brakeTorque":1234,"parkingTorque":456,
                 "wheelOffset":-0.07,"hubWidth":0.23,"tireWidth":0.19}
                """);
        assertEquals(17, authored.tire().pressurePSI());
        assertEquals(1234, authored.tire().brakeTorque());
        assertEquals(456, authored.tire().parkingTorque());
        assertEquals(-.07, authored.hub().offset());
        assertEquals(.23, authored.hub().width());
        assertEquals(.19, authored.tire().width());
    }

    @Test void documentedTotalMassOverridesAndTransferConserveMass() {
        var p = prepare("""
                {"numRays":12,"hubWeight":8,"tireWeight":12,"nodeWeight":70,
                 "hubNodeWeight":90,"hubWeightGainRatio":0.25}
                """);
        assertEquals(11.0 / 24, p.hub().nodeWeight(), 1e-12);
        assertEquals(9.0 / 24, p.tire().nodeWeight(), 1e-12);
        assertEquals(20, (p.hub().nodeWeight() + p.tire().nodeWeight()) * 24, 1e-12);
    }

    @Test void commonAndSpecificChannelsResolveIndependently() {
        var p = prepare("""
                {"beamSpring":110,"beamDamp":7,"beamDeform":900,"beamStrength":"FLT_MAX",
                 "hubBeamSpring":210,"hubTreadBeamSpring":310,"wheelSideBeamSpring":410,
                 "wheelSideBeamSpringExpansion":510,"wheelSideBeamDampExpansion":17,
                 "wheelTreadBeamDamp":27,"wheelTreadReinfBeamSpring":610}
                """);
        assertEquals(310, p.hub().hubTreadSpring());
        assertEquals(210, p.hub().hubPeriphSpring());
        assertEquals(7, p.hub().hubSideDamp());
        assertEquals(410, p.tire().sideSpring());
        assertEquals(510, p.tire().sideSpringExp());
        assertEquals(510, p.tire().sideReinfSpringExp());
        assertEquals(17, p.tire().sideReinfDampExp());
        assertEquals(27, p.tire().treadReinfDamp());
        assertEquals(610, p.tire().treadReinfSpring());
        assertEquals(Float.MAX_VALUE, p.tire().treadStrength());
    }

    @Test void documentedLbeamSpellingWinsAndBothOptionsReachTheGenerator() {
        var p = prepare("""
                {"enableTireLbeams":true,"enableTireLBeams":false,"enableTireReinfBeams":true}
                """);
        assertTrue(p.tire().enableTireLBeams());
        assertTrue(p.tire().enableTireReinfBeams());
        assertTrue(prepare("{\"enableTireLBeams\":true}").tire().enableTireLBeams());
        assertFalse(prepare("{\"enableTireLbeams\":false,\"enableTireLBeams\":true}").tire().enableTireLBeams());
    }

    @Test void originalGameProbeSeparatesSidewallAndOrdinaryFallbacks() {
        var p = prepare("""
                {"beamSpring":511,"beamDamp":51,"hubTreadBeamSpring":410,
                 "hubTreadBeamDamp":41,"hubPeripheryBeamSpring":420,
                 "hubPeripheryBeamDamp":42,"hubSideBeamSpring":430,"hubSideBeamDamp":43}
                """);
        assertEquals(511, p.tire().treadSpring());
        assertEquals(511, p.tire().periSpring());
        assertEquals(51, p.tire().treadDamp());
        assertEquals(0, p.tire().sideSpring());
        assertEquals(0, p.tire().sideDamp());
        assertEquals(0, p.tire().sideSpringExp());
        assertEquals(430, p.hub().hubReinfSpring());
        assertEquals(43, p.hub().hubReinfDamp());
    }

    @Test void reorderedHeadersInlineIsolationAndCrossPartScopeAreOwned() {
        SoftBodyVehicle v = vehicle();
        JsonObject scope = new JsonObject();
        JsonArray table = array("""
                [["node2:nodes","name","node1:"],
                 {"hasTire":false,"hubRadius":"$r","brakeTorque":120},
                 ["b","one","a",{"hubRadius":0.17,"nodeArm:":"lever"}],
                 ["b","two","a"]]
                """);
        JsonArray original = table.deepCopy();
        parse(table, v, scope, Map.of("r", .22));
        assertEquals(original, table);
        assertEquals(.17, v.wheels.hubRadius[0], 1e-7);
        assertEquals(.22, v.wheels.hubRadius[1], 1e-7);
        assertEquals(2, v.wheels.nodeArmNode[0]);
        assertEquals(-1, v.wheels.nodeArmNode[1]);
        assertEquals(120, v.wheels.brakeTorque[1]);
        parse(array("[[\"name\",\"node1\",\"node2\"],[\"three\",\"a\",\"b\"]]"),
                v, scope, Map.of("r", .31));
        assertEquals(.31, v.wheels.hubRadius[2], 1e-7);
        assertFalse(scope.has("name"));
        assertFalse(scope.has("nodeArm"));
    }

    @Test void expressionsAndNodeLinksDoNotTurnFailedValuesIntoNodeZero() {
        SoftBodyVehicle v = vehicle();
        JsonObject values = object("""
                {"name":"$='wheel' .. 'X'","node1:":"$='a'","node2:nodes":"b",
                 "torqueCoupling:":"missing","torqueArm:":"lever","nodeS":9999,
                 "radius":"$=2*$r","frictionCoef":0.7,"slidingFrictionCoef":"$missing"}
                """);
        var p = JBeamPressureWheelsParser.prepare(values, v, Map.of("r", .2));
        assertNotNull(p);
        assertEquals("wheelX", p.hub().wheelName());
        assertEquals(.4, p.tire().radius());
        assertEquals(.7, p.tire().slidingFrictionCoef());
        assertNull(p.hub().nodeS());
        assertEquals(-1, p.torqueCoupling());
        assertEquals(2, p.torqueArm());
        assertEquals(-1, p.torqueArm2());
        values.addProperty("node1:", "$missing");
        assertNull(JBeamPressureWheelsParser.prepare(values, v, Map.of()));
    }

    @Test void malformedRowsAreAtomicAndEmptyModifiersReset() {
        SoftBodyVehicle v = vehicle();
        JsonObject scope = new JsonObject();
        parse(array("""
                [["name","node1:","node2:"],{"hubRadius":0.2,"hasTire":false},
                 ["bad","a","missing"], ["same","a","a"],
                 ["odd","a","b",{"numRays":7}], ["fractional","a","b",{"numRays":10.5}],
                 {"disable":true},["disabled","a","b"],
                 {"disable":"","hubRadius":""},["valid","a","b"]]
                """), v, scope, Map.of());
        assertEquals(1, v.wheels.count);
        assertEquals("valid", v.wheels.name[0]);
        assertEquals(3 + 20, v.nodes.count);
        assertEquals(.325, v.wheels.hubRadius[0], 1e-7);
    }

    @Test void addingTireToExistingHubUsesActualRingCountAndNeverDuplicatesGeometry() {
        SoftBodyVehicle v = vehicle();
        JsonObject scope = new JsonObject();
        parse(array("""
                [["name","node1","node2"],
                 ["W","a","b",{"hasTire":false,"numRays":12}],
                 ["W","a","b",{"hasTire":true,"tireWeight":12}]]
                """), v, scope, Map.of());
        assertEquals(1, v.wheels.count);
        assertEquals(12, v.wheels.numRays[0]);
        assertEquals(3 + 48, v.nodes.count);
        assertEquals(.5, v.nodes.mass[v.wheels.tireInnerNodes[0]], 1e-7);
        int count = v.nodes.count;
        parse(array("[[\"name\",\"node1\",\"node2\"],[\"W\",\"a\",\"b\"]]"), v, scope, Map.of());
        assertEquals(count, v.nodes.count);
    }

    @Test void documentedLargerRayCountsRespectStorageCapacityAndTotalMass() {
        var p = prepare("{\"numRays\":20,\"tireWeight\":16}");
        assertEquals(WheelContainer.MAX_RAYS, p.hub().rays());
        assertEquals(16, p.tire().nodeWeight() * 2 * p.hub().rays(), 1e-12);
    }

    @Test void ignoredPhysicsOptionsCannotEnableUnimplementedFeatures() {
        var p = prepare("""
                {"enableHubcaps":true,"enableBrakeThermals":true,"enableABS":true,
                 "triangleCollision":true,"enableTireSupportBeams":true,"maxPressurePSI":100}
                """);
        assertFalse(p.hub().enableHubcaps());
        assertFalse(p.tire().enableBrakeThermals());
        assertFalse(p.tire().enableABS());
        assertFalse(p.tire().triCollision());
        assertFalse(p.tire().enableTireSupportBeams());
    }

    @Test void arrayValuedHubGroupAndTireGroupAttachToGeneratedWheelNodes() {
        SoftBodyVehicle v = vehicle();
        JsonArray table = array("""
                [
                  ["name", "numGroups", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                  {"hubGroup": ["wheelhub_R1", "brake_drum_R1"], "group": ["tire_R1", "wheel_R1"],
                   "radius": 0.5, "hubRadius": 0.25, "numRays": 6},
                  ["R1L", "", "a", "b", 9999, "lever", 1]
                ]
                """);
        parse(table, v, new JsonObject(), Map.of());
        Integer wheel = v.wheels.nameToIndex.get("R1L");
        assertNotNull(wheel);
        int hubNode = v.wheels.hubOuterNodes[wheel * WheelContainer.MAX_RAYS];
        int tireNode = v.wheels.tireOuterNodes[wheel * WheelContainer.MAX_RAYS];
        assertEquals(List.of("wheelhub_R1", "brake_drum_R1"), v.nodes.assignedGroups[hubNode]);
        assertEquals(List.of("tire_R1", "wheel_R1"), v.nodes.assignedGroups[tireNode]);
    }

    private static JBeamPressureWheelsParser.PreparedWheel prepare(String options) {
        JsonObject row = object(options);
        row.addProperty("name", "W"); row.addProperty("node1", "a"); row.addProperty("node2", "b");
        return JBeamPressureWheelsParser.prepare(row, vehicle(), Map.of());
    }
    private static SoftBodyVehicle vehicle() {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        for (int i = 0; i < 3; i++) v.nodes.addNode(new PhysicsSpecs.NodeSpec(
                new String[]{"a", "b", "lever"}[i], i == 1 ? .4f : 0, i == 2 ? .3f : 0, 0,
                10, 1, 1, 0, false, false, List.of()));
        return v;
    }
    private static void parse(JsonArray table, SoftBodyVehicle v, JsonObject scope, Map<String, Double> vars) {
        JBeamPressureWheelsParser.parsePressureWheels(table, v,
                new JBeamAssembler.PartEntry(new JsonObject(), 0, "fixture", new SlotTransform(), vars), scope);
    }
    private static JsonObject object(String text) { return JsonParser.parseString(text).getAsJsonObject(); }
    private static JsonArray array(String text) { return JsonParser.parseString(text).getAsJsonArray(); }
}
