package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.*;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamParser;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import java.util.HashMap;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class AdvancedCouplerParserTest {

    @Test
    void parsesModernControllerPairByHeaderName() {
        JsonObject part = part("""
                {
                  "controller": [
                    ["fileName"],
                    ["advancedCouplerControl", {"name":"door_FR_coupler"}]
                  ],
                  "door_FR_coupler": {
                    "couplerNodes": [
                      ["cid1", "cid2", "autoCouplingStrength", "autoCouplingRadius",
                       "autoCouplingLockRadius", "autoCouplingSpeed", "couplingStartRadius", "breakGroup"],
                      ["bodyLatch", "doorLatch", 55000, 0.01, 0.005, 0.2, 0.2, "doorFR_latch"]
                    ]
                  }
                }
                """);

        CouplerRegistry registry = new CouplerRegistry();
        JBeamParser.parseAdvancedCouplers(part, Map.of(), registry);

        assertEquals(1, registry.directDefinitions.size());
        CouplerRegistry.DirectCouplerDef pair = registry.directDefinitions.getFirst();
        assertEquals("door_FR_coupler", pair.controllerName);
        assertEquals("bodyLatch", pair.node1);
        assertEquals("doorLatch", pair.node2);
        assertEquals(55000.0, pair.strength, 1e-6);
        assertEquals(0.005, pair.lockRadius, 1e-6);
        assertEquals(0.2, pair.latchSpeed, 1e-6);
        assertEquals(0.2, pair.startRadius, 1e-6);
        assertEquals("doorFR_latch", pair.breakGroup);
    }

    @Test
    void parsesAdvancedCouplerOpenAndCloseForces() {
        JsonObject part = part("""
                {
                  "controller": [
                    ["fileName"],
                    ["advancedCouplerControl", {"name":"hoodCatchCoupler"}]
                  ],
                  "hoodCatchCoupler": {
                    "openForceMagnitude": 50,
                    "openForceDuration": 0.5,
                    "closeForceMagnitude": 100,
                    "closeForceDuration": 1.5,
                    "couplerNodes": [
                      ["cid1", "cid2", "autoCouplingStrength", "autoCouplingRadius",
                       "autoCouplingLockRadius", "autoCouplingSpeed", "couplingStartRadius", "breakGroup"],
                      ["h4", "h8", 30000, 0.05, 0.005, 0.2, 0.1, "hood_latch"]
                    ]
                  }
                }
                """);

        CouplerRegistry registry = new CouplerRegistry();
        JBeamParser.parseAdvancedCouplers(part, Map.of(), registry);

        assertEquals(1, registry.groupForces.size());
        CouplerRegistry.GroupForce force = registry.groupForces.getFirst();
        assertEquals("hoodCatchCoupler", force.controllerName);
        assertEquals(50.0f, force.openMagnitude, 1e-6f);
        assertEquals(0.5f, force.openDuration, 1e-6f);
        assertEquals(100.0f, force.closeMagnitude, 1e-6f);
        assertEquals(1.5f, force.closeDuration, 1e-6f);
    }

    @Test
    void assemblerCreatesBreakGroupAwareSpawnConstraintAndResolvesHandles() {
        JsonObject root = part("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["bodyLatch", 0, 0, 0],
                    ["doorLatch", 0.1, 0, 0]
                  ],
                  "tawamiLatchHandles": [
                    {"node":"doorLatch", "group":"door_FR_coupler", "radius":0.12,
                     "pushFrom":"bodyLatch", "openSpeed":1.0},
                    {"node":"doorLatch", "group":"doorFR_latch"},
                    {"node":"missing", "group":"door_FR_coupler"},
                    {"node":"doorLatch", "group":"$=nil"},
                    {"node":"doorLatch", "group":"door_FR_coupler", "radius":-1}
                  ],
                  "controller": [
                    ["fileName"],
                    ["advancedCouplerControl", {"name":"door_FR_coupler"}]
                  ],
                  "door_FR_coupler": {
                    "couplerNodes": [
                      ["cid1", "cid2", "autoCouplingStrength", "autoCouplingRadius",
                       "autoCouplingLockRadius", "autoCouplingSpeed", "couplingStartRadius", "breakGroup"],
                      ["bodyLatch", "doorLatch", 55000, 0.01, 0.005, 0.2, 0.2, "doorFR_latch"]
                    ]
                  }
                }
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);

        assertTrue(new JBeamAssembler().assembleVehicle(
                "root", Map.of(), Map.of("root", root), vehicle));

        assertEquals(0, vehicle.normalBeams.count);
        assertEquals(1, vehicle.couplers.count);
        assertEquals(55000.0f, vehicle.couplers.strength[0], 1e-3f);
        assertEquals(0.005f, vehicle.couplers.lockRadius[0], 1e-6f);
        assertEquals(CouplerContainer.LATCHING, vehicle.couplers.state[0]);
        assertEquals(1, vehicle.latchHandles().size());
        var handle = vehicle.latchHandles().getFirst();
        assertEquals(vehicle.nodes.nameToIndex.get("doorLatch").intValue(), handle.node());
        assertEquals(vehicle.nodes.nameToIndex.get("bodyLatch").intValue(), handle.pushFrom());
        assertEquals("door_FR_coupler", handle.latchGroup());
        assertEquals(0.12, handle.radius(), 1e-6);
        assertEquals(1.0f, handle.openSpeed());

        vehicle.triggerBreakGroup("doorFR_latch");
        assertEquals(CouplerContainer.BROKEN, vehicle.couplers.state[0]);
    }

    @Test
    void firstEligibleNamedPairKeepsItsStrengthAndGroupsInEitherDirection() {
        SoftBodyVehicle vehicle = assemblePairs("""
                ["a", "b", 0.005, 0.02, 0.15, 1000, "outOfRange"],
                ["a", "b", 0.2, 0.02, 0.15, 5000, "firstDamage"],
                ["a", "b", 0.2, 0.02, 0.15, 5000, "firstDamage"],
                ["b", "a", 0.2, 0.02, 0.15, 6000, "reverseDamage"]
                """, """
                ["b", "a", 0.2, 0.03, 0.25, 100, "secondDamage"]
                """, "b");
        var couplers = vehicle.couplers;

        assertEquals(1, couplers.count);
        assertEquals(5000.0f, couplers.strength[0]);
        assertEquals(0.02f, couplers.lockRadius[0]);
        assertEquals("firstDamage", couplers.breakGroup[0]);
        assertTrue(couplers.hasLatchGroup("first"));
        assertFalse(couplers.hasLatchGroup("second"));
        assertFalse(couplers.hasLatchGroup("pick"));
        vehicle.triggerBreakGroup("reverseDamage");
        vehicle.triggerBreakGroup("secondDamage");
        assertEquals(CouplerContainer.ATTACHED, couplers.state[0]);
        vehicle.triggerBreakGroup("firstDamage");
        assertEquals(CouplerContainer.BROKEN, couplers.state[0]);
    }

    @Test
    void differentNamedAndTaggedPairsCanShareAnEndpoint() {
        String ab = """
                ["a", "b", 0.2, 0.02, 0.15, 5000, "firstDamage"]
                """;
        String ac = """
                ["a", "c", 0.2, 0.02, 0.15, 5000, "secondDamage"]
                """;
        for (boolean taggedSecondPair : new boolean[] {false, true}) {
            SoftBodyVehicle vehicle = taggedSecondPair
                    ? assemblePairs(ab, "", "c")
                    : assemblePairs(ab, ac, "");
            var couplers = vehicle.couplers;
            int shared = vehicle.nodes.nameToIndex.get("a");
            int released = vehicle.nodes.nameToIndex.get("b");
            int retained = vehicle.nodes.nameToIndex.get("c");
            assertEquals(2, couplers.count);
            assertTrue(couplers.hasPair(shared, released));
            assertTrue(couplers.hasPair(shared, retained));
            assertEquals(CouplerContainer.ATTACHED, couplers.state[0]);
            assertEquals(CouplerContainer.ATTACHED, couplers.state[1]);

            var world = new PhysicsWorld();
            world.addVehicle(vehicle);
            vehicle.queueLatchToggle(new SoftBodyVehicle.LatchHandle(released, 0.1, "first", -1, 0));
            world.prepareStep(1.0 / 1024);
            vehicle.nodes.velX[shared] = 0.25f;
            vehicle.couplers.solveVelocityConstraints(vehicle.nodes, 1f / 1024);
            assertEquals(CouplerContainer.RELEASED, couplers.state[0]);
            assertEquals(CouplerContainer.ATTACHED, couplers.state[1]);
            assertEquals(vehicle.nodes.velX[shared], vehicle.nodes.velX[retained], 1e-6f);
            assertEquals(0.0f, vehicle.nodes.velX[released]);
        }
    }

    private static SoftBodyVehicle assemblePairs(String first, String second, String taggedTarget) {
        JsonObject root = part("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["a", 0, 0, 0, {"couplerTag":"pick", "couplerStartRadius":0.2,
                                    "couplerLockRadius":0.02, "couplerStrength":5000}],
                    ["b", 0.01, 0, 0, {"tag":"%s"}],
                    ["c", 0.015, 0, 0, {"tag":"%s"}]
                  ],
                  "controller": [
                    ["fileName"],
                    ["advancedCouplerControl", {"name":"first"}],
                    ["advancedCouplerControl", {"name":"second"}]
                  ],
                  "first":  {"couplerNodes": [%s, %s]},
                  "second": {"couplerNodes": [%s%s]}
                }
                """.formatted("b".equals(taggedTarget) ? "pick" : "",
                "c".equals(taggedTarget) ? "pick" : "",
                PAIR_HEADER, first, PAIR_HEADER, second.isEmpty() ? "" : ", " + second));
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(), Map.of("root", root), vehicle));
        vehicle.couplers.solveVelocityConstraints(vehicle.nodes, 1f / 1024);
        return vehicle;
    }

    private static final String PAIR_HEADER = """
            ["cid1", "cid2", "couplingStartRadius", "autoCouplingLockRadius",
             "autoCouplingSpeed", "autoCouplingStrength", "breakGroup"]
            """;

    @Test
    void legacyNodeCouplerPropertiesInheritFromModifierRows() {
        JsonObject part = part("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    {"couplerTag":"door_latch", "couplerStartRadius":0.1, "couplerStrength":1234},
                    ["coupler", 0, 0, 0],
                    {"couplerTag":"", "tag":"door_latch"},
                    ["tag", 0, 0, 0]
                  ]
                }
                """);
        CouplerRegistry registry = new CouplerRegistry();
        JBeamAssembler.PartEntry entry = new JBeamAssembler.PartEntry(
                part, 1, "root", new SlotTransform(), new HashMap<>());

        JBeamParser.parseNodes(part.getAsJsonArray("nodes"), new SoftBodyVehicle(null), entry, registry);

        assertEquals(2, registry.definitions.size());
        assertEquals("door_latch", registry.definitions.get(0).couplerTag);
        assertEquals(1234.0, registry.definitions.get(0).strength, 1e-6);
        assertEquals("door_latch", registry.definitions.get(1).tag);
        assertEquals("", registry.definitions.get(1).couplerTag);
    }

    private static JsonObject part(String json) {
        return JsonParser.parseString(json).getAsJsonObject();
    }
}
