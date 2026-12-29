package me.mzy.tawami.simulation.physics;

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
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class JBeamDeformGroupTest {

    @Test
    void parserPreservesScopedAndInlineBeamDeformProperties() {
        SoftBodyVehicle vehicle = vehicleWithThreeNodes();
        JsonArray beams = JsonParser.parseString("""
                [
                  ["id1:", "id2:"],
                  {"deformGroup":["glass", "lights"], "deformationTriggerRatio":0.05},
                  ["a", "b"],
                  ["a", "c", {"deformGroup":"inline", "deformationTriggerRatio":"$ratio"}],
                  {"deformGroup":""},
                  ["b", "c"]
                ]
                """).getAsJsonArray();

        JBeamParser.parseBeams(beams, vehicle, partEntry(Map.of("ratio", 0.125)));

        BeamContainer parsed = vehicle.normalBeams;
        assertEquals(3, parsed.count);
        assertEquals(List.of("glass", "lights"), parsed.assignedDeformGroups[0]);
        assertEquals(0.05f, parsed.deformationTriggerRatio[0], 1.0e-6f);
        assertEquals(List.of("inline"), parsed.assignedDeformGroups[1]);
        assertEquals(0.125f, parsed.deformationTriggerRatio[1], 1.0e-6f);
        assertNull(parsed.assignedDeformGroups[2]);
    }

    @Test
    void flexbodyParserRetainsDamageMetadataWithoutSwitchingMaterials() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        JsonArray flexbodies = JsonParser.parseString("""
                [
                  ["mesh", "[group]:", "nonFlexMaterials"],
                  {"deformGroup":"windshield", "deformMaterialBase":"glass", "deformMaterialDamaged":"glass_dmg"},
                  ["mockbox_windshield", ["windshield"]],
                  ["mockbox_door_glass", ["door"], [], {
                    "deformGroup":"sideglass",
                    "deformMaterialBase":"sideglass_base",
                    "deformMaterialDamaged":"sideglass_dmg"
                  }],
                  {"deformGroup":"", "deformMaterialBase":"", "deformMaterialDamaged":""},
                  ["mockbox_body", ["body"]]
                ]
                """).getAsJsonArray();

        JBeamParser.parseFlexbodies(flexbodies, vehicle, "mockbox", partEntry(Map.of()));

        FlexbodyContainer parsed = vehicle.flexbodies;
        assertEquals(3, parsed.meshCount);
        assertEquals("windshield", parsed.deformGroup[0]);
        assertEquals("glass", parsed.deformMaterialBase[0]);
        assertEquals("glass_dmg", parsed.deformMaterialDamaged[0]);
        assertEquals("sideglass", parsed.deformGroup[1]);
        assertEquals("sideglass_base", parsed.deformMaterialBase[1]);
        assertEquals("sideglass_dmg", parsed.deformMaterialDamaged[1]);
        assertEquals("", parsed.deformGroup[2]);
    }

    @Test
    void onlyPermanentStrainAboveThresholdLatchesDamageUntilReset() {
        SoftBodyVehicle vehicle = vehicleWithTwoNodes();
        vehicle.physicsEventTraceEnabled = true;
        vehicle.addBeam(beam(List.of("windshield"), 0.10f, Float.MAX_VALUE));

        vehicle.nodes.posX[1] = 1.20f;
        vehicle.updateDeformGroupTriggers();
        assertFalse(vehicle.isDeformGroupTriggered("windshield"),
                "elastic strain above the threshold must leave glass intact");

        vehicle.normalBeams.restLength[0] = 1.09f;
        vehicle.updateDeformGroupTriggers();
        assertFalse(vehicle.isDeformGroupTriggered("windshield"),
                "permanent strain below the threshold must leave glass intact");

        vehicle.normalBeams.restLength[0] = 0.89f;
        vehicle.updateDeformGroupTriggers();
        assertTrue(vehicle.isDeformGroupTriggered("windshield"));
        assertTrue(vehicle.normalBeams.deformGroupTriggered[0]);

        vehicle.normalBeams.restLength[0] = 1.0f;
        vehicle.updateDeformGroupTriggers();
        assertTrue(vehicle.isDeformGroupTriggered("windshield"), "damage must remain latched");
        assertEquals(3L, vehicle.internalForceProfile.values[InternalForceProfile.Metric.DEFORM_CHECKS.ordinal()],
                "a latched beam must no longer enter the damage calculation");
        assertEquals(1L, vehicle.internalForceProfile.values[InternalForceProfile.Metric.DEFORM_TRIGGERS.ordinal()]);

        vehicle.reset();
        assertFalse(vehicle.isDeformGroupTriggered("windshield"));
        assertFalse(vehicle.normalBeams.deformGroupTriggered[0]);
    }

    @Test
    void solvingPlasticStretchPublishesDamageInTheSameSubstep() {
        SoftBodyVehicle vehicle = vehicleWithTwoNodes();
        vehicle.addBeam(beam(List.of("windshield"), 0.10f, Float.MAX_VALUE));
        vehicle.normalBeams.baseDeform[0] = vehicle.normalBeams.deform[0] = 1.0f;
        vehicle.nodes.posX[1] = 1.4f;

        vehicle.solveInternalForces(0.0005f, 1.0f);

        assertTrue(vehicle.normalBeams.restLength[0] > 1.10f);
        assertFalse(vehicle.normalBeams.broken[0]);
        assertTrue(vehicle.isDeformGroupTriggered("windshield"));
    }

    @Test
    void prescribedPrecompressionAndActuationLeaveDamageGroupIntact() {
        SoftBodyVehicle vehicle = vehicleWithTwoNodes();
        vehicle.addBeam(beam(List.of("glass"), 0.10f, Float.MAX_VALUE,
                BeamContainer.BEAM_NORMAL, null, 0.60f, 1.0f));
        BeamContainer beams = vehicle.normalBeams;
        beams.actuationRatio[0] = 1.5f;

        beams.updatePrecompression(0.5f);
        vehicle.updateDeformGroupTriggers();
        assertFalse(vehicle.isDeformGroupTriggered("glass"));

        beams.updatePrecompression(0.5f);
        vehicle.updateDeformGroupTriggers();
        assertFalse(vehicle.isDeformGroupTriggered("glass"));
    }

    @Test
    void lBeamDamageFollowsPermanentAngleAtAuthoredLegLengths() {
        SoftBodyVehicle vehicle = vehicleWithThreeNodes();
        vehicle.addBeam(beam(List.of("glass"), 0.10f, Float.MAX_VALUE,
                BeamContainer.BEAM_LBEAM, "c", 1.0f, 0.0f));
        vehicle.nodes.posX[1] = 1.5f;
        vehicle.updateDeformGroupTriggers();
        assertFalse(vehicle.isDeformGroupTriggered("glass"));

        vehicle.lBeams.restCosTheta[0] = 0.90f;
        vehicle.updateDeformGroupTriggers();
        assertTrue(vehicle.isDeformGroupTriggered("glass"));
    }

    @Test
    void breakingBeamTriggersDeformGroupWithoutFiniteRatio() {
        SoftBodyVehicle vehicle = vehicleWithTwoNodes();
        vehicle.addBeam(beam(List.of("sideglass"), Float.POSITIVE_INFINITY, 1.0f));

        vehicle.breakBeamAt(vehicle.normalBeams, 0);

        assertTrue(vehicle.normalBeams.broken[0]);
        assertTrue(vehicle.isDeformGroupTriggered("sideglass"));
    }

    private static SoftBodyVehicle vehicleWithTwoNodes() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(node("a", 0.0f, 0.0f));
        vehicle.addNode(node("b", 1.0f, 0.0f));
        return vehicle;
    }

    private static SoftBodyVehicle vehicleWithThreeNodes() {
        SoftBodyVehicle vehicle = vehicleWithTwoNodes();
        vehicle.addNode(node("c", 0.0f, 1.0f));
        return vehicle;
    }

    private static PhysicsSpecs.NodeSpec node(String name, float x, float y) {
        return new PhysicsSpecs.NodeSpec(name, x, y, 0.0f,
                1.0f, 1.0f, 1.0f, 0, false, false, List.of());
    }

    private static PhysicsSpecs.BeamSpec beam(List<String> deformGroups,
                                               float triggerRatio, float strength) {
        return beam(deformGroups, triggerRatio, strength, BeamContainer.BEAM_NORMAL, null, 1.0f, 0.0f);
    }

    private static PhysicsSpecs.BeamSpec beam(List<String> deformGroups, float triggerRatio, float strength,
                                             int type, String thirdNode, float precompression, float precompressionTime) {
        return new PhysicsSpecs.BeamSpec(
                type, "a", "b", thirdNode,
                deformGroups, triggerRatio,
                List.of(), 0, false,
                100.0f, 0.0f, -1.0f, Float.MAX_VALUE, strength,
                precompression, 0.0f, false, precompressionTime,
                1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
                100.0f, 0.0f, -1.0f, -1.0f, -1.0f, -1.0f,
                -1.0f, -1.0f, 100.0f, 0.0f, 0.0f,
                Float.MAX_VALUE, null);
    }

    private static JBeamAssembler.PartEntry partEntry(Map<String, Double> variables) {
        return new JBeamAssembler.PartEntry(
                new JsonObject(), 1, "test", new SlotTransform(), variables);
    }
}
