package me.mzy.tawami.assets.material;

import com.google.gson.JsonParser;
import me.mzy.tawami.assets.jbeam.GlowMapCompiler;
import me.mzy.tawami.simulation.physics.LampCircuit;
import me.mzy.tawami.simulation.physics.LampCircuit.Control;
import me.mzy.tawami.simulation.physics.PhysicsSpecs;
import me.mzy.tawami.simulation.physics.PhysicsWorld;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class LampCircuitTest {
    @Test
    void brakeAppearsOnlyWhenCompletedStepIsPublished() {
        var world = new PhysicsWorld();
        var vehicle = new SoftBodyVehicle("quartz");
        vehicle.addNode(new PhysicsSpecs.NodeSpec("seed", 0, 0, 0, 2, 1, 1, 0, false, false, List.of()));
        vehicle.finalizePhysicsSetup();
        world.addVehicle(vehicle);
        try {
            GlowMapCompiler.load(JsonParser.parseString("""
                    {"glowMap":{"ember":{"off":"ash","on":"fire","simpleFunction":"brakelights"}}}
                    """).getAsJsonObject(), vehicle.lamps);
            vehicle.electrics.set(ElectricSignals.BRAKE_INPUT, 1);
            var step = world.simulatePreparedStep(world.prepareStep(0.01));
            assertEquals("ash", vehicle.lamps.lookup("ember").material());
            world.commitPreparedStep(step);
            assertEquals("fire", vehicle.lamps.lookup("ember").material());
            vehicle.reset();
            assertEquals("ash", vehicle.lamps.lookup("ember").material());
        } finally {
            world.removeVehicle(vehicle);
        }
        assertNull(vehicle.lamps.lookup("ember"));
    }

    private static LampCircuit circuit(String channels) {
        LampCircuit circuit = new LampCircuit();
        GlowMapCompiler.load(JsonParser.parseString("{\"glowMap\":{" + channels + "}}").getAsJsonObject(), circuit);
        return circuit;
    }

    @Test
    void continuousPedalAndVariantThresholdsAreSeparate() {
        var c = circuit("""
                "iris": {"off":"ink","on":"rose","on_intense":"ruby",
                         "simpleFunction":"brake","materialEmissiveScaling":{"on_max":0.4}}
                """);
        c.advance(0, 0.0001, false, false);
        assertEquals(new LampCircuit.Output("ink", 0), c.lookup("IRIS"));
        c.advance(0, 0.02, false, false);
        assertEquals(new LampCircuit.Output("rose", 0.05f), c.lookup("iris"));
        c.advance(0, 0.5, false, false);
        assertEquals(new LampCircuit.Output("ruby", 1), c.lookup("iris"));
        c.advance(0, Double.NaN, false, false);
        assertEquals("ink", c.lookup("iris").material());
    }

    @Test
    void hazardsPulseTogetherAndDirectionChangeRestartsOn() {
        var c = circuit("""
                "port":{"simpleFunction":"signal_L","on":"lit"},
                "starboard":{"simpleFunction":"signal_R","on":"lit"},
                "switch":{"simpleFunction":"hazard_enabled","on":"lit"},
                "pulse":{"simpleFunction":"hazard","on":"lit"}
                """);
        c.press(Control.HAZARDS);
        assertEquals(1, c.lookup("port").strength());
        int falling = 0;
        for (int tick = 0; tick < 1200; tick++) {
            float before = c.lookup("port").strength();
            c.advance(0.05, 0, false, false);
            float after = c.lookup("port").strength();
            if (after < before) falling++;
            assertEquals(after, c.lookup("starboard").strength());
            assertEquals(after, c.lookup("pulse").strength());
            assertEquals(1, c.lookup("switch").strength());
        }
        assertEquals(90, falling);
        c.press(Control.RIGHT);
        assertEquals(0, c.lookup("port").strength());
        assertEquals(1, c.lookup("starboard").strength());
        c.advance(1.0 / 3, 0, false, false);
        assertEquals(0, c.lookup("starboard").strength());
        c.press(Control.LEFT);
        assertEquals(1, c.lookup("port").strength());
        c.press(Control.LEFT);
        assertEquals(0, c.lookup("port").strength());
    }

    @Test
    void controlsAreLocalAndSignedWeightsRespectSelectedInputs() {
        String rules = """
                "prism":{"on":"mist","on_intense":"ice","simpleFunction":{"lowbeam":0.3,"highbeam":1}},
                "rim":{"on":"sun","simpleFunction":{"running":1,"signal_left_input":-1}},
                "veil":{"on":"shine","simpleFunction":"fog"},
                "back":{"on":"shine","simpleFunction":"reverse"},
                "unknown":{"on":"shine","simpleFunction":{"unbound":1,"brake":[]}}
                """;
        var c = circuit(rules);
        var other = circuit(rules);
        c.advance(0, 0, true, true);
        assertEquals(1, c.lookup("back").strength());
        assertEquals(1, c.lookup("rim").strength());
        c.press(Control.LEFT);
        assertEquals(0, c.lookup("rim").strength());
        c.press(Control.HEADLAMPS);
        assertEquals("mist", c.lookup("prism").material());
        c.press(Control.HEADLAMPS);
        assertEquals("ice", c.lookup("prism").material());
        assertEquals(0, other.lookup("prism").strength());
        c.press(Control.HEADLAMPS);
        assertEquals(0, c.lookup("prism").strength());
        c.press(Control.FOG);
        assertEquals(1, c.lookup("veil").strength());
        assertEquals(0, c.lookup("unknown").strength());
        c.reset();
        assertEquals(0, c.lookup("veil").strength());
        c.clear();
        assertNull(c.lookup("veil"));
    }

    @Test
    void emissionUsesOneActiveStageAndDoesNotWhitenAnUnpaintedSheet() {
        var json = JsonParser.parseString("""
                {"Stages":[{"emissiveFactor":[1,0,0]},
                           {"emissiveMap":"prism_mask.png","emissiveFactor":[0,0.25,1]}]}
                """).getAsJsonObject();
        assertNull(MaterialDefinition.fromJson("prism", json, "synthetic").emission);
        json.addProperty("activeLayers", 2);
        var def = MaterialDefinition.fromJson("prism", json, "synthetic");
        assertEquals(new RgbaColor(0, 0.25f, 1, 1), def.emission.colorFactor());
        assertEquals("prism_mask.png", def.emission.diffusePath());
        assertEquals("Additive", def.emission.blendOp());
        assertEquals(new RgbaColor(0, 0, 0, 1), MaterialRenderPlanner.plan(def).colorFactor());
    }

    @Test
    void emissiveMapRequiresPositiveEmissiveFactor() {
        var omittedFactor = JsonParser.parseString("""
                {"version":1.5,"Stages":[{"baseColorMap":"casing_d.png","emissiveMap":"casing_d.png"}]}
                """).getAsJsonObject();
        assertNull(MaterialDefinition.fromJson("casing", omittedFactor, "synthetic").emission);

        var zeroFactor = JsonParser.parseString("""
                {"version":1.5,"Stages":[{"emissiveMap":"casing_d.png","emissiveFactor":[0,0,0]}]}
                """).getAsJsonObject();
        assertNull(MaterialDefinition.fromJson("casing_zero", zeroFactor, "synthetic").emission);

        var laterActiveStage = JsonParser.parseString("""
                {"version":1.5,"activeLayers":2,
                 "Stages":[{"emissiveMap":"casing_d.png"},
                           {"emissiveMap":"accent_e.png","emissiveFactor":[0.5,0,0]}]}
                """).getAsJsonObject();
        var def = MaterialDefinition.fromJson("casing_accent", laterActiveStage, "synthetic");
        assertNotNull(def.emission);
        assertEquals("accent_e.png", def.emission.diffusePath());
        assertEquals(new RgbaColor(0.5f, 0f, 0f, 1f), def.emission.colorFactor());
    }

    @Test
    void uniformEmissiveStageWithoutMapNormalizesHdrTintAndKeepsDarkBase() {
        var hdr = JsonParser.parseString("""
                {"Stages":[{"emissiveFactor":[60,30,0]},{"emissive":true,"glow":true}]}
                """).getAsJsonObject();
        var def = MaterialDefinition.fromJson("beacon_amber", hdr, "synthetic");
        assertNotNull(def.emission);
        assertFalse(def.emission.hasTexture());
        assertEquals("Additive", def.emission.blendOp());
        assertEquals(new RgbaColor(1f, 0.5f, 0f, 1f), def.emission.colorFactor());
        assertEquals(new RgbaColor(0, 0, 0, 1), MaterialRenderPlanner.plan(def).colorFactor());

        var dim = JsonParser.parseString("""
                {"Stages":[{"emissive":true,"emissiveFactor":[0.4,0,0]}]}
                """).getAsJsonObject();
        var dimDef = MaterialDefinition.fromJson("marker_red", dim, "synthetic");
        assertNotNull(dimDef.emission);
        assertEquals(new RgbaColor(0.4f, 0f, 0f, 1f), dimDef.emission.colorFactor());

        var disabled = JsonParser.parseString("""
                {"Stages":[{"emissive":true,"emissiveFactor":[12,12,12],"emissiveIntensityNits":0}]}
                """).getAsJsonObject();
        assertNull(MaterialDefinition.fromJson("muted_lamp", disabled, "synthetic").emission);

        var staleTrimFlag = JsonParser.parseString("""
                {"version":1.5,"Stages":[{"baseColorFactor":[1,1,1,1],"emissive":true,"metallicFactor":1}]}
                """).getAsJsonObject();
        assertNull(MaterialDefinition.fromJson("chrome_badge", staleTrimFlag, "synthetic").emission);

        var legacyTextured = JsonParser.parseString("""
                {"Stages":[{"colorMap":"screen.png","emissive":true,"glow":true}]}
                """).getAsJsonObject();
        assertNull(MaterialDefinition.fromJson("dash_panel", legacyTextured, "synthetic").emission);
    }

    @Test
    void customValuesFromComponentsDriveGlowMapAndSignalLookup() {
        LampCircuit c = new LampCircuit();
        GlowMapCompiler.load(JsonParser.parseString("""
                {
                  "components": {
                    "electrics": {
                      "customValues": [
                        ["electricsName", "electricsFunction", "electricsDefault"],
                        ["low_coil", "electrics.lowbeam * electrics.electricalLoadCoef", 0],
                        ["high_coil", "electrics.highbeam * electrics.electricalLoadCoef", 0],
                        ["electricsName", "electricsFunction", "electricsDefault"],
                        ["combined_tail", "(electrics.brakelights * 0.75 + electrics.lowhighbeam * 0.25) * electrics.electricalLoadCoef", 0]
                      ]
                    }
                  },
                  "glowMap": {
                    "lantern": {
                      "simpleFunction": {"low_coil": 0.49, "high_coil": 1.0},
                      "off": "slate",
                      "on": "warm",
                      "on_intense": "glare",
                      "materialEmissiveScaling": {"on_max": 1.0}
                    },
                    "tail": {
                      "simpleFunction": "combined_tail",
                      "off": "dusk",
                      "on": "amber",
                      "on_intense": "crimson"
                    }
                  }
                }
                """).getAsJsonObject(), c);
        c.advance(0, 0, false, false);
        assertEquals(new LampCircuit.Output("slate", 0), c.lookup("lantern"));
        assertEquals(0.0, c.signalValue("low_coil"));

        c.press(Control.HEADLAMPS); // low beam
        assertEquals(1.0, c.signalValue("low_coil"));
        assertEquals(0.0, c.signalValue("high_coil"));
        assertEquals("warm", c.lookup("lantern").material());
        assertEquals(0.49f, c.lookup("lantern").strength(), 1e-5f);
        assertEquals("amber", c.lookup("tail").material());

        c.press(Control.HEADLAMPS); // high beam
        assertEquals(0.0, c.signalValue("low_coil"));
        assertEquals(1.0, c.signalValue("high_coil"));
        assertEquals("glare", c.lookup("lantern").material());
        assertEquals(1.0f, c.lookup("lantern").strength(), 1e-5f);

        c.advance(0, 1.0, false, false); // braking + headlamps -> 0.75 + 0.25 = 1.0 >= 0.5
        assertEquals("crimson", c.lookup("tail").material());

        c.press(Control.HEADLAMPS); // off
        c.advance(0, 0, false, false);
        assertEquals("slate", c.lookup("lantern").material());
        assertEquals("dusk", c.lookup("tail").material());
    }

    @Test
    void customValuesRejectScriptsPreserveBuiltinsAndSupportPureMath() {
        LampCircuit c = new LampCircuit();
        GlowMapCompiler.load(JsonParser.parseString("""
                {
                  "electrics": {
                    "customValues": [
                      ["electricsName", "electricsFunction", "electricsDefault"],
                      ["lowbeam", "99", 99],
                      ["clamped_mix", "math.clamp(electrics.fog + electrics.missing_input, 0, 0.5)", 0],
                      ["chained", "math.max(electrics.clamped_mix, electrics.reverse)", 0],
                      ["ternary", "electrics.fog > 0 and 1 or 0", 0],
                      ["scripted", "function() return 1 end", 0.25]
                    ]
                  },
                  "glowMap": {
                    "beacon": {"simpleFunction": "chained", "off": "off_m", "on": "on_m", "on_intense": "hi_m"},
                    "fallback": {"simpleFunction": "scripted", "off": "off_f", "on": "on_f"}
                  }
                }
                """).getAsJsonObject(), c);
        c.advance(0, 0, false, false);
        assertEquals(0.0, c.signalValue("lowbeam"));
        assertEquals(0.0, c.signalValue("ternary"));
        assertEquals(0.25, c.signalValue("scripted"));
        assertEquals("on_f", c.lookup("fallback").material());
        assertEquals("off_m", c.lookup("beacon").material());

        c.press(Control.FOG);
        assertEquals(0.5, c.signalValue("clamped_mix"));
        assertEquals(1.0, c.signalValue("ternary"));
        assertEquals("hi_m", c.lookup("beacon").material());

        c.clear();
        assertEquals(0.0, c.signalValue("clamped_mix"));
        assertNull(c.lookup("beacon"));
    }

    @Test
    void customValuesSupportLuaOrAndFallbackAndAliases() {
        LampCircuit c = new LampCircuit();
        GlowMapCompiler.load(JsonParser.parseString("""
                {
                  "components": {
                    "electrics": {
                      "customValues": [
                        ["electricsName", "electricsFunction"],
                        ["running_fade", "(electrics.engineRunning or 0)"],
                        ["lowbeam_fade", "(electrics.lowbeam or 0)"],
                        ["highbeam_fade", "(electrics.highbeam or 0)"],
                        ["lowhighbeam_fade", "(electrics.lowhighbeam or 0)"],
                        ["zero_is_truthy", "(electrics.lowbeam or 0.75)"],
                        ["missing_uses_fallback", "(electrics.nonexistent or 0.75)"],
                        ["negated_missing", "not electrics.nonexistent and 0.5 or 0"]
                      ]
                    }
                  },
                  "glowMap": {
                    "drl": {"simpleFunction": {"running_fade": 0.49}, "off": "off", "on": "drl_on"},
                    "low": {"simpleFunction": {"lowbeam_fade": 0.49, "highbeam_fade": 1}, "off": "off", "on": "low_on"},
                    "high": {"simpleFunction": {"highbeam_fade": 1}, "off": "off", "on": "high_on"}
                  }
                }
                """).getAsJsonObject(), c);
        c.advance(0, 0, false, false);
        assertEquals(0.0, c.signalValue("lowhighbeam_fade"));
        assertEquals(0.0, c.signalValue("zero_is_truthy"));
        assertEquals(0.75, c.signalValue("missing_uses_fallback"));
        assertEquals(0.5, c.signalValue("negated_missing"));
        assertEquals("off", c.lookup("drl").material());
        assertEquals("off", c.lookup("low").material());
        assertEquals("off", c.lookup("high").material());

        c.advance(0, 0, false, true);
        assertEquals(1.0, c.signalValue("running_fade"));
        assertEquals("drl_on", c.lookup("drl").material());

        c.press(Control.HEADLAMPS); // low beam
        assertEquals(1.0, c.signalValue("lowbeam_fade"));
        assertEquals(1.0, c.signalValue("lowhighbeam_fade"));
        assertEquals(0.0, c.signalValue("highbeam_fade"));
        assertEquals("low_on", c.lookup("low").material());
        assertEquals("off", c.lookup("high").material());

        c.press(Control.HEADLAMPS); // high beam
        assertEquals(0.0, c.signalValue("lowbeam_fade"));
        assertEquals(1.0, c.signalValue("highbeam_fade"));
        assertEquals(1.0, c.signalValue("lowhighbeam_fade"));
        assertEquals("low_on", c.lookup("low").material());
        assertEquals("high_on", c.lookup("high").material());
    }

    @Test
    void headlampSwitchDrivesSubscribedHydroActuatorThroughPhysicsStep() {
        var world = new PhysicsWorld();
        var vehicle = new SoftBodyVehicle("popup");
        vehicle.addNode(new PhysicsSpecs.NodeSpec("base", 0, 0, 0, 2, 1, 1, 0, true, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("lid", 1, 0, 0, 2, 1, 1, 0, false, false, List.of()));
        var beamSpec = new PhysicsSpecs.BeamSpec(
                me.mzy.tawami.simulation.physics.BeamContainer.BEAM_HYDRO, "base", "lid", null,
                List.of(), Float.POSITIVE_INFINITY,
                List.of(), 0, false,
                1000, 10, -1, Float.MAX_VALUE, Float.MAX_VALUE,
                1, 0, false, 0,
                1, 1, -1, -1, 1,
                1000, 10, -1, -1, -1, -1, -1, -1,
                1000, 10, 0, Float.MAX_VALUE,
                null);
        var hydroSpec = new PhysicsSpecs.HydroSpec(
                beamSpec, "lowhighbeam", 0.0f, 2.12f,
                1.0f, 0.0f, -1.0f, 1.0f,
                2.0f, 2.0f, 2.0f, null);
        vehicle.addHydro(hydroSpec);
        vehicle.finalizePhysicsSetup();
        world.addVehicle(vehicle);
        try {
            assertEquals(1.0f, vehicle.hydros.controls.state[0], 1e-5f);

            vehicle.lamps.press(Control.HEADLAMPS); // low beam -> lowhighbeam = 1
            for (int i = 0; i < 15; i++) {
                var step = world.simulatePreparedStep(world.prepareStep(0.05));
                world.commitPreparedStep(step);
            }
            assertEquals(1.0, vehicle.electrics.get("lowhighbeam"), 1e-6);
            assertEquals(2.12f, vehicle.hydros.controls.state[0], 1e-3f);

            vehicle.lamps.press(Control.HEADLAMPS); // high beam -> still lowhighbeam = 1
            var hiStep = world.simulatePreparedStep(world.prepareStep(0.05));
            world.commitPreparedStep(hiStep);
            assertEquals(2.12f, vehicle.hydros.controls.state[0], 1e-3f);

            vehicle.lamps.press(Control.HEADLAMPS); // off -> lowhighbeam = 0
            for (int i = 0; i < 15; i++) {
                var step = world.simulatePreparedStep(world.prepareStep(0.05));
                world.commitPreparedStep(step);
            }
            assertEquals(0.0, vehicle.electrics.get("lowhighbeam"), 1e-6);
            assertEquals(1.0f, vehicle.hydros.controls.state[0], 1e-3f);
        } finally {
            world.removeVehicle(vehicle);
        }
    }
}
