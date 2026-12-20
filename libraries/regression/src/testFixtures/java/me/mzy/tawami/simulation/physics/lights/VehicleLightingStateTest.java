package me.mzy.tawami.simulation.physics.lights;

import me.mzy.tawami.assets.jbeam.VehicleLightingParser;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehicleLightingStateTest {
    @Test
    void parsedGlowRulesFollowHeadlightsBrakeReverseAndBlinkPhases() {
        JsonObject assembled = JsonParser.parseString("""
                {
                  "glowMap": {
                    "head_a": { "off": "head_off", "on": "head_low", "on_intense": "head_high",
                                "simpleFunction": { "lowbeam": 0.4, "highbeam": 1 } },
                    "tail": { "off": "tail_off", "on": "tail_on",
                              "simpleFunction": { "brakelights": 1, "running": 0.5 } },
                    "left_sig": { "off": "sig_off", "on": "sig_on", "simpleFunction": "signal_l" },
                    "fog": { "off": "fog_off", "on": "fog_on", "simpleFunction": "fog" },
                    "rev": { "off": "rev_off", "on": "rev_on", "simpleFunction": "reverse" }
                  },
                  "components": {
                    "electrics": {
                      "customValues": [
                        ["electricsName", "expression"],
                        ["daylight", "clamp(lowhighbeam + 0.5, 0, 1)"]
                      ]
                    }
                  }
                }
                """).getAsJsonObject();
        SoftBodyVehicle vehicle = new SoftBodyVehicle("demo");
        VehicleLightingParser.parse(assembled, vehicle);
        VehicleLighting lighting = vehicle.lighting;
        assertEquals(5, lighting.glowRuleCount());
        assertEquals(1, lighting.customValueCount());

        lighting.tick(0.02f, true, false, 0f, 0f, 0.8f);
        assertEquals(0, lighting.glowLevel("head_a"));
        assertEquals("tail_on", lighting.activeMaterialName("tail"));

        lighting.toggleHeadlights();
        lighting.tick(0.02f, true, false, 0f, 0f, 0.8f);
        assertEquals(1, lighting.glowLevel("head_a"));
        assertEquals("head_low", lighting.activeMaterialName("head_a"));

        lighting.toggleHeadlights();
        lighting.tick(0.02f, true, false, 0f, 0f, 0.8f);
        assertEquals(2, lighting.glowLevel("head_a"));
        assertEquals("head_high", lighting.activeMaterialName("head_a"));

        lighting.tick(0.02f, true, false, 1f, 0f, 0.8f);
        assertTrue(lighting.isBrakeLightsOn());
        assertEquals(1, lighting.glowLevel("tail"));

        lighting.tick(0.02f, true, true, 0f, 0f, 0.8f);
        assertTrue(lighting.isReverseLightOn());
        assertEquals(1, lighting.glowLevel("rev"));

        assertTrue(lighting.toggleFog());
        lighting.tick(0.02f, true, false, 0f, 0f, 0.8f);
        assertEquals(1, lighting.glowLevel("fog"));

        lighting.toggleLeftIndicator();
        lighting.tick(0.05f, true, false, 0f, 0f, 0.8f);
        assertTrue(lighting.isLeftBlinkOn());
        assertFalse(lighting.isRightBlinkOn());
        assertEquals(1, lighting.glowLevel("left_sig"));
        for (int i = 0; i < 4; i++) {
            lighting.tick(0.10f, true, false, 0f, 0f, 0.8f);
        }
        assertFalse(lighting.isLeftBlinkOn(), "blink turns off after the 0.36 s on phase");
        assertEquals(0, lighting.glowLevel("left_sig"));

        int packed = lighting.packControls();
        SoftBodyVehicle observer = new SoftBodyVehicle("observer");
        observer.lighting.applyPackedControls(packed);
        assertEquals(lighting.headlightMode(), observer.lighting.headlightMode());
        assertEquals(lighting.indicator(), observer.lighting.indicator());
        assertEquals(lighting.isFogOn(), observer.lighting.isFogOn());
    }

    @Test
    void lowBatterySocDrivesLowBatterySignalAndTogglesResetCleanly() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("demo");
        vehicle.lighting.addGlowRule("battery_lamp", "off", "on", "", "battery", Map.of(), 1f);
        vehicle.lighting.tick(0.02f, true, false, 0f, 0f, 0.5f);
        assertEquals(0, vehicle.lighting.glowLevel("battery_lamp"));
        vehicle.lighting.tick(0.02f, true, false, 0f, 0f, 0.10f);
        assertEquals(1, vehicle.lighting.glowLevel("battery_lamp"));
        vehicle.lighting.tick(0.02f, true, false, 0f, 0f, Float.NaN);
        assertEquals(0, vehicle.lighting.glowLevel("battery_lamp"));

        vehicle.lighting.toggleHazard();
        vehicle.lighting.toggleFog();
        vehicle.lighting.resetControls();
        assertEquals(VehicleLighting.HEADLIGHTS_OFF, vehicle.lighting.headlightMode());
        assertEquals(VehicleLighting.INDICATOR_NONE, vehicle.lighting.indicator());
        assertFalse(vehicle.lighting.isFogOn());
    }
}
