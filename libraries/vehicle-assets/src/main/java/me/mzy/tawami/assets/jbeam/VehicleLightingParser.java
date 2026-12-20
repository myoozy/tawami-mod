package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import java.util.LinkedHashMap;
import java.util.Map;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.lights.VehicleLighting;

/**
 * Reads BeamNG lighting metadata from assembled JBeam parts:
 * - top-level glowMap rules (off / on / on_intense materials and simpleFunction conditions)
 * - components.electrics.customValues expressions used by glowMap rules
 */
public final class VehicleLightingParser {
   private VehicleLightingParser() {
   }

   public static void parse(JsonObject assembledData, SoftBodyVehicle vehicle) {
      if (assembledData == null || vehicle == null) {
         return;
      }

      VehicleLighting lighting = vehicle.lighting;
      int rules = 0;
      JsonElement glowMapElement = assembledData.get("glowMap");
      if (glowMapElement != null && glowMapElement.isJsonObject()) {
         for (Map.Entry<String, JsonElement> entry : glowMapElement.getAsJsonObject().entrySet()) {
            if (entry.getKey() == null || entry.getKey().isBlank() || entry.getValue() == null || !entry.getValue().isJsonObject()) {
               continue;
            }

            JsonObject definition = entry.getValue().getAsJsonObject();
            String off = string(definition, "off");
            String on = string(definition, "on");
            String onIntense = string(definition, "on_intense");
            if ((off == null || off.isBlank()) && (on == null || on.isBlank()) && (onIntense == null || onIntense.isBlank())) {
               continue;
            }

            String singleSignal = null;
            Map<String, Double> weights = new LinkedHashMap<>();
            JsonElement simpleFunction = definition.get("simpleFunction");
            if (simpleFunction != null) {
               if (simpleFunction.isJsonPrimitive() && simpleFunction.getAsJsonPrimitive().isString()) {
                  singleSignal = simpleFunction.getAsString();
               } else if (simpleFunction.isJsonObject()) {
                  for (Map.Entry<String, JsonElement> condition : simpleFunction.getAsJsonObject().entrySet()) {
                     if (condition.getKey() == null || condition.getValue() == null) {
                        continue;
                     }

                     Double weight = number(condition.getValue());
                     if (weight != null) {
                        weights.put(condition.getKey(), weight);
                     }
                  }
               }
            }

            float emissiveOnMax = 1.0F;
            JsonElement emissiveScaling = definition.get("materialEmissiveScaling");
            if (emissiveScaling != null && emissiveScaling.isJsonObject()) {
               Double value = number(emissiveScaling.getAsJsonObject().get("on_max"));
               if (value != null && value > 0.0) {
                  emissiveOnMax = (float)Math.min(value, 8.0);
               }
            }

            lighting.addGlowRule(entry.getKey(), off, on, onIntense, singleSignal, weights, emissiveOnMax);
            rules++;
         }
      }

      int customs = 0;
      JsonObject components = assembledData.has("components") && assembledData.get("components").isJsonObject()
         ? assembledData.getAsJsonObject("components")
         : null;
      JsonObject electrics = components != null && components.has("electrics") && components.get("electrics").isJsonObject()
         ? components.getAsJsonObject("electrics")
         : null;
      JsonElement customValues = electrics == null ? null : electrics.get("customValues");
      if (customValues != null && customValues.isJsonArray()) {
         JsonArray rows = customValues.getAsJsonArray();
         boolean headerSkipped = false;

         for (JsonElement rowElement : rows) {
            if (rowElement == null || !rowElement.isJsonArray()) {
               continue;
            }

            JsonArray row = rowElement.getAsJsonArray();
            if (row.size() < 2) {
               continue;
            }

            if (!headerSkipped) {
               headerSkipped = true;
               String first = string(row.get(0));
               if ("electricsName".equalsIgnoreCase(first)) {
                  continue;
               }
            }

            String name = string(row.get(0));
            String expression = string(row.get(1));
            if (name != null && !name.isBlank() && expression != null && !expression.isBlank()) {
               lighting.addCustomValue(name, expression);
               customs++;
            }
         }
      }

      if (rules > 0 || customs > 0) {
         System.out.println("[lights] parsed " + rules + " glowMap rule(s), " + customs + " custom electrics value(s) for " + vehicle.flexbodies.vehicleNamespace);
      }
   }

   private static String string(JsonObject object, String key) {
      JsonElement element = object == null ? null : object.get(key);
      return element != null && element.isJsonPrimitive() && element.getAsJsonPrimitive().isString() ? element.getAsString() : null;
   }

   private static String string(JsonElement element) {
      return element != null && element.isJsonPrimitive() && element.getAsJsonPrimitive().isString() ? element.getAsString() : null;
   }

   private static Double number(JsonElement element) {
      if (element == null || !element.isJsonPrimitive()) {
         return null;
      }

      try {
         double value = element.getAsJsonPrimitive().isNumber() ? element.getAsDouble() : Double.parseDouble(element.getAsString());
         return Double.isFinite(value) ? value : null;
      } catch (RuntimeException failure) {
         return null;
      }
   }
}
