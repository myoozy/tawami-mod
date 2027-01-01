package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.SeatCameraAnchor;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;

/** Reads user-supplied occupant JBeam metadata without constructing its body or meshes. */
final class OccupantCameraParser {
    private OccupantCameraParser() {}

    static boolean isOccupant(JsonObject part) {
        JsonElement type = part.get("slotType");
        return type != null && type.isJsonPrimitive() && "seat_occupant".equals(type.getAsString())
                || part.has("occupantSlots");
    }

    static void parse(JBeamAssembler.PartEntry entry, SoftBodyVehicle vehicle) {
        if (vehicle.cameras.seatDriver() != null) return;
        var scope = entry.transform.seatVariables;
        Object driver = scope.get("isDriver");
        if (!"LHD".equals(driver) && !"RHD".equals(driver)) return;
        BeamExpressionContext context = name -> scope.containsKey(name) ? scope.get(name) : entry.variables.get(name);
        if (!entry.json.has("camerasInternal") || !entry.json.get("camerasInternal").isJsonArray()) return;
        for (JsonElement element : entry.json.getAsJsonArray("camerasInternal")) {
            if (!element.isJsonArray()) continue;
            var row = element.getAsJsonArray();
            if (row.size() < 5) continue;
            Object type = value(row.get(0), context);
            if (!(type instanceof String name) || !name.startsWith("occupant.")) continue;
            Double x = number(row.get(1), context), y = number(row.get(2), context), z = number(row.get(3), context);
            if (x == null || y == null || z == null) continue;
            double[] point = entry.transform.transformSeatPoint(x, y, z);
            int ref = node(scope.get("occupant_camNodeRef"), vehicle);
            int left = node(scope.get("occupant_camNodeLeft"), vehicle);
            int back = node(scope.get("occupant_camNodeBack"), vehicle);
            if (ref < 0 || left < 0 || back < 0) {
                ref = node(scope.get("occupant_attachnodeFL"), vehicle);
                left = node(scope.get("occupant_attachnodeFR"), vehicle);
                back = node(scope.get("occupant_attachnodeRL"), vehicle);
            }
            if (ref < 0 || left < 0 || back < 0) continue;
            SeatCameraAnchor anchor = SeatCameraAnchor.bind(vehicle.nodes, ref, left, back,
                    point[0], point[2], -point[1]);
            if (anchor != null) {
                vehicle.cameras.setSeatDriver(anchor);
                return;
            }
        }
    }

    private static int node(Object name, SoftBodyVehicle vehicle) {
        return name instanceof String text ? vehicle.nodes.nameToIndex.getOrDefault(text, -1) : -1;
    }

    private static Object value(JsonElement value, BeamExpressionContext context) {
        if (!value.isJsonPrimitive()) return null;
        if (value.getAsJsonPrimitive().isNumber()) return value.getAsDouble();
        String text = value.getAsString();
        if (!text.startsWith("$=")) return text;
        var result = JBeamExpressionEvaluator.evaluate(text, context);
        return result.ok() ? result.value() : null;
    }

    private static Double number(JsonElement element, BeamExpressionContext context) {
        Object result = value(element, context);
        return result instanceof Number number && Double.isFinite(number.doubleValue()) ? number.doubleValue() : null;
    }
}
