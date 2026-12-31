// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.PhysicsSpecs;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;

import java.util.ArrayList;
import java.util.List;

/**
 * Public-documentation adapter for JBeam {@code rotators} sections
 * (https://documentation.beamng.com/modding/vehicle/sections/rotators/).
 *
 * <p>Tawami models a rotator as a lightweight, non-colliding, tire-free 4-ray hub
 * surrogate mounted on the authored {@code node1}–{@code node2} axis so powertrain
 * shafts and service/parking brake torques can couple to it without colliding with
 * the chassis or ground. Driven {@code group} physical meshes/propellers are not
 * directly torqued by this surrogate.
 */
public final class JBeamRotatorsParser {
    private static final int SURROGATE_RAYS = 4;
    private static final double DEFAULT_RADIUS = 0.15;
    private static final double MIN_RADIUS = 0.05;
    // 8 nodes * 0.25 kg = 2.0 kg; with spring 50_000 N/m, omega_n * dt ≈ 0.22 at 2000 Hz.
    private static final double SURROGATE_NODE_MASS = 0.25;
    private static final double SURROGATE_SPRING = 50_000.0;
    private static final double SURROGATE_DAMP = 40.0;

    private JBeamRotatorsParser() {}

    public static void parseRotators(JsonArray table, SoftBodyVehicle vehicle,
                                     JBeamAssembler.PartEntry entry, JsonObject blackboard) {
        if (table == null) return;
        List<String> columns = null;
        for (JsonElement item : table) {
            if (item.isJsonObject()) {
                overlay(blackboard, item.getAsJsonObject());
                continue;
            }
            if (!item.isJsonArray()) continue;
            JsonArray row = item.getAsJsonArray();
            if (columns == null) {
                columns = new ArrayList<>();
                for (JsonElement cell : row) {
                    columns.add(cell.isJsonPrimitive() && cell.getAsJsonPrimitive().isString()
                            ? key(cell.getAsString()) : "");
                }
                continue;
            }
            JsonObject values = blackboard.deepCopy();
            for (int i = 0; i < Math.min(columns.size(), row.size()); i++) {
                if (!row.get(i).isJsonObject() && !columns.get(i).isEmpty()) {
                    values.add(columns.get(i), row.get(i).deepCopy());
                }
            }
            for (JsonElement cell : row) {
                if (cell.isJsonObject()) overlay(values, cell.getAsJsonObject());
            }
            Fields f = new Fields(values, entry.expressionContext());
            if (f.bool("disable", false)) continue;
            String name = f.string("name", "");
            int n1 = f.node("node1", vehicle);
            int n2 = f.node("node2", vehicle);
            if (name.isBlank() || n1 < 0 || n2 < 0 || n1 == n2) continue;

            NodeContainer nodes = vehicle.nodes;
            double dx = nodes.posX[n2] - (double) nodes.posX[n1];
            double dy = nodes.posY[n2] - (double) nodes.posY[n1];
            double dz = nodes.posZ[n2] - (double) nodes.posZ[n1];
            double axleWidth = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (!Double.isFinite(axleWidth) || axleWidth <= 1e-9) continue;

            int direction = (int) f.number("wheelDir", 1);
            if (f.number("wheelDir", 1) != direction || Math.abs(direction) != 1) direction = 1;
            double radius = Math.max(MIN_RADIUS, f.positive("radius", DEFAULT_RADIUS));
            double offset = f.number("wheelOffset", 0.0);
            int arm = f.node("nodeArm", vehicle);
            int stabilizer = f.node("nodeS", vehicle);

            WheelContainer wheels = vehicle.wheels;
            if (!wheels.nameToIndex.containsKey(name)) {
                var hub = new PhysicsSpecs.WheelHubSpec(
                        name, n1, n2,
                        stabilizer < 0 ? null : stabilizer,
                        arm < 0 ? null : arm,
                        direction, SURROGATE_RAYS,
                        radius, axleWidth, offset,
                        SURROGATE_NODE_MASS, 0.0,
                        SURROGATE_SPRING, SURROGATE_DAMP, Float.MAX_VALUE, Float.MAX_VALUE,
                        SURROGATE_SPRING, SURROGATE_DAMP,
                        SURROGATE_SPRING, SURROGATE_DAMP,
                        SURROGATE_SPRING, SURROGATE_DAMP,
                        SURROGATE_SPRING, SURROGATE_DAMP,
                        false, false, false, "", List.of(),
                        false, "", "", false, false, false, 0, 0, 0,
                        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "", 0, 0);
                wheels.generateRotatorHub(hub);
            }
            Integer wheelIdx = wheels.nameToIndex.get(name);
            if (wheelIdx == null) continue;
            wheels.nodeArmNode[wheelIdx] = arm;
            wheels.setBrakeCouplingNode(wheelIdx, f.node("nodeCoupling", vehicle));
            wheels.setReactionNodes(wheelIdx, f.node("torqueCoupling", vehicle),
                    f.node("torqueArm", vehicle), f.node("torqueArm2", vehicle));
            wheels.brakeTorque[wheelIdx] = (float) f.nonnegative("brakeTorque", 0);
            wheels.parkingTorque[wheelIdx] = (float) f.nonnegative("parkingTorque", 0);
            wheels.brakeSpring[wheelIdx] = (float) f.nonnegative("brakeSpring", 10);
            wheels.brakeInputSplit[wheelIdx] = (float) f.unit("brakeInputSplit", 1);
            wheels.brakeSplitCoef[wheelIdx] = (float) f.unit("brakeSplitCoef", 1);
            wheels.brakePressureInDelay[wheelIdx] = (float) f.nonnegative("brakePressureInDelay", 0);
            wheels.brakePressureOutDelay[wheelIdx] = (float) f.nonnegative("brakePressureOutDelay", 0);
        }
    }

    private static String key(String raw) {
        int colon = raw.indexOf(':');
        return colon < 0 ? raw : raw.substring(0, colon);
    }

    private static void overlay(JsonObject target, JsonObject source) {
        for (var item : source.entrySet()) {
            target.add(key(item.getKey()), item.getValue().deepCopy());
        }
    }

    private record Fields(JsonObject json, BeamExpressionContext context) {
        Object value(String name) {
            JsonElement cell = json.get(name);
            if (cell == null || !cell.isJsonPrimitive()) return null;
            JsonPrimitive p = cell.getAsJsonPrimitive();
            if (p.isBoolean()) return p.getAsBoolean();
            if (p.isNumber()) return p.getAsDouble();
            String text = p.getAsString();
            if (text.startsWith("$")) {
                var result = JBeamExpressionEvaluator.evaluate(text, context);
                return result.ok() ? result.value() : null;
            }
            return text.isEmpty() ? null : text;
        }

        double number(String name, double fallback) {
            Object v = value(name);
            if (v instanceof String text) {
                if (text.equals("FLT_MAX")) return Float.MAX_VALUE;
                try { v = Double.parseDouble(text); } catch (NumberFormatException ignored) { return fallback; }
            }
            return v instanceof Number n && Double.isFinite(n.doubleValue())
                    && Math.abs(n.doubleValue()) <= Float.MAX_VALUE ? n.doubleValue() : fallback;
        }

        double nonnegative(String name, double fallback) {
            double n = number(name, fallback);
            return n >= 0 ? n : fallback;
        }

        double positive(String name, double fallback) {
            double n = number(name, fallback);
            return n > 0 ? n : fallback;
        }

        double unit(String name, double fallback) {
            double n = number(name, fallback);
            return n >= 0 && n <= 1 ? n : fallback;
        }

        boolean bool(String name, boolean fallback) {
            Object v = value(name);
            return v instanceof Boolean b ? b : fallback;
        }

        String string(String name, String fallback) {
            Object v = value(name);
            return v instanceof String s ? s : fallback;
        }

        int node(String name, SoftBodyVehicle vehicle) {
            Object v = value(name);
            if (v instanceof Number n && n.doubleValue() == 9999) return -1;
            String id = v instanceof String s ? s : v instanceof Number n ? numericId(n) : null;
            return id == null || id.equals("9999") ? -1 : vehicle.nodes.nameToIndex.getOrDefault(id, -1);
        }

        private static String numericId(Number n) {
            double d = n.doubleValue();
            return Double.isFinite(d) && d == Math.rint(d) ? Long.toString((long) d) : null;
        }
    }
}
