/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.PhysicsSpecs;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/** Public-documentation input adapter. See docs/designs/pressure-wheel-parser.md. */
public final class JBeamPressureWheelsParser {
    private JBeamPressureWheelsParser() {}

    public static void parsePressureWheels(JsonArray table, SoftBodyVehicle vehicle,
            JBeamAssembler.PartEntry entry, JsonObject blackboard) {
        if (table == null) return;
        List<String> columns = null;
        boolean localDisableTouched = false;
        for (JsonElement item : table) {
            if (item.isJsonObject()) {
                JsonObject obj = item.getAsJsonObject();
                if (obj.has("disable") || obj.has("disable:")) localDisableTouched = true;
                overlay(blackboard, obj);
                continue;
            }
            if (!item.isJsonArray()) continue;
            JsonArray row = item.getAsJsonArray();
            if (columns == null) {
                columns = new ArrayList<>();
                for (JsonElement cell : row) columns.add(cell.isJsonPrimitive()
                        && cell.getAsJsonPrimitive().isString() ? key(cell.getAsString()) : "");
                continue;
            }
            JsonObject values = blackboard.deepCopy();
            for (int i = 0; i < Math.min(columns.size(), row.size()); i++) {
                if (!row.get(i).isJsonObject() && !columns.get(i).isEmpty())
                    values.add(columns.get(i), row.get(i).deepCopy());
            }
            boolean rowDisableSet = false;
            // All row dictionaries have row scope, including an abbreviated row's final cell.
            for (JsonElement cell : row) {
                if (cell.isJsonObject()) {
                    JsonObject obj = cell.getAsJsonObject();
                    if (obj.has("disable") || obj.has("disable:")) rowDisableSet = true;
                    overlay(values, obj);
                }
            }
            Fields fields = new Fields(values, entry.expressionContext());
            if (fields.bool("disable", false)) {
                if (!rowDisableSet && !localDisableTouched) {
                    String disabledName = fields.string("name", "");
                    if (!disabledName.isBlank()) {
                        System.err.println("[pressureWheels] skipped wheel '" + disabledName
                                + "': disabled via inherited blackboard (part=" + entry.partName + ")");
                    }
                }
                continue;
            }
            PreparedWheel prepared = prepare(fields, vehicle, entry.partName);
            if (prepared == null) continue;
            WheelContainer wheels = vehicle.wheels;
            String name = prepared.hub().wheelName();
            Integer existing = wheels.nameToIndex.get(name);
            if (existing == null) wheels.generateHub(prepared.hub());
            int wheel = wheels.nameToIndex.get(name);
            if (prepared.tire() != null && wheels.tireRadius[wheel] == 0.0f)
                wheels.generateTire(prepared.tire());
            wheels.nodeArmNode[wheel] = prepared.nodeArm();
            wheels.setBrakeCouplingNode(wheel, prepared.nodeCoupling());
            wheels.setReactionNodes(wheel, prepared.torqueCoupling(), prepared.torqueArm(), prepared.torqueArm2());
            // Brakes also apply to hub-only wheels; generateTire is not required for metadata.
            wheels.brakeTorque[wheel] = (float) fields.nonnegative("brakeTorque", 0);
            wheels.parkingTorque[wheel] = (float) fields.nonnegative("parkingTorque", 0);
            wheels.brakeSpring[wheel] = (float) fields.nonnegative("brakeSpring", 10);
            wheels.brakeInputSplit[wheel] = (float) fields.unit("brakeInputSplit", 1);
            wheels.brakeSplitCoef[wheel] = (float) fields.unit("brakeSplitCoef", 1);
            wheels.brakePressureInDelay[wheel] = (float) fields.nonnegative("brakePressureInDelay", 0);
            wheels.brakePressureOutDelay[wheel] = (float) fields.nonnegative("brakePressureOutDelay", 0);
        }
    }

    private static String key(String raw) {
        int colon = raw.indexOf(':');
        return colon < 0 ? raw : raw.substring(0, colon);
    }

    private static void overlay(JsonObject target, JsonObject source) {
        for (var item : source.entrySet()) target.add(key(item.getKey()), item.getValue().deepCopy());
    }

    record PreparedWheel(PhysicsSpecs.WheelHubSpec hub, PhysicsSpecs.WheelTireSpec tire,
                         int nodeArm, int nodeCoupling, int torqueCoupling, int torqueArm, int torqueArm2) {}

    /** Resolves the entire row before any geometry is appended. Package-visible for contract tests. */
    static PreparedWheel prepare(JsonObject input, SoftBodyVehicle vehicle, Map<String, Double> variables) {
        JsonObject canonical = new JsonObject();
        overlay(canonical, input);
        return prepare(new Fields(canonical, BeamExpressionContext.ofVariables(variables)), vehicle, "");
    }

    private static PreparedWheel prepare(Fields f, SoftBodyVehicle vehicle, String partName) {
        String partTag = (partName == null || partName.isBlank()) ? "" : " (part=" + partName + ")";
        String name = f.string("name", "");
        int n1 = f.node("node1", vehicle), n2 = f.node("node2", vehicle);
        if (name.isBlank()) {
            JsonElement rawName = f.json().get("name");
            if (rawName != null && !rawName.isJsonNull()) {
                System.err.println("[pressureWheels] skipped wheel: blank/unresolved name (raw=" + rawName + ")" + partTag);
            }
            return null;
        }
        if (n1 < 0 || n2 < 0 || n1 == n2) {
            System.err.println("[pressureWheels] skipped wheel '" + name + "': invalid axle nodes (node1="
                    + f.value("node1") + "->" + n1 + ", node2=" + f.value("node2") + "->" + n2 + ")" + partTag);
            return null;
        }
        NodeContainer nodes = vehicle.nodes;
        double dx = nodes.posX[n2] - (double) nodes.posX[n1];
        double dy = nodes.posY[n2] - (double) nodes.posY[n1];
        double dz = nodes.posZ[n2] - (double) nodes.posZ[n1];
        double axleWidth = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (!Double.isFinite(axleWidth) || axleWidth <= 1e-9) {
            System.err.println("[pressureWheels] skipped wheel '" + name + "': zero/nonfinite axleWidth" + partTag);
            return null;
        }
        double authoredRays = f.number("numRays", 10);
        if (authoredRays != Math.rint(authoredRays) || authoredRays < 4 || authoredRays % 2 != 0) {
            System.err.println("[pressureWheels] skipped wheel '" + name + "': invalid numRays=" + authoredRays + partTag);
            return null;
        }
        int rays = (int) Math.min(authoredRays, WheelContainer.MAX_RAYS);
        Integer existing = vehicle.wheels.nameToIndex.get(name);
        if (existing != null) {
            // Reuse is only meaningful for the same axle; never cross-wire a second row's tire.
            if (vehicle.wheels.node1[existing] != n1 || vehicle.wheels.node2[existing] != n2) {
                System.err.println("[pressureWheels] skipped wheel '" + name + "': existing wheel axle mismatch" + partTag);
                return null;
            }
            rays = vehicle.wheels.numRays[existing];
        }
        int direction = (int) f.number("wheelDir", 1);
        if (f.number("wheelDir", 1) != direction || Math.abs(direction) != 1) {
            System.err.println("[pressureWheels] skipped wheel '" + name + "': invalid wheelDir=" + f.value("wheelDir") + partTag);
            return null;
        }
        double radius = f.positive("radius", 0.5);
        double hubRadius = f.positive("hubRadius", radius * 0.65);
        double hubWidth = f.positive("hubWidth", axleWidth);
        double tireWidth = f.positive("tireWidth", axleWidth);
        double offset = f.number("wheelOffset", 0);
        double tireMass = f.positive("nodeWeight", 25) * 2 * rays;
        double hubMass = f.positive("hubNodeWeight", 25) * 2 * rays;
        tireMass = f.positive("tireWeight", tireMass);
        hubMass = f.positive("hubWeight", hubMass);
        double transfer = tireMass * f.unit("hubWeightGainRatio", 0);
        boolean hasTire = f.bool("hasTire", true);
        if (hasTire && radius <= hubRadius) {
            System.err.println("[pressureWheels] skipped wheel '" + name + "': radius(" + radius + ") <= hubRadius(" + hubRadius + ")" + partTag);
            return null;
        }
        if (hasTire) { hubMass += transfer; tireMass -= transfer; }
        // A ratio of one would make massless solver nodes; keep the authored row out of the solver.
        if (hasTire && tireMass <= 0) {
            System.err.println("[pressureWheels] skipped wheel '" + name + "': nonpositive tireMass(" + tireMass + ")" + partTag);
            return null;
        }
        double friction = f.nonnegative("frictionCoef", 1);
        double spring = f.nonnegative("beamSpring", 4_300_000);
        double damp = f.nonnegative("beamDamp", 580);
        double deform = f.nonnegative("beamDeform", 220_000);
        double strength = f.nonnegative("beamStrength", Float.MAX_VALUE);
        double hs = f.nonnegative("hubBeamSpring", spring), hd = f.nonnegative("hubBeamDamp", damp);
        double hdef = f.nonnegative("hubBeamDeform", deform), hstr = f.nonnegative("hubBeamStrength", strength);
        int arm = f.node("nodeArm", vehicle);
        int stabilizer = f.node("nodeS", vehicle);
        var hub = new PhysicsSpecs.WheelHubSpec(name, n1, n2,
                stabilizer < 0 ? null : stabilizer, arm < 0 ? null : arm, direction, rays,
                hubRadius, hubWidth, offset, hubMass / (2 * rays), f.nonnegative("hubFrictionCoef", friction),
                hs, hd, hdef, hstr,
                f.nonnegative("hubTreadBeamSpring", hs), f.nonnegative("hubTreadBeamDamp", hd),
                f.nonnegative("hubPeripheryBeamSpring", hs), f.nonnegative("hubPeripheryBeamDamp", hd),
                f.nonnegative("hubSideBeamSpring", hs), f.nonnegative("hubSideBeamDamp", hd),
                f.nonnegative("hubReinfBeamSpring", f.nonnegative("hubSideBeamSpring", hs)), f.nonnegative("hubReinfBeamDamp", f.nonnegative("hubSideBeamDamp", hd)),
                false, false, false, "", f.groups("hubGroup"),
                false, "", "", false, false, false, 0, 0, 0,
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "", 0, 0);
        PhysicsSpecs.WheelTireSpec tire = null;
        if (hasTire) {
            Beam tread = f.beam("wheelTreadBeam", spring, damp, deform, strength);
            Beam periphery = f.beam("wheelPeripheryBeam", spring, damp, deform, strength);
            Beam side = f.beam("wheelSideBeam", 0, 0, deform, strength);
            Beam reinforcement = f.beam("wheelReinfBeam", spring, damp, deform, strength);
            double expansionSpring = f.nonnegative("wheelSideBeamSpringExpansion", side.spring());
            double expansionDamp = f.nonnegative("wheelSideBeamDampExpansion", side.damp());
            boolean lbeams = f.boolAlias("enableTireLbeams", "enableTireLBeams", false);
            tire = new PhysicsSpecs.WheelTireSpec(name, n1, n2, direction, rays,
                    radius, tireWidth, offset, tireMass / (2 * rays), friction,
                    f.nonnegative("pressurePSI", 30), f.nonnegative("slidingFrictionCoef", friction),
                    f.positive("stribeckVelMult", 1), f.positive("stribeckExponent", 1.75),
                    f.unit("treadCoef", 1), f.nonnegative("noLoadCoef", 1),
                    f.nonnegative("loadSensitivitySlope", 0), f.nonnegative("fullLoadCoef", 1),
                    f.unit("softnessCoef", 0.6), 0, 0, 0,
                    tread.spring(), tread.damp(), tread.deform(), tread.strength(),
                    periphery.spring(), periphery.damp(), periphery.deform(), periphery.strength(),
                    side.spring(), side.damp(), expansionSpring, expansionDamp,
                    f.nonnegative("wheelSideTransitionZone", 0), side.deform(), side.strength(),
                    reinforcement.spring(), reinforcement.damp(), reinforcement.deform(), reinforcement.strength(),
                    f.nonnegative("wheelTreadReinfBeamSpring", tread.spring()),
                    f.nonnegative("wheelTreadReinfBeamDamp", tread.damp()),
                    f.nonnegative("wheelPeripheryReinfBeamSpring", periphery.spring()),
                    f.nonnegative("wheelPeripheryReinfBeamDamp", periphery.damp()),
                    f.nonnegative("wheelSideReinfBeamSpring", side.spring()),
                    f.nonnegative("wheelSideReinfBeamDamp", side.damp()),
                    f.nonnegative("wheelSideReinfBeamSpringExpansion", expansionSpring),
                    f.nonnegative("wheelSideReinfBeamDampExpansion", expansionDamp),
                    lbeams, f.bool("enableTireReinfBeams", false),
                    f.bool("enableTireSideReinfBeams", false), f.bool("enableTreadReinfBeams", false),
                    f.bool("enableTirePeripheryReinfBeams", false), false, 0, 0,
                    false, false, false, false, "", f.groups("group"),
                    f.nonnegative("brakeTorque", 0), f.nonnegative("parkingTorque", 0),
                    f.nonnegative("brakeSpring", 10), false, 0, 0, "", "", 0, "",
                    f.unit("brakeInputSplit", 1), f.unit("brakeSplitCoef", 1),
                    0, 0, 0, false, 0, 0,
                    f.nonnegative("brakePressureInDelay", 0), f.nonnegative("brakePressureOutDelay", 0));
        }
        return new PreparedWheel(hub, tire, arm, f.node("nodeCoupling", vehicle),
                f.node("torqueCoupling", vehicle), f.node("torqueArm", vehicle), f.node("torqueArm2", vehicle));
    }

    private record Beam(double spring, double damp, double deform, double strength) {}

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
        boolean boolAlias(String primary, String alias, boolean fallback) {
            return json.has(primary) ? bool(primary, fallback) : bool(alias, fallback);
        }
        String string(String name, String fallback) {
            Object v = value(name);
            return v instanceof String s ? s : fallback;
        }
        List<String> groups(String name) {
            JsonElement cell = json.get(name);
            if (cell == null || cell.isJsonNull()) return List.of();
            return JBeamParser.parseGroups(cell, context);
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
        Beam beam(String prefix, double spring, double damp, double deform, double strength) {
            return new Beam(nonnegative(prefix + "Spring", spring), nonnegative(prefix + "Damp", damp),
                    nonnegative(prefix + "Deform", deform), nonnegative(prefix + "Strength", strength));
        }
    }
}
