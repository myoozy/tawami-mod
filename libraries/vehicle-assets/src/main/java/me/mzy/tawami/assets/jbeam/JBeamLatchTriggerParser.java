package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.assets.material.RelaxedJson;
import me.mzy.tawami.assets.vehicle.AssetScanner;
import me.mzy.tawami.simulation.physics.LatchTrigger;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.PhysicsSpecs.Vec3;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.joml.Vector3d;
import org.slf4j.LoggerFactory;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Pattern;

/** Imports JBeam trigger tables and recognizes supported declarative latch actions. */
final class JBeamLatchTriggerParser {
    private static final String CONTROLLER = "controller\\.getControllerSafe\\(\\s*(['\"])([\\w.-]+)\\1\\s*\\)\\s*\\.";
    private static final Pattern DIRECT_TOGGLE = Pattern.compile(CONTROLLER + "toggleGroup\\(\\s*\\)\\s*;?");
    private static final Pattern HOOD_CATCH = Pattern.compile(CONTROLLER
            + "toggleGroupConditional\\(\\s*\\{\\s*\\{\\s*(['\"])([\\w.-]+)\\3\\s*,\\s*(['\"])attached\\5\\s*,\\s*"
            + "(['\"])vehicle\\.advancedCouplerControl\\.releaseHoodFirstInterior\\6\\s*\\}\\s*\\}\\s*\\)\\s*;?");

    private record Action(String group, String mustReleaseFirst) {}

    private JBeamLatchTriggerParser() {}

    static List<LatchTrigger> parse(List<JBeamAssembler.PartEntry> parts, SoftBodyVehicle vehicle,
                                    List<File> assetRoots, String namespace) {
        Map<String, Action> events = new HashMap<>();
        Map<String, String> links = new HashMap<>();
        Map<String, String> modernLinks = new HashMap<>();
        for (var part : parts) {
            for (Row row : rows(part.json, "events")) {
                String event = row.string("id");
                if (event == null) continue;
                String command = row.option("onDown");
                if (command == null) command = row.option("onUp");
                if (command == null) continue;
                bindAction(events, event, command, vehicle);
            }
            for (Row row : rows(part.json, "triggerEventLinks")) {
                String id = row.string("triggerid:triggers");
                String event = row.string("targeteventid:events");
                if (id != null && event != null && "action0".equals(row.string("action"))) {
                    links.put(id, event);
                }
            }
            for (Row row : rows(part.json, "triggerEventLinks2")) {
                String id = row.string("triggerid:triggers2");
                String action = row.string("inputaction");
                if (id != null && action != null && "action0".equals(row.string("triggerinput"))) {
                    modernLinks.put(id, action);
                }
            }
        }
        Map<String, Action> actions = new HashMap<>();
        if (!modernLinks.isEmpty() && !assetRoots.isEmpty()) {
            readActionMaps(actions, assetRoots, "common", vehicle);
            if (!"common".equalsIgnoreCase(namespace)) {
                readActionMaps(actions, assetRoots, namespace, vehicle);
            }
        }
        if ((events.isEmpty() || links.isEmpty()) && (actions.isEmpty() || modernLinks.isEmpty())) {
            return List.of();
        }

        NodeContainer nodes = vehicle.nodes;
        Vector3d center = new Vector3d();
        int finiteNodes = 0;
        for (int i = 0; i < nodes.count; i++) {
            Vector3d position = rest(nodes, i);
            if (position.isFinite()) {
                center.add(position);
                finiteNodes++;
            }
        }
        if (finiteNodes > 0) center.div(finiteNodes);

        Map<String, LatchTrigger> triggers = new LinkedHashMap<>();
        for (var part : parts) {
            addTriggers(triggers, part, "triggers", links, events, vehicle, center);
            addTriggers(triggers, part, "triggers2", modernLinks, actions, vehicle, center);
        }
        return List.copyOf(triggers.values());
    }

    private static void readActionMaps(Map<String, Action> groups, List<File> roots, String namespace,
                                       SoftBodyVehicle vehicle) {
        for (var entry : AssetScanner.INSTANCE.scan(roots, namespace).entries()) {
            if (!entry.logicalPath().endsWith(".interaction.json")) continue;
            try {
                JsonElement data = JsonParser.parseString(RelaxedJson.clean(
                        new String(entry.readBytes(), StandardCharsets.UTF_8)));
                if (!(data instanceof JsonObject map) || !(map.get("actions") instanceof JsonObject actions)) {
                    continue;
                }
                for (var action : actions.entrySet()) {
                    if (!(action.getValue() instanceof JsonObject fields)) continue;
                    String command = JBeamParser.getStringCell(fields.get("onDown"));
                    if (command == null) command = JBeamParser.getStringCell(fields.get("onUp"));
                    bindAction(groups, action.getKey(), command, vehicle);
                }
            } catch (IOException | com.google.gson.JsonParseException exception) {
                LoggerFactory.getLogger(JBeamLatchTriggerParser.class)
                        .warn("Could not read interaction map {}", entry.sourceAddress(), exception);
            }
        }
    }

    private static void bindAction(Map<String, Action> groups, String action, String command,
                                   SoftBodyVehicle vehicle) {
        groups.remove(action);
        if (command == null) return;
        var match = DIRECT_TOGGLE.matcher(command.trim());
        if (match.matches() && vehicle.couplers.hasLatchGroup(match.group(2))) {
            groups.put(action, new Action(match.group(2), null));
            return;
        }
        match = HOOD_CATCH.matcher(command.trim());
        if (match.matches() && vehicle.couplers.hasLatchGroup(match.group(2))
                && vehicle.couplers.hasLatchGroup(match.group(4))) {
            groups.put(action, new Action(match.group(2), match.group(4)));
        }
    }

    private static void addTriggers(Map<String, LatchTrigger> triggers, JBeamAssembler.PartEntry part,
                                    String section, Map<String, String> links, Map<String, Action> groups,
                                    SoftBodyVehicle vehicle, Vector3d center) {
        for (Row row : rows(part.json, section)) {
            String id = row.string("id");
            Action action = groups.get(links.get(id));
            if (id == null || action == null) continue;
            JsonElement size = row.cell("size");
            if ("box".equals(row.string("type")) && size != null && size.isJsonObject()
                    && vector(size, part.variables).equals(Vec3.ZERO)) {
                // A later part can use a zero-volume row to disable the inherited trigger.
                triggers.remove(id);
                continue;
            }
            LatchTrigger trigger = trigger(id, row, part.variables, vehicle, action, center);
            if (trigger != null) triggers.put(id, trigger);
        }
    }

    private static LatchTrigger trigger(String id, Row row, Map<String, Double> variables, SoftBodyVehicle vehicle,
                                        Action action, Vector3d center) {
        NodeContainer nodes = vehicle.nodes;
        Integer ref = nodes.nameToIndex.get(row.string("idref:"));
        Integer x = nodes.nameToIndex.get(row.string("idx:"));
        Integer y = nodes.nameToIndex.get(row.string("idy:"));
        if (ref == null || x == null || y == null || ref.equals(x) || ref.equals(y) || x.equals(y)) return null;
        if (row.cell("basetranslationglobal") != null || row.cell("basetranslationglobalelastic") != null
                || row.cell("basetranslationglobalrigid") != null) return null;

        String type = row.string("type");
        boolean sphere = "sphere".equals(type);
        JsonElement dimensions = row.cell("size");
        Vec3 size;
        if (sphere && dimensions != null && dimensions.isJsonPrimitive()) {
            Float radius = JBeamParser.evaluateBeamNGExpression(dimensions.getAsString(), variables);
            if (radius == null || !(radius > 0.0f) || !Float.isFinite(radius)) return null;
            size = new Vec3(radius, 0, 0);
        } else if ("box".equals(type)) {
            size = vector(dimensions, variables);
            if (size.equals(Vec3.ZERO)) return null;
        } else {
            return null;
        }

        Vec3 baseOffset = vector(row.cell("basetranslation"), variables);
        Vec3 translation = vector(row.cell("translation"), variables);
        Vec3 offset = new Vec3(baseOffset.x() + translation.x(), baseOffset.y() + translation.y(),
                baseOffset.z() + translation.z());
        Vec3 rotation = vector(row.cell("baserotation"), variables);
        Vec3 legacyRotation = vector(row.cell("rotation"), variables);
        Vector3d origin = rest(nodes, ref);
        Vector3d normal = rest(nodes, y).sub(origin).normalize()
                .cross(rest(nodes, x).sub(origin).normalize());
        if (!(normal.lengthSquared() > 1e-10)) return null;
        double outward = normal.dot(origin.sub(center)) >= 0 ? 1 : -1;
        String group = action.group();
        var endpoints = vehicle.couplers.latchEndpoints(group, nodes.partId[ref], nodes);
        var handle = endpoints == null
                ? new SoftBodyVehicle.LatchHandle(ref, 0, group, -1, 0)
                : new SoftBodyVehicle.LatchHandle(endpoints.flap(), 0, group, endpoints.body(), 0);
        return new LatchTrigger(id, handle, action.mustReleaseFirst(),
                ref, x, y, sphere, size, offset, rotation, legacyRotation, outward);
    }

    private static Vector3d rest(NodeContainer nodes, int i) {
        return new Vector3d(nodes.baseX[i], nodes.baseY[i], nodes.baseZ[i]);
    }

    private static Vec3 vector(JsonElement element, Map<String, Double> variables) {
        if (element == null || !element.isJsonObject()) return Vec3.ZERO;
        JsonObject object = element.getAsJsonObject();
        float x = JBeamParser.getFloatSafe(object, "x", 0.0f, variables);
        float y = JBeamParser.getFloatSafe(object, "y", 0.0f, variables);
        float z = JBeamParser.getFloatSafe(object, "z", 0.0f, variables);
        return Float.isFinite(x) && Float.isFinite(y) && Float.isFinite(z) ? new Vec3(x, y, z) : Vec3.ZERO;
    }

    private static List<Row> rows(JsonObject part, String name) {
        JsonElement section = part.get(name);
        if (section == null || !section.isJsonArray()) return List.of();
        List<Row> rows = new ArrayList<>();
        Map<String, Integer> columns = new HashMap<>();
        boolean header = true;
        for (JsonElement element : section.getAsJsonArray()) {
            if (!element.isJsonArray()) continue;
            JsonArray cells = element.getAsJsonArray();
            if (header) {
                for (int i = 0; i < cells.size(); i++) {
                    String field = JBeamParser.getStringCell(cells.get(i));
                    if (field != null) columns.put(field.toLowerCase(Locale.ROOT), i);
                }
                header = false;
            } else {
                rows.add(new Row(columns, cells));
            }
        }
        return rows;
    }

    private record Row(Map<String, Integer> columns, JsonArray cells) {
        JsonElement cell(String key) {
            Integer index = columns.get(key);
            return index == null || index >= cells.size() ? null : cells.get(index);
        }

        String string(String key) {
            return JBeamParser.getStringCell(cell(key));
        }

        String option(String key) {
            for (int i = cells.size() - 1; i >= 0; i--) {
                JsonElement item = cells.get(i);
                if (!item.isJsonObject()) continue;
                String value = JBeamParser.getStringCell(item.getAsJsonObject().get(key));
                if (value != null) return value;
            }
            return string(key.toLowerCase(Locale.ROOT));
        }
    }
}
