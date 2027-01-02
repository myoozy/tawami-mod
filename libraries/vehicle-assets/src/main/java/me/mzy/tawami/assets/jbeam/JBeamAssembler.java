package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.CouplerRegistry;
import me.mzy.tawami.simulation.physics.PhysicsSpecs;
import me.mzy.tawami.simulation.physics.SlotTransform;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.VehicleConfiguration;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Assembles a complete physical vehicle from JBeam part definitions
 * Uses a two-pass assembly process to ensure valid node connections before structural elements
 */
public class JBeamAssembler {
    private static final java.util.regex.Pattern SLOT_OPERATION =
            java.util.regex.Pattern.compile("node(Rotate|Offset|Move)([1-9]?)");
    private int currentPartId = 0;
    private final List<java.io.File> assetRoots;

    public JBeamAssembler() { this(List.of()); }
    public JBeamAssembler(List<java.io.File> assetRoots) { this.assetRoots=List.copyOf(assetRoots); }

    /**
     * Lightweight data structure to temporarily store valid parts during assembly
     */
    public static class PartEntry {
        JsonObject json;
        int partId;
        String partName;
        SlotTransform transform;
        final PartEntry parent;
        final JsonObject slotModifier;
        final Map<String, Double> slotVariablesSnapshot;
        boolean duplicateMount;

        public Map<String, Double> variables;
        public BeamExpressionContext expressionContext;

        public PartEntry(JsonObject j, int id, String name, SlotTransform transform, Map<String, Double> variables) {
            this(j, id, name, transform, variables, null, null, null);
        }

        PartEntry(JsonObject j, int id, String name, SlotTransform transform, Map<String, Double> variables,
                  PartEntry parent, JsonObject slotModifier, Map<String, Double> slotVariablesSnapshot) {
            this.json = j;
            this.partId = id;
            this.partName = name;
            this.transform = transform;
            this.variables = variables;
            this.parent = parent;
            this.slotModifier = slotModifier;
            this.slotVariablesSnapshot = slotVariablesSnapshot;
            this.expressionContext = BeamExpressionContext.ofVariables(variables);
        }

        public BeamExpressionContext expressionContext() {
            return expressionContext != null ? expressionContext : BeamExpressionContext.ofVariables(variables);
        }
    }

    public boolean assembleVehicle(
            String rootPartName,
            Map<String, String> userConfig,
            Map<String, JsonObject> registry,
            SoftBodyVehicle vehicle)
    {
        return assembleVehicle(rootPartName, new VehicleConfiguration(userConfig, Map.of()), registry, vehicle);
    }

    public boolean assembleVehicle(String rootPartName, VehicleConfiguration configuration,
                                   Map<String, JsonObject> registry, SoftBodyVehicle vehicle)
    {
        try {
            Map<String, String> userConfig = configuration.parts();
            List<PartEntry> activeParts = new ArrayList<>();
            CouplerRegistry couplerRegistry = new CouplerRegistry();
            Map<String, String[]> vehicleRailMap = new HashMap<>();
            Map<String, Double> globalVariables = new HashMap<>(configuration.variables());

            // Phase 0: Recursively collect all required parts before assembly.
            // Most official vehicles name their main part after the vehicle
            // namespace, but exported/mod vehicles are only required to identify
            // it with slotType "main" (Automation uses names such as
            // Camso_<namespace>_core).
            String assemblyRootName = resolveAssemblyRootName(rootPartName, registry);
            if (assemblyRootName == null) {
                return false;
            }
            JsonObject rootPart = registry.get(assemblyRootName);
            List<PartEntry> collectedParts = new ArrayList<>();
            java.util.Set<String> untransformedPartNames = new java.util.HashSet<>();
            collectPartsRecursive(assemblyRootName, rootPart, userConfig, registry,
                    collectedParts, untransformedPartNames, "", null, null, null, globalVariables, configuration.variables());

            // Occupants supply camera metadata only: never let their body physics,
            // meshes or props enter the vehicle-wide assembly or binding pools.
            List<PartEntry> occupants = collectedParts.stream()
                    .filter(entry -> !entry.duplicateMount)
                    .filter(entry -> OccupantCameraParser.isOccupant(entry.json)).toList();
            for (PartEntry entry : collectedParts) {
                if (!entry.duplicateMount && !OccupantCameraParser.isOccupant(entry.json)) {
                    activeParts.add(entry);
                }
            }

            // Expressions in slot transforms (nodeMove/nodeOffset/nodeRotate/variables)
            // and in part sections may reference vehicle-wide components contributed by
            // any selected part, so merge components before evaluating slot transforms.
            JsonObject preAssembled = JBeamPartMerger.mergeParts(
                    activeParts.stream().map(entry -> entry.json).toList());
            Map<String, Object> componentsRoot = expressionRoot(preAssembled);
            BeamExpressionContext vehicleContext = BeamExpressionContext.of(globalVariables, componentsRoot);
            for (PartEntry entry : collectedParts) {
                resolveSlotTransform(entry, vehicleContext, componentsRoot);
            }

            // Shared parts and component-driven parts may generate different node IDs,
            // beam endpoints and mesh groups via "$=..." string expressions.
            // Never write evaluated names back into the shared registry.
            boolean rewroteSlotNames = false;
            for (PartEntry entry : activeParts) {
                JsonObject rewritten = resolvePartStringExpressions(entry.json, entry.expressionContext());
                if (rewritten != null) {
                    entry.json = rewritten;
                    rewroteSlotNames = true;
                }
            }

            JsonObject assembledData = rewroteSlotNames
                    ? JBeamPartMerger.mergeParts(activeParts.stream().map(entry -> entry.json).toList())
                    : preAssembled;
            GlowMapCompiler.load(assembledData, vehicle.lamps);
            if (rewroteSlotNames) {
                BeamExpressionContext refreshedContext = BeamExpressionContext.of(
                        globalVariables, expressionRoot(assembledData));
                for (PartEntry entry : collectedParts) {
                    entry.expressionContext = entry.transform.seatVariables.isEmpty()
                            ? refreshedContext
                            : BeamExpressionContext.overlay(entry.transform.seatVariables, refreshedContext);
                }
            }

            System.out.println("Starting multi-Pass Assembly");
            System.out.println("Collected " + activeParts.size() + " valid part modules.");

            // Pass 1: Create all nodes FIRST
            for (PartEntry entry : activeParts) {
                if (entry.json.has("nodes")) {
                    JBeamParser.parseNodes(entry.json.getAsJsonArray("nodes"), vehicle, entry, couplerRegistry);
                }
                JBeamParser.parseAdvancedCouplers(entry.json, entry.expressionContext(), couplerRegistry);
            }
            // Internal camera rows define their own nodes and link to ordinary
            // nodes from any active part, so parse them after the node pass.
            for (PartEntry entry : activeParts) {
                if (entry.json.has("camerasInternal") && entry.json.get("camerasInternal").isJsonArray()) {
                    JBeamCameraParser.parseInternal(
                            entry.json.getAsJsonArray("camerasInternal"), vehicle, entry);
                }
                JBeamCameraParser.parseMetadata(entry.json, vehicle, entry);
            }
            System.out.println("✅ Pass 1 Complete: Nodes spawned | Total nodes: " + vehicle.nodes.count);
            for (PartEntry occupant : occupants) {
                OccupantCameraParser.parse(occupant, vehicle);
            }

            // Pass 2: Build all structural connections (beams, surfaces, joints)
            for (PartEntry entry : activeParts) {
                if (entry.json.has("beams")) {
                    JBeamParser.parseBeams(entry.json.getAsJsonArray("beams"), vehicle, entry);
                }
                if (entry.json.has("hydros")) {
                    JBeamParser.parseHydros(entry.json.getAsJsonArray("hydros"), vehicle, entry);
                }
                if (entry.json.has("triangles")) {
                    JBeamParser.parseTriangles(entry.json.getAsJsonArray("triangles"), vehicle, entry);
                }
                if (entry.json.has("torsionbars")) {
                    JBeamParser.parseTorsionbars(entry.json.getAsJsonArray("torsionbars"), vehicle, entry);
                }
                if (entry.json.has("torsionHydros")) {
                    JBeamParser.parseTorsionHydros(
                            entry.json.getAsJsonArray("torsionHydros"), vehicle, entry);
                }
                if (entry.json.has("rails")) {
                    JBeamParser.parseRails(entry.json.getAsJsonObject("rails"), vehicleRailMap);
                }
                if (entry.json.has("flexbodies")) {
                    // Flexbody 也需要接受空间变换矩阵以正确渲染位移
                    JBeamParser.parseFlexbodies(entry.json.getAsJsonArray("flexbodies"),
                            vehicle, rootPartName, entry, entry.expressionContext());
                }
                if (entry.json.has("props")) {
                    JBeamParser.parseProps(entry.json.getAsJsonArray("props"),
                            vehicle, rootPartName, entry, entry.expressionContext());
                }
            }
            // Resolve slidenodes after every part has registered its rails so cross-part
            // rail references do not depend on part traversal order.
            for (PartEntry entry : activeParts) {
                if (entry.json.has("slidenodes")) {
                    JBeamParser.parseSlidenodes(entry.json.getAsJsonArray("slidenodes"), vehicleRailMap, vehicle, entry);
                }
            }
            int beamsCount = vehicle.normalBeams.count + vehicle.supportBeams.count + vehicle.boundedBeams.count;
            System.out.println("✅ Pass 2 Complete: Structures built | Total beams: " + beamsCount);

            // Pass 3: 逆向解析车轮与旋转体 (rotators)
            System.out.println("Assembling Wheels");
            JsonObject wheelConfigBlackboard = new JsonObject();
            JsonObject rotatorConfigBlackboard = new JsonObject();
            for (PartEntry entry : activeParts) {
                if (entry.json.has("pressureWheels")) {
                    JBeamPressureWheelsParser.parsePressureWheels(
                            entry.json.getAsJsonArray("pressureWheels"),
                            vehicle,
                            entry,
                            wheelConfigBlackboard
                    );
                }
                if (entry.json.has("rotators")) {
                    JBeamRotatorsParser.parseRotators(
                            entry.json.getAsJsonArray("rotators"),
                            vehicle,
                            entry,
                            rotatorConfigBlackboard
                    );
                }
                for (String legacySection : List.of("hubWheels", "wheels")) {
                    if (entry.json.has(legacySection) && entry.json.get(legacySection).isJsonArray()
                            && entry.json.getAsJsonArray(legacySection).size() > 1) {
                        System.err.println("[wheels] part '" + entry.partName
                                + "' contains unsupported section '" + legacySection + "'");
                    }
                }
            }
            System.out.println("✅ Pass 3 Complete: Wheels generated.");

            // Powertrain owns recursive tuning/components overlays and per-source table scope.
            // It must not inherit the legacy section merger's shallow dictionary replacement.
            List<Map<String,Object>> powertrainParts = me.mzy.tawami.assets.jbeam.powertrain.PowertrainCsvIncludes.resolve(
                    activeParts.stream().map(entry -> toExpressionObject(entry.json)).toList(), assetRoots);
            me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(vehicle.powertrain,
                    powertrainParts, globalVariables, activeParts.stream().map(entry -> entry.partName).toList());
            // Controller instances are resolved against the named beams below, in
            // SoftBodyVehicle.finalizePhysicsSetup, after every part has been built.
            vehicle.setAdaptiveDamperSpecs(
                    AdaptiveDamperParser.parsePart(assembledData, globalVariables));

            // Pass 4: Resolve Couplers
            System.out.println("Resolving Couplers");
            int attachedCount = 0;
            for (CouplerRegistry.DirectCouplerDef direct : couplerRegistry.directDefinitions) {
                if (addSpawnCoupler(vehicle, direct.node1, direct.node2,
                        direct.startRadius, direct.latchSpeed, direct.strength,
                        direct.lockRadius, direct.breakGroup, direct.controllerName)) {
                    attachedCount++;
                }
            }
            for (CouplerRegistry.CouplerDef source : couplerRegistry.definitions) {
                if (source.couplerTag != null && !source.couplerTag.isEmpty()) {
                    CouplerRegistry.CouplerDef bestTarget = null;
                    double minDistanceSq = Double.MAX_VALUE;
                    Integer sourceIdx = vehicle.nodes.nameToIndex.get(source.nodeName);
                    if (sourceIdx == null) continue;
                    double sx = vehicle.nodes.posX[sourceIdx], sy = vehicle.nodes.posY[sourceIdx], sz = vehicle.nodes.posZ[sourceIdx];

                    for (CouplerRegistry.CouplerDef target : couplerRegistry.definitions) {
                        if (source != target && source.couplerTag.equals(target.tag)) {
                            Integer targetIdx = vehicle.nodes.nameToIndex.get(target.nodeName);
                            if (targetIdx == null) continue;

                            double dx = sx - vehicle.nodes.posX[targetIdx], dy = sy - vehicle.nodes.posY[targetIdx], dz = sz - vehicle.nodes.posZ[targetIdx];
                            double distSq = dx * dx + dy * dy + dz * dz;

                            if (distSq <= source.startRadius * source.startRadius && distSq < minDistanceSq) {
                                minDistanceSq = distSq;
                                bestTarget = target;
                            }
                        }
                    }

                    if (bestTarget != null) {
                        double effectiveStrength = Math.min(source.strength, bestTarget.strength);
                        if (addSpawnCoupler(vehicle, source.nodeName, bestTarget.nodeName,
                                source.startRadius, source.latchSpeed, effectiveStrength,
                                source.lockRadius, null, source.weld ? null : source.couplerTag)) {
                            attachedCount++;
                        }
                    }
                }
            }
            System.out.println("✅ Pass 4 Complete: " + attachedCount + " Couplers attached.");
            List<SoftBodyVehicle.LatchHandle> latchHandles = new ArrayList<>();
            for (PartEntry entry : activeParts) {
                JBeamParser.parseLatchHandles(entry, vehicle, latchHandles);
            }
            vehicle.setLatchHandles(latchHandles);
            vehicle.setLatchTriggers(JBeamLatchTriggerParser.parse(activeParts, vehicle, assetRoots, rootPartName));

            vehicle.finalizePhysicsSetup();

            return true;
        } catch (Throwable t) {
            System.err.println("Fatal error while assembling vehicle");
            t.printStackTrace();
            return false;
        }
    }

    private static String resolveAssemblyRootName(
            String requestedRootName,
            Map<String, JsonObject> registry) {
        if (registry.containsKey(requestedRootName)) {
            return requestedRootName;
        }

        String mainPartName = null;
        for (Map.Entry<String, JsonObject> entry : registry.entrySet()) {
            JsonElement slotType = entry.getValue().get("slotType");
            if (slotType == null || !slotType.isJsonPrimitive()
                    || !"main".equalsIgnoreCase(slotType.getAsString())) {
                continue;
            }
            if (mainPartName != null) {
                System.err.println("Cannot resolve vehicle root part '" + requestedRootName
                        + "': multiple slotType 'main' parts found ('" + mainPartName
                        + "', '" + entry.getKey() + "')");
                return null;
            }
            mainPartName = entry.getKey();
        }

        if (mainPartName == null) {
            System.err.println("Cannot resolve vehicle root part '" + requestedRootName
                    + "': no matching part or unique slotType 'main' part found");
            return null;
        }

        System.out.println("Resolved vehicle namespace '" + requestedRootName
                + "' to main JBeam part '" + mainPartName + "'");
        return mainPartName;
    }

    private static Map<String, Object> expressionRoot(JsonObject assembledData) {
        Map<String, Object> result = new LinkedHashMap<>();
        JsonElement components = assembledData.get("components");
        if (components != null && components.isJsonObject()) {
            result.put("components", toExpressionObject(components.getAsJsonObject()));
        }
        return result;
    }

    private static Map<String, Object> toExpressionObject(JsonObject object) {
        Map<String, Object> result = new LinkedHashMap<>();
        for (Map.Entry<String, JsonElement> entry : object.entrySet()) {
            result.put(entry.getKey(), toExpressionValue(entry.getValue()));
        }
        return result;
    }

    private static Object toExpressionValue(JsonElement value) {
        if (value == null || value.isJsonNull()) {
            return null;
        }
        if (value.isJsonObject()) {
            return toExpressionObject(value.getAsJsonObject());
        }
        if (value.isJsonArray()) {
            List<Object> result = new ArrayList<>();
            for (JsonElement element : value.getAsJsonArray()) {
                result.add(toExpressionValue(element));
            }
            return result;
        }
        if (value.getAsJsonPrimitive().isBoolean()) {
            return value.getAsBoolean();
        }
        if (value.getAsJsonPrimitive().isNumber()) {
            return value.getAsDouble();
        }
        return value.getAsString();
    }

    private static boolean addSpawnCoupler(SoftBodyVehicle vehicle, String node1, String node2,
                                           double startRadius, double latchSpeed, double strength,
                                           double lockRadius, String breakGroup, String latchGroup) {
        Integer node1Idx = vehicle.nodes.nameToIndex.get(node1);
        Integer node2Idx = vehicle.nodes.nameToIndex.get(node2);
        if (node1Idx == null || node2Idx == null) return false;
        // The first eligible declaration owns this unordered pair and its groups.
        // Named declarations are processed before tag matches.
        if (vehicle.couplers.hasPair(node1Idx, node2Idx)) return false;

        double dx = vehicle.nodes.posX[node1Idx] - vehicle.nodes.posX[node2Idx];
        double dy = vehicle.nodes.posY[node1Idx] - vehicle.nodes.posY[node2Idx];
        double dz = vehicle.nodes.posZ[node1Idx] - vehicle.nodes.posZ[node2Idx];
        double distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (distance > startRadius) return false;

        return vehicle.addCoupler(new PhysicsSpecs.CouplerSpec(
                node1, node2,
                (float) strength,
                (float) startRadius,
                (float) lockRadius,
                (float) latchSpeed,
                breakGroup), latchGroup);
    }

    private static final java.util.Set<String> EXPRESSION_SKIP_TOP_LEVEL = java.util.Set.of(
            "variables", "components", "information", "slotType", "slots", "slots2", "powertrain");

    private static JsonObject resolvePartStringExpressions(JsonObject part, BeamExpressionContext context) {
        if (!containsStringExpression(part)) return null;
        JsonObject copy = part.deepCopy();
        boolean[] changed = new boolean[1];
        for (var field : copy.entrySet()) {
            if (EXPRESSION_SKIP_TOP_LEVEL.contains(field.getKey())) continue;
            field.setValue(resolveSlotNames(field.getValue(), context, changed));
        }
        return changed[0] ? copy : null;
    }

    private static boolean containsStringExpression(JsonElement value) {
        if (value.isJsonObject()) {
            for (var field : value.getAsJsonObject().entrySet()) {
                if (EXPRESSION_SKIP_TOP_LEVEL.contains(field.getKey())) continue;
                if (containsStringExpression(field.getValue())) return true;
            }
        } else if (value.isJsonArray()) {
            for (JsonElement el : value.getAsJsonArray()) {
                if (containsStringExpression(el)) return true;
            }
        } else if (value.isJsonPrimitive() && value.getAsJsonPrimitive().isString()) {
            return value.getAsString().startsWith("$=");
        }
        return false;
    }

    private static JsonElement resolveSlotNames(JsonElement value, BeamExpressionContext context, boolean[] changed) {
        if (value.isJsonObject()) {
            for (var field : value.getAsJsonObject().entrySet()) {
                field.setValue(resolveSlotNames(field.getValue(), context, changed));
            }
        } else if (value.isJsonArray()) {
            JsonArray array = value.getAsJsonArray();
            for (int i = 0; i < array.size(); i++) {
                array.set(i, resolveSlotNames(array.get(i), context, changed));
            }
        } else if (value.isJsonPrimitive() && value.getAsJsonPrimitive().isString()) {
            String expression = value.getAsString();
            if (expression.startsWith("$=")) {
                var result = JBeamExpressionEvaluator.evaluate(expression, context);
                if (result.ok() && result.value() instanceof String name) {
                    changed[0] = true;
                    return new JsonPrimitive(name);
                }
            }
        }
        return value;
    }

    private static void resolveSlotTransform(PartEntry entry, BeamExpressionContext vehicleContext,
                                             Map<String, Object> componentsRoot) {
        SlotTransform transform = entry.parent != null
                ? new SlotTransform(entry.parent.transform)
                : new SlotTransform();
        JsonObject mod = entry.slotModifier;
        if (mod != null) {
            BeamExpressionContext slotBaseContext = entry.slotVariablesSnapshot != null
                    ? BeamExpressionContext.of(entry.slotVariablesSnapshot, componentsRoot)
                    : vehicleContext;
            JsonObject slotVariables = objectMember(mod, "variables");
            if (slotVariables != null) {
                for (var variable : slotVariables.entrySet()) {
                    JsonElement value = variable.getValue();
                    if (!value.isJsonPrimitive()) continue;
                    Object resolved = value.getAsJsonPrimitive().isNumber() ? value.getAsDouble()
                            : value.getAsJsonPrimitive().isBoolean() ? value.getAsBoolean() : value.getAsString();
                    if (resolved instanceof String expression && expression.startsWith("$=")) {
                        BeamExpressionContext varCtx = transform.seatVariables.isEmpty()
                                ? slotBaseContext
                                : BeamExpressionContext.overlay(transform.seatVariables, slotBaseContext);
                        var outcome = JBeamExpressionEvaluator.evaluate(expression, varCtx);
                        resolved = outcome.ok() ? outcome.value() : null;
                    }
                    transform.seatVariables.put(variable.getKey().replaceFirst("^\\$", ""), resolved);
                }
            }
            BeamExpressionContext ctx = transform.seatVariables.isEmpty()
                    ? slotBaseContext
                    : BeamExpressionContext.overlay(transform.seatVariables, slotBaseContext);
            // Slot operations with the same suffix replace their inherited values.
            // Keep the numbered frame for occupant cameras, including pivots.
            for (var field : mod.entrySet()) {
                var match = SLOT_OPERATION.matcher(field.getKey());
                if (!match.matches() || !field.getValue().isJsonObject()) continue;
                int order = match.group(2).isEmpty() ? 0 : Integer.parseInt(match.group(2));
                JsonObject op = field.getValue().getAsJsonObject();
                double[] values = new double[]{JBeamParser.getDoubleSafe(op, "x", 0, ctx),
                        JBeamParser.getDoubleSafe(op, "y", 0, ctx), JBeamParser.getDoubleSafe(op, "z", 0, ctx),
                        JBeamParser.getDoubleSafe(op, "px", 0, ctx), JBeamParser.getDoubleSafe(op, "py", 0, ctx),
                        JBeamParser.getDoubleSafe(op, "pz", 0, ctx)};
                switch (match.group(1)) {
                    case "Rotate" -> transform.seatRotations.put(order, values);
                    case "Offset" -> transform.seatOffsets.put(order, values);
                    case "Move" -> transform.seatMoves.put(order, values);
                }
            }

            // 1. 提取 nodeRotate (按照标准顺序首先生效旋转)
            JsonObject nr = objectMember(mod, "nodeRotate");
            if (nr != null) {
                Float rx = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(nr, "x", "0"), ctx);
                Float ry = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(nr, "y", "0"), ctx);
                Float rz = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(nr, "z", "0"), ctx);
                if (rx != null) transform.rotX += rx;
                if (ry != null) transform.rotY += ry;
                if (rz != null) transform.rotZ += rz;
            }

            // 2. 提取 nodeOffset (累加至对称镜像平移层)
            JsonObject no = objectMember(mod, "nodeOffset");
            if (no != null) {
                Float ox = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(no, "x", "0"), ctx);
                Float oy = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(no, "y", "0"), ctx);
                Float oz = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(no, "z", "0"), ctx);
                if (ox != null) transform.offsetX += ox;
                if (oy != null) transform.offsetY += oy;
                if (oz != null) transform.offsetZ += oz;
            }

            // 3. 提取 nodeMove (累加至绝对方向平移层)
            JsonObject nm = objectMember(mod, "nodeMove");
            if (nm != null) {
                Float mx = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(nm, "x", "0"), ctx);
                Float my = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(nm, "y", "0"), ctx);
                Float mz = JBeamParser.evaluateBeamNGExpression(JBeamParser.getStringSafe(nm, "z", "0"), ctx);
                if (mx != null) transform.posX += mx;
                if (my != null) transform.posY += my;
                if (mz != null) transform.posZ += mz;
            }
        }
        entry.transform = transform;
        entry.expressionContext = transform.seatVariables.isEmpty()
                ? vehicleContext
                : BeamExpressionContext.overlay(transform.seatVariables, vehicleContext);
    }

    private void collectPartsRecursive(String partName, JsonObject part, Map<String, String> userConfig, Map<String, JsonObject> registry, List<PartEntry> activeParts, java.util.Set<String> untransformedPartNames, String slotPath, PartEntry parentEntry, JsonObject slotModifier, Map<String, Double> slotVariablesSnapshot, Map<String, Double> globalVariables, Map<String, Double> configuredVariables) {
        boolean untransformed = slotModifier == null;
        for (PartEntry ancestor = parentEntry; ancestor != null; ancestor = ancestor.parent) {
            if (partName.equals(ancestor.partName)) {
                return;
            }
            untransformed &= ancestor.slotModifier == null;
        }
        boolean duplicateMount = untransformed && !untransformedPartNames.add(partName);
        currentPartId++;

        // 提取变量并存入上下文
        if (!duplicateMount && part.has("variables")) {
            JsonArray varsArray = part.getAsJsonArray("variables");
            boolean isHeader = true;
            for (JsonElement element : varsArray) {
                if (element.isJsonArray()) {
                    JsonArray row = element.getAsJsonArray();
                    if (isHeader) { isHeader = false; continue; } // 跳过表头
                    // JBeam 变量行标准格式: ["name", "type", "unit", "category", "default", ...]
                    if (row.size() >= 5) {
                        String varName = row.get(0).getAsString();
                        // 去掉前面的 "$" 符号，方便统一管理
                        if (varName.startsWith("$")) varName = varName.substring(1);
                        try {
                            double defVal = row.get(4).getAsFloat();
                            // PC tuning must already be available to slot transforms and must
                            // survive defaults contributed by subsequently selected parts.
                            globalVariables.put(varName, configuredVariables.getOrDefault(varName, defVal));
                        } catch (Exception ignored) {}
                    }
                }
            }
        }

        PartEntry entry = new PartEntry(part, currentPartId, partName, new SlotTransform(), globalVariables, parentEntry, slotModifier, slotVariablesSnapshot);
        // Keep the slot path and parent chain even when the part's own data is already mounted.
        entry.duplicateMount = duplicateMount;
        activeParts.add(entry);

        if (OccupantCameraParser.isOccupant(part)) return;

        if (part.has("slots2")) {
            parseSlotsArray(part.getAsJsonArray("slots2"), partName, slotPath, userConfig, registry, activeParts, untransformedPartNames, entry, globalVariables, configuredVariables);
        }
        if (part.has("slots")) {
            parseSlotsArray(part.getAsJsonArray("slots"), partName, slotPath, userConfig, registry, activeParts, untransformedPartNames, entry, globalVariables, configuredVariables);
        }
    }

    private static String resolveConfiguredPart(Map<String, String> userConfig, String slotPath,
                                                String slotName, String defaultPart) {
        String trailingSlashKey = slotPath + "/";
        if (userConfig.containsKey(trailingSlashKey)) {
            return userConfig.get(trailingSlashKey);
        }
        if (userConfig.containsKey(slotPath)) {
            return userConfig.get(slotPath);
        }
        if (userConfig.containsKey(slotName)) {
            return userConfig.get(slotName);
        }
        return defaultPart;
    }

    private void parseSlotsArray(JsonArray slotsArray, String partName, String parentSlotPath, Map<String, String> userConfig, Map<String, JsonObject> registry, List<PartEntry> activeParts, java.util.Set<String> untransformedPartNames, PartEntry parentEntry, Map<String, Double> globalVariables, Map<String, Double> configuredVariables) {
        boolean isHeader = true;
        int typeIdx = 0;
        int defaultIdx = 1;
        JsonObject scopeMod = new JsonObject();

        for (JsonElement element : slotsArray) {
            if (element.isJsonObject()) {
                for (var entry : element.getAsJsonObject().entrySet()) {
                    JsonElement val = entry.getValue();
                    if (val == null || val.isJsonNull()
                            || (val.isJsonPrimitive() && val.getAsJsonPrimitive().isString() && val.getAsString().isEmpty())) {
                        scopeMod.remove(entry.getKey());
                    } else {
                        scopeMod.add(entry.getKey(), val.deepCopy());
                    }
                }
                continue;
            }
            if (element.isJsonArray()) {
                JsonArray row = element.getAsJsonArray();

                if (isHeader) {
                    for (int i = 0; i < row.size(); i++) {
                        String headerName = row.get(i).getAsString().toLowerCase();
                        if (headerName.equals("type") || headerName.equals("name")) typeIdx = i;
                        if (headerName.equals("default")) defaultIdx = i;
                    }
                    isHeader = false;
                    continue;
                }

                if (row.size() <= Math.max(typeIdx, defaultIdx)) continue;

                String slotName = row.get(typeIdx).getAsString();
                String defaultPart = row.get(defaultIdx).getAsString();
                String childSlotPath = parentSlotPath + "/" + slotName;
                String partToLoad = resolveConfiguredPart(userConfig, childSlotPath, slotName, defaultPart);

                if (!partToLoad.equals("none") && !partToLoad.isEmpty()) {
                    JsonObject childPart = registry.get(partToLoad);
                    if (childPart != null) {
                        JsonObject inlineMod = row.get(row.size() - 1).isJsonObject()
                                ? row.get(row.size() - 1).getAsJsonObject()
                                : null;
                        JsonObject mod = null;
                        if (scopeMod.size() > 0 || inlineMod != null) {
                            mod = scopeMod.deepCopy();
                            if (inlineMod != null) {
                                for (var e : inlineMod.entrySet()) {
                                    mod.add(e.getKey(), e.getValue().deepCopy());
                                }
                            }
                        }
                        Map<String, Double> varSnapshot = mod != null ? new HashMap<>(globalVariables) : null;
                        collectPartsRecursive(partToLoad, childPart, userConfig, registry, activeParts, untransformedPartNames, childSlotPath, parentEntry, mod, varSnapshot, globalVariables, configuredVariables);
                    } else {
                        System.err.println("🚨 Part [" + partName + "] slot [" + slotName + "] tried to load missing part: " + partToLoad);
                    }
                }
            }
        }
    }

    /**
     * BeamNG JBeam files sometimes use an empty string to mean that an optional
     * slot transform is absent. Only object-valued transforms have x/y/z
     * components; scalar sentinel values must therefore be ignored.
     */
    private static JsonObject objectMember(JsonObject parent, String memberName) {
        JsonElement value = parent.get(memberName);
        return value != null && value.isJsonObject() ? value.getAsJsonObject() : null;
    }
}
