// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.assets.jbeam.powertrain;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig;
import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import me.mzy.tawami.assets.jbeam.BeamExpressionContext;
import me.mzy.tawami.assets.jbeam.JBeamExpressionEvaluator;

/**
 * Independently authored replacement. Table/header, scope and row-object syntax follows
 * https://docs.beamng.com/modding/vehicle/intro_jbeam/jbeamsyntax/ . Device field
 * interpretations are a deliberately limited compatibility assumption, not full documentation.
 * Scope, columns and row-local objects provide defaults; named tuning overrides them: a
 * Tawami policy, not a documented guarantee of upstream configuration precedence.
 * Conflicting named/table values produce notices while preserving that policy.
 * Numeric variables and $= expressions use the existing evaluator and assembled component context.
 * Failed/nonfinite/nil expressions remain authored values with notices; core validation still rejects them.
 */
public final class BaselinePowertrainParser {
    private BaselinePowertrainParser() {}

    public static List<Device> parsePart(Map<String, Object> part, Map<String, Double> variables) {
        Map<String, Double> plainVariables = new LinkedHashMap<>();
        variables.forEach((key, value) -> plainVariables.put(key.startsWith("$") ? key.substring(1) : key, value));
        return parsePart(part, variables, BeamExpressionContext.of(plainVariables, part));
    }

    /** Assembly supplies the same selected-parts context already used by structural expressions. */
    public static List<Device> parsePart(Map<String, Object> part, Map<String, Double> variables,
                                         BeamExpressionContext context) {
        Object section = part.get("powertrain");
        if (section == null) return List.of();
        List<Device> devices = new ArrayList<>();
        if (!(section instanceof List<?> table) || table.isEmpty() || !(table.getFirst() instanceof List<?> header)) {
            return List.of(error("powertrain requires a header and array rows"));
        }
        List<String> columns = new ArrayList<>();
        for (Object value : header) {
            if (!(value instanceof String key) || columns.contains(key))
                return List.of(error("powertrain header must contain unique string columns"));
            columns.add(key);
        }
        if (!columns.containsAll(List.of("type", "name", "inputName", "inputIndex")))
            return List.of(error("powertrain header requires type, name, inputName and inputIndex"));
        Map<String, Object> scope = new LinkedHashMap<>();
        for (int index = 1; index < table.size(); index++) {
            Object item = table.get(index);
            if (item instanceof Map<?, ?> map) { copy(map, scope); continue; }
            if (!(item instanceof List<?> row)) { devices.add(error("invalid powertrain row " + index)); continue; }
            Map<String, Object> values = new LinkedHashMap<>();
            int count = Math.min(row.size(), columns.size());
            for (int column = 0; column < count; column++) values.put(columns.get(column), row.get(column));
            Map<String, Object> tableValues = new LinkedHashMap<>(scope);
            tableValues.putAll(values);
            for (int column = columns.size(); column < row.size(); column++) {
                if (row.get(column) instanceof Map<?, ?> map) copy(map, tableValues);
                else tableValues.put("!parseError", "extra row values must be local objects");
            }
            // Resolve identity before selecting its named object, so a local rename cannot
            // accidentally retain parameters belonging to the old column name.
            String effectiveName = string(tableValues.get("name"));
            Object config = part.get(effectiveName);
            Map<String, Object> merged = new LinkedHashMap<>();
            if (config instanceof Map<?, ?> map) copy(map, merged);
            else if (config != null) merged.put("!parseError", "named device configuration must be an object");
            List<String> notices = new ArrayList<>();
            Resolver resolver = new Resolver(variables, context, notices);
            for (Map.Entry<String, Object> entry : tableValues.entrySet()) {
                String key = entry.getKey();
                if (!List.of("type","name","inputName","inputIndex").contains(key)
                        && !key.startsWith("!") && merged.containsKey(key)
                        && !sameValue(resolver.resolve(merged.get(key), key), resolver.resolve(entry.getValue(), key)))
                    notices.add("Device '" + effectiveName + "': named configuration conflicts with table value for '"
                            + key + "'; using named tuning (Tawami table defaults < named tuning policy)");
            }
            Map<String,Object> defaults = new LinkedHashMap<>(tableValues);
            for(String key:List.of("type","name","inputName","inputIndex")) {
                if(merged.containsKey(key) && !sameValue(merged.get(key),defaults.get(key)))
                    merged.put("!identityConflict", "named tuning must not change device identity or connectivity: " + key);
                merged.remove(key);
            }
            @SuppressWarnings("unchecked")
            Map<String,Object> resolvedDefaults = (Map<String,Object>) resolver.resolve(defaults, "defaults");
            @SuppressWarnings("unchecked")
            Map<String,Object> resolvedTuning = (Map<String,Object>) resolver.resolve(merged, "tuning");
            Map<String,Object> combined = PowertrainInputAssembler.overlay(resolvedDefaults,resolvedTuning);
            merged.clear(); merged.putAll(combined);
            String type = string(merged.remove("type"));
            String name = string(merged.remove("name"));
            String input = string(merged.remove("inputName"));
            Object port = resolver.resolve(merged.remove("inputIndex"), "inputIndex");
            int inputIndex = port instanceof Number n && Double.isFinite(n.doubleValue())
                    && n.doubleValue() == n.intValue() ? n.intValue() : -1;
            Map<String, Object> resolved = new LinkedHashMap<>();
            merged.forEach((key, value) -> resolved.put(key, resolver.resolve(value, key)));
            devices.add(new Device(type, name, input, inputIndex, resolved, notices));
        }
        return List.copyOf(devices);
    }

    /** Parses the BeamNG {@code energyStorage} table used by electric batteries. */
    public static List<Device> parseEnergyStorage(Map<String, Object> part, Map<String, Double> variables,
                                                 BeamExpressionContext context) {
        Object section = part.get("energyStorage");
        if (section == null) return List.of();
        if (!(section instanceof List<?> table) || table.isEmpty() || !(table.getFirst() instanceof List<?> header)) {
            return List.of(error("energyStorage requires a header and array rows"));
        }
        List<String> columns = new ArrayList<>();
        for (Object value : header) {
            if (!(value instanceof String key) || columns.contains(key))
                return List.of(error("energyStorage header must contain unique string columns"));
            columns.add(key);
        }
        if (!columns.containsAll(List.of("type", "name")))
            return List.of(error("energyStorage header requires type and name"));
        List<Device> devices = new ArrayList<>();
        Map<String, Object> scope = new LinkedHashMap<>();
        for (int index = 1; index < table.size(); index++) {
            Object item = table.get(index);
            if (item instanceof Map<?, ?> map) { copy(map, scope); continue; }
            if (!(item instanceof List<?> row)) { devices.add(error("invalid energyStorage row " + index)); continue; }
            Map<String, Object> values = new LinkedHashMap<>();
            int count = Math.min(row.size(), columns.size());
            for (int column = 0; column < count; column++) values.put(columns.get(column), row.get(column));
            Map<String, Object> tableValues = new LinkedHashMap<>(scope);
            tableValues.putAll(values);
            for (int column = columns.size(); column < row.size(); column++) {
                if (row.get(column) instanceof Map<?, ?> map) copy(map, tableValues);
                else tableValues.put("!parseError", "extra row values must be local objects");
            }
            String effectiveName = string(tableValues.get("name"));
            Object config = part.get(effectiveName);
            Map<String, Object> merged = new LinkedHashMap<>();
            if (config instanceof Map<?, ?> map) copy(map, merged);
            else if (config != null) merged.put("!parseError", "named energy storage configuration must be an object");
            List<String> notices = new ArrayList<>();
            Resolver resolver = new Resolver(variables, context, notices);
            for (Map.Entry<String, Object> entry : tableValues.entrySet()) {
                String key = entry.getKey();
                if (!List.of("type","name").contains(key)
                        && !key.startsWith("!") && merged.containsKey(key)
                        && !sameValue(resolver.resolve(merged.get(key), key), resolver.resolve(entry.getValue(), key)))
                    notices.add("Device '" + effectiveName + "': named configuration conflicts with table value for '"
                            + key + "'; using named tuning (Tawami table defaults < named tuning policy)");
            }
            Map<String,Object> defaults = new LinkedHashMap<>(tableValues);
            for (String key : List.of("type","name")) {
                if (merged.containsKey(key) && !sameValue(merged.get(key), defaults.get(key)))
                    merged.put("!identityConflict", "named tuning must not change storage identity: " + key);
                merged.remove(key);
            }
            @SuppressWarnings("unchecked")
            Map<String,Object> resolvedDefaults = (Map<String,Object>) resolver.resolve(defaults, "defaults");
            @SuppressWarnings("unchecked")
            Map<String,Object> resolvedTuning = (Map<String,Object>) resolver.resolve(merged, "tuning");
            Map<String,Object> combined = PowertrainInputAssembler.overlay(resolvedDefaults,resolvedTuning);
            Map<String,Object> resolved = new LinkedHashMap<>(combined);
            String type = string(resolved.remove("type"));
            resolved.remove("name");
            resolved.replaceAll((key, value) -> resolver.resolve(value, key));
            devices.add(new Device(type, effectiveName, "", -1, resolved, notices));
        }
        return List.copyOf(devices);
    }
    /** Same resolver as device fields, for an assembled referenced component dictionary. */
    @SuppressWarnings("unchecked")
    public static Map<String,Object> resolveDictionary(Map<String,Object> dictionary, Map<String,Double> variables,
                                                 Map<String,Object> scope, List<String> notices) {
        Map<String,Double> plain = new LinkedHashMap<>();
        variables.forEach((key,value) -> plain.put(key.startsWith("$") ? key.substring(1) : key,value));
        return (Map<String,Object>) new Resolver(variables, BeamExpressionContext.of(plain,scope), notices)
                .resolve(dictionary,"turbo");
    }

    private static Device error(String message) {
        return new Device("unsupported", "!invalidPowertrain", "", -1, Map.of("!parseError", message));
    }
    private static String string(Object value) { return value instanceof String s ? s : ""; }
    private static boolean sameValue(Object left, Object right) {
        if (left instanceof Number a && right instanceof Number b) {
            if (!Double.isFinite(a.doubleValue()) || !Double.isFinite(b.doubleValue())) return false;
            // Compare authored decimal values, without rounding distinct large integers to double.
            return new BigDecimal(a.toString()).compareTo(new BigDecimal(b.toString())) == 0;
        }
        if (left instanceof List<?> a && right instanceof List<?> b) {
            if (a.size() != b.size()) return false;
            for (int index = 0; index < a.size(); index++)
                if (!sameValue(a.get(index), b.get(index))) return false;
            return true;
        }
        if (left instanceof Map<?, ?> a && right instanceof Map<?, ?> b) {
            if (!a.keySet().equals(b.keySet())) return false;
            for (Object key : a.keySet()) if (!sameValue(a.get(key), b.get(key))) return false;
            return true;
        }
        return java.util.Objects.equals(left, right);
    }
    private static void copy(Map<?, ?> source, Map<String, Object> target) {
        source.forEach((key, value) -> target.put(String.valueOf(key), value));
    }
    private static final class Resolver {
        private final Map<String, Double> variables;
        private final BeamExpressionContext context;
        private final List<String> notices;
        private final Map<String, JBeamExpressionEvaluator.EvalOutcome> expressions = new LinkedHashMap<>();
        Resolver(Map<String, Double> variables, BeamExpressionContext context, List<String> notices) {
            this.variables = variables; this.context = context; this.notices = notices;
        }
        private Object resolve(Object value, String path) {
            if (value instanceof String text && text.startsWith("$=")) {
                // Freeze each expression once per device, including precedence comparisons.
                // This also prevents repeated evaluator side effects when a winning value is revisited.
                var outcome = expressions.computeIfAbsent(text, expression -> JBeamExpressionEvaluator.evaluate(expression, context));
                Object result = outcome.value();
                if (outcome.ok() && (result instanceof String || result instanceof Boolean
                        || result instanceof Number n && Double.isFinite(n.doubleValue()))) return result;
                String reason = outcome.ok() ? "nil or nonfinite/non-scalar result" : outcome.status() + ": " + outcome.reason();
                String notice = "expression at " + path + " retained unresolved: " + reason + " [" + text + "]";
                if (!notices.contains(notice)) notices.add(notice);
                return value; // Do not invent a default gear ratio or disable an unrelated supplemental field.
            }
            if (value instanceof String text && text.startsWith("$")) {
                Double number = variables.get(text);
                if (number == null) number = variables.get(text.substring(1));
                return number != null && Double.isFinite(number) ? number : value;
            }
            if (value instanceof List<?> list) {
                List<Object> result = new ArrayList<>();
                for (int i = 0; i < list.size(); i++) result.add(resolve(list.get(i), path + "[" + i + "]"));
                return java.util.Collections.unmodifiableList(result);
            }
            if (value instanceof Map<?, ?> map) {
                Map<String, Object> result = new LinkedHashMap<>();
                map.forEach((key, element) -> result.put(String.valueOf(key), resolve(element, path + "." + key)));
                return java.util.Collections.unmodifiableMap(result);
            }
            return value;
        }
    }
}
