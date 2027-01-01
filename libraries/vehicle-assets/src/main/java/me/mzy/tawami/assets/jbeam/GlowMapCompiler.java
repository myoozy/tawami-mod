package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import me.mzy.tawami.simulation.physics.LampCircuit;
import me.mzy.tawami.simulation.physics.LampCircuit.Expr;
import me.mzy.tawami.simulation.physics.LampCircuit.SlotTerm;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Binds documented {@code glowMap} simple functions and arithmetic {@code electrics.customValues}
 * expressions from the assembled selection. Never executes vehicle scripts.
 */
public final class GlowMapCompiler {
    private static final int MAX_EXPR_DEPTH = 32;

    private GlowMapCompiler() {}

    public static void load(JsonObject assembly, LampCircuit lamps) {
        lamps.clear();
        if (assembly == null) return;
        loadCustomValues(assembly.get("electrics"), lamps);
        if (assembly.get("components") instanceof JsonObject components) {
            loadCustomValues(components.get("electrics"), lamps);
        }
        JsonElement map = assembly.get("glowMap");
        if (!(map instanceof JsonObject definitions)) return;
        for (var entry : definitions.entrySet()) {
            String name = entry.getKey().trim();
            if (name.isEmpty() || !(entry.getValue() instanceof JsonObject definition)) continue;
            List<SlotTerm> terms = new ArrayList<>();
            JsonElement function = definition.get("simpleFunction");
            if (function instanceof JsonObject weights) {
                for (var part : weights.entrySet()) {
                    add(lamps, terms, part.getKey(), number(part.getValue()));
                }
            } else {
                add(lamps, terms, text(function), 1);
            }
            double maximum = definition.get("materialEmissiveScaling") instanceof JsonObject scaling
                    ? number(scaling.get("on_max")) : 0;
            lamps.bindTerms(name, text(definition.get("off")), text(definition.get("on")),
                    text(definition.get("on_intense")), maximum, terms);
        }
    }

    private static void loadCustomValues(JsonElement electricsElement, LampCircuit lamps) {
        if (!(electricsElement instanceof JsonObject electrics)) return;
        if (!(electrics.get("customValues") instanceof JsonArray rows)) return;
        int nameCol = 0;
        int funcCol = 1;
        int defaultCol = 2;
        for (JsonElement element : rows) {
            if (!(element instanceof JsonArray row) || row.isEmpty()) continue;
            String first = text(row.get(0));
            if ("electricsName".equalsIgnoreCase(first)) {
                nameCol = findColumn(row, "electricsName", 0);
                funcCol = findColumn(row, "electricsFunction", 1);
                defaultCol = findColumn(row, "electricsDefault", 2);
                continue;
            }
            String name = columnText(row, nameCol);
            String expression = columnText(row, funcCol);
            if (name == null || expression == null) continue;
            double defaultValue = columnNumber(row, defaultCol);
            Expr compiled = parseExpression(expression, lamps);
            lamps.defineCustomSignal(name, compiled != null ? compiled : new Expr.Const(defaultValue), defaultValue);
        }
    }

    private static int findColumn(JsonArray header, String expected, int fallback) {
        for (int i = 0; i < header.size(); i++) {
            if (expected.equalsIgnoreCase(text(header.get(i)))) return i;
        }
        return fallback;
    }

    private static String columnText(JsonArray row, int index) {
        return index >= 0 && index < row.size() ? text(row.get(index)) : null;
    }

    private static double columnNumber(JsonArray row, int index) {
        return index >= 0 && index < row.size() ? number(row.get(index)) : 0;
    }

    private static void add(LampCircuit lamps, List<SlotTerm> terms, String key, double weight) {
        if (key == null || weight == 0) return;
        int slot = lamps.resolveSignalSlot(key);
        if (slot >= 0) {
            terms.add(new SlotTerm(slot, weight));
        }
    }

    private static String text(JsonElement field) {
        if (field == null || !field.isJsonPrimitive() || !field.getAsJsonPrimitive().isString()) return null;
        String value = field.getAsString().trim();
        return value.isEmpty() ? null : value;
    }

    private static double number(JsonElement field) {
        if (field == null || !field.isJsonPrimitive() || !field.getAsJsonPrimitive().isNumber()) return 0;
        double value = field.getAsDouble();
        return Double.isFinite(value) ? value : 0;
    }

    /**
     * Parses a restricted side-effect-free expression over {@code electrics.<name>} references,
     * numeric/boolean/{@code nil} literals, {@code + - * /}, comparisons
     * ({@code == ~= < <= > >=}), Lua-truthy {@code and}/{@code or}/{@code not}, parentheses,
     * and {@code min/max/abs/clamp}. Returns {@code null} for any unsupported syntax.
     */
    static Expr parseExpression(String source, LampCircuit lamps) {
        if (source == null || source.isBlank()) return null;
        ExprParser parser = new ExprParser(source, lamps);
        Expr expr = parser.parseOr(0);
        parser.skipWhitespace();
        return expr != null && parser.isAtEnd() ? expr : null;
    }

    private static final class ExprParser {
        private final String input;
        private final LampCircuit lamps;
        private int pos;

        ExprParser(String input, LampCircuit lamps) {
            this.input = input;
            this.lamps = lamps;
        }

        boolean isAtEnd() {
            return pos >= input.length();
        }

        void skipWhitespace() {
            while (pos < input.length() && Character.isWhitespace(input.charAt(pos))) {
                pos++;
            }
        }

        Expr parseOr(int depth) {
            if (depth > MAX_EXPR_DEPTH) return null;
            Expr left = parseAnd(depth);
            if (left == null) return null;
            while (consumeKeyword("or")) {
                Expr right = parseAnd(depth);
                if (right == null) return null;
                left = new Expr.Or(left, right);
            }
            return left;
        }

        private Expr parseAnd(int depth) {
            if (depth > MAX_EXPR_DEPTH) return null;
            Expr left = parseComparison(depth);
            if (left == null) return null;
            while (consumeKeyword("and")) {
                Expr right = parseComparison(depth);
                if (right == null) return null;
                left = new Expr.And(left, right);
            }
            return left;
        }

        private Expr parseComparison(int depth) {
            if (depth > MAX_EXPR_DEPTH) return null;
            Expr left = parseAddSub(depth);
            if (left == null) return null;
            while (true) {
                skipWhitespace();
                Expr.CmpOp op = consumeCompareOp();
                if (op == null) return left;
                Expr right = parseAddSub(depth);
                if (right == null) return null;
                left = new Expr.Compare(op, left, right);
            }
        }

        private Expr parseAddSub(int depth) {
            if (depth > MAX_EXPR_DEPTH) return null;
            Expr left = parseMulDiv(depth);
            if (left == null) return null;
            while (true) {
                skipWhitespace();
                if (consume('+')) {
                    Expr right = parseMulDiv(depth);
                    if (right == null) return null;
                    left = new Expr.Binary(Expr.Op.ADD, left, right);
                } else if (consume('-')) {
                    Expr right = parseMulDiv(depth);
                    if (right == null) return null;
                    left = new Expr.Binary(Expr.Op.SUB, left, right);
                } else {
                    return left;
                }
            }
        }

        private Expr parseMulDiv(int depth) {
            Expr left = parseUnary(depth);
            if (left == null) return null;
            while (true) {
                skipWhitespace();
                if (consume('*')) {
                    Expr right = parseUnary(depth);
                    if (right == null) return null;
                    left = new Expr.Binary(Expr.Op.MUL, left, right);
                } else if (consume('/')) {
                    Expr right = parseUnary(depth);
                    if (right == null) return null;
                    left = new Expr.Binary(Expr.Op.DIV, left, right);
                } else {
                    return left;
                }
            }
        }

        private Expr parseUnary(int depth) {
            if (depth > MAX_EXPR_DEPTH) return null;
            skipWhitespace();
            if (consumeKeyword("not")) {
                Expr operand = parseUnary(depth + 1);
                return operand == null ? null : new Expr.Not(operand);
            }
            if (consume('+')) return parseUnary(depth + 1);
            if (consume('-')) {
                Expr operand = parseUnary(depth + 1);
                return operand == null ? null : new Expr.Neg(operand);
            }
            return parsePrimary(depth);
        }

        private Expr parsePrimary(int depth) {
            if (depth > MAX_EXPR_DEPTH) return null;
            skipWhitespace();
            if (isAtEnd()) return null;
            char c = input.charAt(pos);
            if (c == '(') {
                pos++;
                Expr inner = parseOr(depth + 1);
                skipWhitespace();
                if (inner == null || !consume(')')) return null;
                return inner;
            }
            if ((c >= '0' && c <= '9') || c == '.') {
                return parseNumber();
            }
            if (isIdentStart(c)) {
                return parseIdentifierOrCall(depth);
            }
            return null;
        }

        private Expr parseNumber() {
            int start = pos;
            boolean hasDigit = false;
            while (pos < input.length() && Character.isDigit(input.charAt(pos))) {
                hasDigit = true;
                pos++;
            }
            if (pos < input.length() && input.charAt(pos) == '.') {
                pos++;
                while (pos < input.length() && Character.isDigit(input.charAt(pos))) {
                    hasDigit = true;
                    pos++;
                }
            }
            if (!hasDigit) return null;
            if (pos < input.length() && (input.charAt(pos) == 'e' || input.charAt(pos) == 'E')) {
                int expStart = pos++;
                if (pos < input.length() && (input.charAt(pos) == '+' || input.charAt(pos) == '-')) {
                    pos++;
                }
                int digitsStart = pos;
                while (pos < input.length() && Character.isDigit(input.charAt(pos))) {
                    pos++;
                }
                if (pos == digitsStart) {
                    pos = expStart;
                    return null;
                }
            }
            try {
                double value = Double.parseDouble(input.substring(start, pos));
                return Double.isFinite(value) ? new Expr.Const(value) : null;
            } catch (NumberFormatException ignored) {
                return null;
            }
        }

        private Expr parseIdentifierOrCall(int depth) {
            String first = readIdent();
            skipWhitespace();
            String second = null;
            if (consume('.')) {
                skipWhitespace();
                if (isAtEnd() || !isIdentStart(input.charAt(pos))) return null;
                second = readIdent();
            }
            skipWhitespace();
            if (second == null && !peek('(')) {
                if ("true".equals(first)) return new Expr.Const(1.0);
                if ("false".equals(first) || "nil".equals(first)) return Expr.Nil.INSTANCE;
            }
            if ("electrics".equals(first) && second != null && !peek('(')) {
                int slot = lamps.resolveSignalSlot(second);
                return slot >= 0 ? new Expr.Slot(slot) : Expr.Nil.INSTANCE;
            }
            String fn = null;
            if ("math".equals(first) && second != null) {
                fn = second.toLowerCase(Locale.ROOT);
            } else if (second == null) {
                fn = first.toLowerCase(Locale.ROOT);
            }
            if (fn != null && consume('(')) {
                return parseCall(fn, depth + 1);
            }
            return null;
        }

        private Expr parseCall(String fn, int depth) {
            List<Expr> args = new ArrayList<>(3);
            skipWhitespace();
            if (!peek(')')) {
                while (true) {
                    Expr arg = parseOr(depth);
                    if (arg == null) return null;
                    args.add(arg);
                    skipWhitespace();
                    if (!consume(',')) break;
                }
            }
            if (!consume(')')) return null;
            return switch (fn) {
                case "abs" -> args.size() == 1 ? new Expr.UnaryFn(args.get(0)) : null;
                case "min" -> args.size() == 2 ? new Expr.Binary(Expr.Op.MIN, args.get(0), args.get(1)) : null;
                case "max" -> args.size() == 2 ? new Expr.Binary(Expr.Op.MAX, args.get(0), args.get(1)) : null;
                case "clamp" -> args.size() == 3 ? new Expr.Clamp(args.get(0), args.get(1), args.get(2)) : null;
                default -> null;
            };
        }

        private String readIdent() {
            int start = pos;
            while (pos < input.length() && isIdentPart(input.charAt(pos))) {
                pos++;
            }
            return input.substring(start, pos);
        }

        private boolean peek(char expected) {
            return pos < input.length() && input.charAt(pos) == expected;
        }

        private boolean consume(char expected) {
            if (pos < input.length() && input.charAt(pos) == expected) {
                pos++;
                return true;
            }
            return false;
        }

        private boolean consumeKeyword(String keyword) {
            skipWhitespace();
            int len = keyword.length();
            if (pos + len > input.length()) return false;
            if (!input.regionMatches(pos, keyword, 0, len)) return false;
            if (pos + len < input.length() && isIdentPart(input.charAt(pos + len))) return false;
            pos += len;
            return true;
        }

        private Expr.CmpOp consumeCompareOp() {
            if (pos + 1 < input.length()) {
                char a = input.charAt(pos);
                char b = input.charAt(pos + 1);
                if (a == '=' && b == '=') { pos += 2; return Expr.CmpOp.EQ; }
                if (a == '~' && b == '=') { pos += 2; return Expr.CmpOp.NEQ; }
                if (a == '<' && b == '=') { pos += 2; return Expr.CmpOp.LE; }
                if (a == '>' && b == '=') { pos += 2; return Expr.CmpOp.GE; }
            }
            if (pos < input.length()) {
                char a = input.charAt(pos);
                if (a == '<') { pos++; return Expr.CmpOp.LT; }
                if (a == '>') { pos++; return Expr.CmpOp.GT; }
            }
            return null;
        }

        private static boolean isIdentStart(char c) {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
        }

        private static boolean isIdentPart(char c) {
            return isIdentStart(c) || (c >= '0' && c <= '9');
        }
    }
}
