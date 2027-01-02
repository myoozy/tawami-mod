package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/** Client-thread state. Updated at the completed-step barrier, never in the worker loop. */
public final class LampCircuit {
    public enum Control { HEADLAMPS, LEFT, RIGHT, HAZARDS, FOG }
    public enum Signal {
        LIGHTS, LIGHTS_STATE, LOWBEAM, HIGHBEAM, LOWHIGHBEAM, FOG, HAZARD, HAZARD_ENABLED,
        LOWHIGHBEAM_SIGNAL_L, LOWHIGHBEAM_SIGNAL_R,
        SIGNAL_LEFT_INPUT, SIGNAL_RIGHT_INPUT, SIGNAL_L, SIGNAL_R,
        BRAKE, BRAKELIGHTS, REVERSE, RUNNING, DRL, IGNITION,
        BRAKELIGHT_SIGNAL_L, BRAKELIGHT_SIGNAL_R,
        ELECTRICAL_LOAD_COEF
    }
    public record Term(Signal signal, double weight) {}
    public record SlotTerm(int slot, double weight) {}
    public record Output(String material, float strength) {}

    /** Side-effect-free expression over resolved signal slots (Double.NaN encodes falsy nil/false). */
    public sealed interface Expr permits Expr.Const, Expr.Nil, Expr.Slot, Expr.Neg, Expr.Not,
            Expr.Binary, Expr.Compare, Expr.And, Expr.Or, Expr.UnaryFn, Expr.Clamp {
        double eval(double[] values);

        static double asNumber(double v) {
            return Double.isNaN(v) ? 0.0 : v;
        }

        record Const(double value) implements Expr {
            @Override public double eval(double[] values) { return value; }
        }

        record Nil() implements Expr {
            public static final Nil INSTANCE = new Nil();
            @Override public double eval(double[] values) { return Double.NaN; }
        }

        record Slot(int index) implements Expr {
            @Override public double eval(double[] values) {
                return index >= 0 && index < values.length ? values[index] : Double.NaN;
            }
        }

        record Neg(Expr operand) implements Expr {
            @Override public double eval(double[] values) { return -asNumber(operand.eval(values)); }
        }

        record Not(Expr operand) implements Expr {
            @Override public double eval(double[] values) {
                return Double.isNaN(operand.eval(values)) ? 1.0 : Double.NaN;
            }
        }

        enum Op { ADD, SUB, MUL, DIV, MIN, MAX }

        record Binary(Op op, Expr left, Expr right) implements Expr {
            @Override public double eval(double[] values) {
                double a = asNumber(left.eval(values));
                double b = asNumber(right.eval(values));
                return switch (op) {
                    case ADD -> a + b;
                    case SUB -> a - b;
                    case MUL -> a * b;
                    case DIV -> b == 0 ? 0 : a / b;
                    case MIN -> Math.min(a, b);
                    case MAX -> Math.max(a, b);
                };
            }
        }

        enum CmpOp { EQ, NEQ, LT, LE, GT, GE }

        record Compare(CmpOp op, Expr left, Expr right) implements Expr {
            @Override public double eval(double[] values) {
                double a = left.eval(values);
                double b = right.eval(values);
                boolean matched = switch (op) {
                    case EQ -> (Double.isNaN(a) && Double.isNaN(b)) || (!Double.isNaN(a) && !Double.isNaN(b) && a == b);
                    case NEQ -> !((Double.isNaN(a) && Double.isNaN(b)) || (!Double.isNaN(a) && !Double.isNaN(b) && a == b));
                    case LT -> asNumber(a) < asNumber(b);
                    case LE -> asNumber(a) <= asNumber(b);
                    case GT -> asNumber(a) > asNumber(b);
                    case GE -> asNumber(a) >= asNumber(b);
                };
                return matched ? 1.0 : Double.NaN;
            }
        }

        record And(Expr left, Expr right) implements Expr {
            @Override public double eval(double[] values) {
                double a = left.eval(values);
                return Double.isNaN(a) ? Double.NaN : right.eval(values);
            }
        }

        record Or(Expr left, Expr right) implements Expr {
            @Override public double eval(double[] values) {
                double a = left.eval(values);
                return Double.isNaN(a) ? right.eval(values) : a;
            }
        }

        record UnaryFn(Expr operand) implements Expr {
            @Override public double eval(double[] values) { return Math.abs(asNumber(operand.eval(values))); }
        }

        record Clamp(Expr value, Expr min, Expr max) implements Expr {
            @Override public double eval(double[] values) {
                double lo = asNumber(min.eval(values));
                double hi = asNumber(max.eval(values));
                return lo <= hi ? Math.clamp(asNumber(value.eval(values)), lo, hi) : lo;
            }
        }
    }

    private static final double FLASHES_PER_SECOND = 90.0 / 60;
    private static final Map<String, Signal> SIGNAL_BY_NAME = new HashMap<>();

    static {
        for (Signal s : Signal.values()) {
            SIGNAL_BY_NAME.put(s.name().toLowerCase(Locale.ROOT), s);
        }
        // Common JBeam spotlight function aliases
        SIGNAL_BY_NAME.put("fog_lights", Signal.FOG);
        SIGNAL_BY_NAME.put("foglights", Signal.FOG);
        SIGNAL_BY_NAME.put("highbeam_wigwag_l", Signal.HIGHBEAM);
        SIGNAL_BY_NAME.put("highbeam_wigwag_r", Signal.HIGHBEAM);
        SIGNAL_BY_NAME.put("enginerunning", Signal.RUNNING);
        SIGNAL_BY_NAME.put("reverselight", Signal.REVERSE);
        SIGNAL_BY_NAME.put("reverselights", Signal.REVERSE);
        SIGNAL_BY_NAME.put("brakelight", Signal.BRAKELIGHTS);
        SIGNAL_BY_NAME.put("taillight", Signal.LOWHIGHBEAM);
        SIGNAL_BY_NAME.put("taillights", Signal.LOWHIGHBEAM);
        SIGNAL_BY_NAME.put("electricalloadcoef", Signal.ELECTRICAL_LOAD_COEF);
    }

    private static final class CustomSignal {
        final int slot;
        Expr expr;
        double defaultValue;

        CustomSignal(int slot, Expr expr, double defaultValue) {
            this.slot = slot;
            this.expr = expr;
            this.defaultValue = defaultValue;
        }
    }

    private static final class Channel {
        final String off, on, intense;
        final double maximum;
        final int[] termSlots;
        final double[] termWeights;
        Output output;

        Channel(String off, String on, String intense, double maximum, List<SlotTerm> terms) {
            this.off = off;
            this.on = on;
            this.intense = intense;
            this.maximum = maximum;
            this.termSlots = new int[terms.size()];
            this.termWeights = new double[terms.size()];
            for (int i = 0; i < terms.size(); i++) {
                this.termSlots[i] = terms.get(i).slot();
                this.termWeights[i] = terms.get(i).weight();
            }
            output = new Output(off, 0);
        }

        void evaluate(double[] values) {
            double sum = 0;
            for (int i = 0; i < termSlots.length; i++) {
                int slot = termSlots[i];
                if (slot >= 0 && slot < values.length) {
                    sum += values[slot] * termWeights[i];
                }
            }
            boolean lit = Double.isFinite(sum) && sum > 0.0001;
            String target = !lit ? off : sum >= 0.5 && intense != null ? intense : on;
            float strength = !lit || target == null ? 0
                    : maximum > 0 ? (float) Math.min(1, sum / maximum) : 1;
            if (target != output.material || strength != output.strength) {
                output = new Output(target, strength);
            }
        }
    }

    private static final int BUILTIN_COUNT = Signal.values().length;

    private final Map<String, Channel> channels = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
    private final List<CustomSignal> customSignals = new ArrayList<>();
    private final Map<String, Integer> customSlotByName = new HashMap<>();
    private double[] values = new double[BUILTIN_COUNT];
    private int beams;
    private boolean fog;
    private Control direction;
    private double phase;

    public void bind(String name, String off, String on, String intense, double maximum, List<Term> terms) {
        List<SlotTerm> slots = new ArrayList<>(terms.size());
        for (Term term : terms) {
            slots.add(new SlotTerm(term.signal().ordinal(), term.weight()));
        }
        bindTerms(name, off, on, intense, maximum, slots);
    }

    public void bindTerms(String name, String off, String on, String intense, double maximum, List<SlotTerm> terms) {
        channels.put(name, new Channel(off, on, intense, maximum, terms));
    }

    /** Resolves a built-in or registered custom electrics name to its value slot, or -1 if unknown. */
    public int resolveSignalSlot(String name) {
        if (name == null) return -1;
        String key = name.trim().toLowerCase(Locale.ROOT);
        if (key.isEmpty()) return -1;
        Signal builtin = SIGNAL_BY_NAME.get(key);
        if (builtin != null) return builtin.ordinal();
        Integer custom = customSlotByName.get(key);
        return custom == null ? -1 : custom;
    }

    /**
     * Defines or updates a derived electrics signal evaluated after built-in signals.
     * Built-in signal names cannot be overridden and return -1.
     */
    public int defineCustomSignal(String name, Expr expr, double defaultValue) {
        if (name == null || expr == null) return -1;
        String key = name.trim().toLowerCase(Locale.ROOT);
        if (key.isEmpty() || SIGNAL_BY_NAME.containsKey(key)) return -1;
        double safeDefault = Double.isFinite(defaultValue) ? defaultValue : 0;
        Integer existing = customSlotByName.get(key);
        if (existing != null) {
            CustomSignal signal = customSignals.get(existing - BUILTIN_COUNT);
            signal.expr = expr;
            signal.defaultValue = safeDefault;
            return existing;
        }
        int slot = BUILTIN_COUNT + customSignals.size();
        customSignals.add(new CustomSignal(slot, expr, safeDefault));
        customSlotByName.put(key, slot);
        if (values.length <= slot) {
            values = Arrays.copyOf(values, slot + 1);
        }
        values[slot] = safeDefault;
        return slot;
    }

    public Output lookup(String name) {
        if (name == null || channels.isEmpty()) return null;
        Channel channel = channels.get(name);
        return channel == null ? null : channel.output;
    }

    /** Returns the current numeric signal value (0 when unknown or off). */
    public double signalValue(String name) {
        return signalValueAt(resolveSignalSlot(name));
    }

    /** Returns the current numeric signal value for a previously resolved slot. */
    public double signalValueAt(int slot) {
        return slot < 0 || slot >= values.length ? 0.0 : values[slot];
    }

    public boolean hasChannels() {
        return !channels.isEmpty();
    }

    /** Current headlamp switch state: 0 = off, 1 = low beam, 2 = high beam. */
    public int beamState() {
        return beams;
    }

    public void press(Control action) {
        switch (action) {
            case HEADLAMPS -> beams = (beams + 1) % 3;
            case FOG -> fog = !fog;
            case LEFT, RIGHT, HAZARDS -> {
                direction = direction == action ? null : action;
                phase = 0;
            }
        }
        refresh();
    }

    public void advance(double seconds, double pedal, boolean reverse, boolean running) {
        if (direction != null && seconds > 0 && Double.isFinite(seconds)) {
            phase += seconds * FLASHES_PER_SECOND;
            phase -= Math.floor(phase);
        }
        values[Signal.BRAKE.ordinal()] = Double.isFinite(pedal) ? Math.clamp(pedal, 0, 1) : 0;
        set(Signal.BRAKELIGHTS, values[Signal.BRAKE.ordinal()] > 0);
        set(Signal.REVERSE, reverse);
        set(Signal.RUNNING, running);
        set(Signal.IGNITION, running);
        refresh();
    }

    private void refresh() {
        boolean hazard = direction == Control.HAZARDS;
        boolean left = hazard || direction == Control.LEFT;
        boolean right = hazard || direction == Control.RIGHT;
        boolean pulse = phase < 0.5;
        values[Signal.LIGHTS.ordinal()] = beams;
        values[Signal.LIGHTS_STATE.ordinal()] = beams;
        set(Signal.LOWBEAM, beams == 1);
        set(Signal.HIGHBEAM, beams == 2);
        set(Signal.LOWHIGHBEAM, beams != 0);
        set(Signal.FOG, fog);
        set(Signal.DRL, values[Signal.RUNNING.ordinal()] > 0 && beams == 0 && !fog);
        set(Signal.HAZARD_ENABLED, hazard);
        set(Signal.HAZARD, hazard && pulse);
        set(Signal.SIGNAL_LEFT_INPUT, left);
        set(Signal.SIGNAL_RIGHT_INPUT, right);
        set(Signal.SIGNAL_L, left && pulse);
        set(Signal.SIGNAL_R, right && pulse);
        boolean braking = values[Signal.BRAKELIGHTS.ordinal()] > 0;
        set(Signal.BRAKELIGHT_SIGNAL_L, braking || (left && pulse));
        set(Signal.BRAKELIGHT_SIGNAL_R, braking || (right && pulse));
        set(Signal.LOWHIGHBEAM_SIGNAL_L, beams != 0 || (left && pulse));
        set(Signal.LOWHIGHBEAM_SIGNAL_R, beams != 0 || (right && pulse));
        values[Signal.ELECTRICAL_LOAD_COEF.ordinal()] = 1.0;
        for (CustomSignal custom : customSignals) {
            double evaluated = custom.expr.eval(values);
            values[custom.slot] = Double.isFinite(evaluated) ? evaluated : custom.defaultValue;
        }
        for (Channel channel : channels.values()) channel.evaluate(values);
    }

    private void set(Signal signal, boolean active) {
        values[signal.ordinal()] = active ? 1 : 0;
    }

    public void reset() {
        beams = 0;
        fog = false;
        direction = null;
        phase = 0;
        advance(0, 0, false, false);
    }

    public void clear() {
        channels.clear();
        customSignals.clear();
        customSlotByName.clear();
        values = new double[BUILTIN_COUNT];
        reset();
    }
}
