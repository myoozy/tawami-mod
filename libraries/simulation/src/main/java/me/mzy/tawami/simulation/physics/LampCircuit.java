package me.mzy.tawami.simulation.physics;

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
        BRAKELIGHT_SIGNAL_L, BRAKELIGHT_SIGNAL_R
    }
    public record Term(Signal signal, double weight) {}
    public record Output(String material, float strength) {}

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
        SIGNAL_BY_NAME.put("reverselight", Signal.REVERSE);
        SIGNAL_BY_NAME.put("reverselights", Signal.REVERSE);
        SIGNAL_BY_NAME.put("brakelight", Signal.BRAKELIGHTS);
        SIGNAL_BY_NAME.put("taillight", Signal.LOWHIGHBEAM);
        SIGNAL_BY_NAME.put("taillights", Signal.LOWHIGHBEAM);
    }
    private static final class Channel {
        final String off, on, intense;
        final double maximum;
        final Term[] terms;
        Output output;

        Channel(String off, String on, String intense, double maximum, List<Term> terms) {
            this.off = off;
            this.on = on;
            this.intense = intense;
            this.maximum = maximum;
            this.terms = terms.toArray(Term[]::new);
            output = new Output(off, 0);
        }

        void evaluate(double[] values) {
            double sum = 0;
            for (Term term : terms) sum += values[term.signal.ordinal()] * term.weight;
            boolean lit = Double.isFinite(sum) && sum > 0.0001;
            String target = !lit ? off : sum >= 0.5 && intense != null ? intense : on;
            float strength = !lit || target == null ? 0
                    : maximum > 0 ? (float) Math.min(1, sum / maximum) : 1;
            if (target != output.material || strength != output.strength) {
                output = new Output(target, strength);
            }
        }
    }

    private final Map<String, Channel> channels = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
    private final double[] values = new double[Signal.values().length];
    private int beams;
    private boolean fog;
    private Control direction;
    private double phase;

    public void bind(String name, String off, String on, String intense, double maximum, List<Term> terms) {
        channels.put(name, new Channel(off, on, intense, maximum, terms));
    }

    public Output lookup(String name) {
        if (name == null || channels.isEmpty()) return null;
        Channel channel = channels.get(name);
        return channel == null ? null : channel.output;
    }

    /** Returns the current numeric signal value (0 when unknown or off). */
    public double signalValue(String name) {
        if (name == null || name.isEmpty()) return 0.0;
        Signal signal = SIGNAL_BY_NAME.get(name.trim().toLowerCase(Locale.ROOT));
        return signal == null ? 0.0 : values[signal.ordinal()];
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
        reset();
        channels.clear();
    }
}
