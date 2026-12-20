package me.mzy.tawami.simulation.physics.lights;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Tawami vehicle lighting state machine and BeamNG glowMap evaluator.
 *
 * <p>Driver controls (headlights, indicators, hazard, fog) live on the vehicle and are updated
 * from client input. The physics thread calls {@link #tick} to derive electrical signal values
 * (low/high beam, brake, reverse, blink phase, running/ignition and authored custom electrics
 * values) and to resolve every parsed glowMap rule to off / on / on_intense.</p>
 */
public final class VehicleLighting {
   public static final int HEADLIGHTS_OFF = 0;
   public static final int HEADLIGHTS_LOW = 1;
   public static final int HEADLIGHTS_HIGH = 2;

   public static final int INDICATOR_NONE = 0;
   public static final int INDICATOR_LEFT = 1;
   public static final int INDICATOR_RIGHT = 2;
   public static final int INDICATOR_HAZARD = 3;

   private static final double BLINK_PERIOD = 0.72;
   private static final double BLINK_ON_TIME = 0.36;
   private static final double ON_THRESHOLD = 0.05;
   private static final double INTENSE_THRESHOLD = 0.5 - 1.0E-6;
   private static final int MAX_EXPR_DEPTH = 12;

   private final Map<String, GlowRule> ruleMap = new LinkedHashMap<>();
   private volatile Map<String, GlowRule> rules = Map.of();
   private volatile Map<String, SignalExpr> customValues = Map.of();
   private final Map<String, Double> baseSignals = new HashMap<>();
   private final Map<String, Double> customCache = new HashMap<>();

   private volatile int headlightMode = HEADLIGHTS_OFF;
   private volatile int indicator = INDICATOR_NONE;
   private volatile boolean fogOn;

   private double blinkClock;
   private volatile boolean leftBlinkOn;
   private volatile boolean rightBlinkOn;
   private volatile boolean brakeLightsOn;
   private volatile boolean reverseLightOn;
   private volatile boolean runningSignal;

   public VehicleLighting() {
   }

   public synchronized void addGlowRule(
      String key,
      String off,
      String on,
      String onIntense,
      String singleSignal,
      Map<String, Double> weights,
      float emissiveOnMax
   ) {
      if (key == null || key.isBlank()) {
         return;
      }

      String normalizedKey = key.trim().toLowerCase(Locale.ROOT);
      Map<String, Double> copiedWeights = weights == null || weights.isEmpty()
         ? Map.of()
         : Collections.unmodifiableMap(new LinkedHashMap<>(weights));
      GlowRule rule = new GlowRule(
         normalizedKey,
         safe(off),
         safe(on),
         safe(onIntense),
         singleSignal == null ? "" : singleSignal.trim(),
         copiedWeights,
         Float.isFinite(emissiveOnMax) && emissiveOnMax > 0.0F ? emissiveOnMax : 1.0F
      );
      this.ruleMap.put(normalizedKey, rule);
      this.rules = new LinkedHashMap<>(this.ruleMap);
   }

   public synchronized void addCustomValue(String name, String expression) {
      if (name == null || name.isBlank() || expression == null || expression.isBlank()) {
         return;
      }

      SignalExpr compiled = ExprParser.parse(expression);
      if (compiled == null) {
         return;
      }

      String key = name.trim().toLowerCase(Locale.ROOT);
      Map<String, SignalExpr> next = new LinkedHashMap<>(this.customValues);
      next.put(key, compiled);
      this.customValues = next;
   }

   public int glowRuleCount() {
      return this.rules.size();
   }

   public int customValueCount() {
      return this.customValues.size();
   }

   public boolean isGlowMaterial(String materialName) {
      return materialName != null && this.rules.containsKey(materialName.trim().toLowerCase(Locale.ROOT));
   }

   public int glowLevel(String materialName) {
      if (materialName == null) {
         return 0;
      }

      GlowRule rule = this.rules.get(materialName.trim().toLowerCase(Locale.ROOT));
      return rule == null ? 0 : rule.state;
   }

   public String activeMaterialName(String materialName) {
      if (materialName == null) {
         return null;
      }

      GlowRule rule = this.rules.get(materialName.trim().toLowerCase(Locale.ROOT));
      if (rule == null) {
         return null;
      }

      int state = rule.state;
      if (state >= 2 && !rule.onIntense.isEmpty()) {
         return rule.onIntense;
      }

      if (state >= 1 && !rule.on.isEmpty()) {
         return rule.on;
      }

      return rule.off.isEmpty() ? null : rule.off;
   }

   public int headlightMode() {
      return this.headlightMode;
   }

   public boolean isHeadlightsOn() {
      return this.headlightMode != HEADLIGHTS_OFF;
   }

   public boolean isHighBeamOn() {
      return this.headlightMode == HEADLIGHTS_HIGH;
   }

   public boolean isFogOn() {
      return this.fogOn;
   }

   public int indicator() {
      return this.indicator;
   }

   public boolean isLeftBlinkOn() {
      return this.leftBlinkOn;
   }

   public boolean isRightBlinkOn() {
      return this.rightBlinkOn;
   }

   public boolean isBrakeLightsOn() {
      return this.brakeLightsOn;
   }

   public boolean isReverseLightOn() {
      return this.reverseLightOn;
   }

   public boolean isRunningSignal() {
      return this.runningSignal;
   }

   public synchronized int toggleHeadlights() {
      this.headlightMode = (this.headlightMode + 1) % 3;
      return this.headlightMode;
   }

   public synchronized void setHeadlightMode(int mode) {
      this.headlightMode = mode < 0 || mode > 2 ? HEADLIGHTS_OFF : mode;
   }

   public synchronized int toggleLeftIndicator() {
      this.indicator = this.indicator == INDICATOR_LEFT ? INDICATOR_NONE : INDICATOR_LEFT;
      this.blinkClock = 0.0;
      return this.indicator;
   }

   public synchronized int toggleRightIndicator() {
      this.indicator = this.indicator == INDICATOR_RIGHT ? INDICATOR_NONE : INDICATOR_RIGHT;
      this.blinkClock = 0.0;
      return this.indicator;
   }

   public synchronized int toggleHazard() {
      this.indicator = this.indicator == INDICATOR_HAZARD ? INDICATOR_NONE : INDICATOR_HAZARD;
      this.blinkClock = 0.0;
      return this.indicator;
   }

   public synchronized boolean toggleFog() {
      this.fogOn = !this.fogOn;
      return this.fogOn;
   }

   public synchronized void resetRuntime() {
      this.blinkClock = 0.0;
      this.leftBlinkOn = this.rightBlinkOn = this.brakeLightsOn = this.reverseLightOn = this.runningSignal = false;
      for (GlowRule rule : this.rules.values()) {
         rule.state = 0;
      }
   }

   public synchronized void resetControls() {
      this.headlightMode = HEADLIGHTS_OFF;
      this.indicator = INDICATOR_NONE;
      this.fogOn = false;
      this.blinkClock = 0.0;
   }

   public synchronized void clear() {
      this.ruleMap.clear();
      this.rules = Map.of();
      this.customValues = Map.of();
      this.resetControls();
      this.resetRuntime();
   }

   public synchronized int packControls() {
      int packed = this.headlightMode & 3;
      packed |= (this.indicator & 3) << 2;
      if (this.fogOn) {
         packed |= 1 << 4;
      }

      return packed;
   }

   public synchronized void applyPackedControls(int packed) {
      int nextMode = packed & 3;
      int nextIndicator = packed >>> 2 & 3;
      boolean nextFog = (packed & 16) != 0;
      if (nextMode == this.headlightMode && nextIndicator == this.indicator && nextFog == this.fogOn) {
         return;
      }

      if (nextIndicator != this.indicator) {
         this.blinkClock = 0.0;
      }

      this.headlightMode = nextMode > 2 ? HEADLIGHTS_OFF : nextMode;
      this.indicator = nextIndicator;
      this.fogOn = nextFog;
   }

   /**
    * Applies runtime lighting flags received from an authoritative server snapshot and
    * re-evaluates every glow rule without advancing the local blink clock.
    */
   public synchronized void applyNetworkRuntime(
      boolean running, boolean reverseGear, boolean braking, float evStateOfCharge, boolean leftBlinkOn, boolean rightBlinkOn
   ) {
      if (leftBlinkOn || rightBlinkOn) {
         this.blinkClock = 0.0;
      } else if (this.indicator != INDICATOR_NONE) {
         this.blinkClock = BLINK_ON_TIME;
      } else {
         this.blinkClock = 0.0;
      }

      this.tick(0.0F, running, reverseGear, braking ? 1.0F : 0.0F, 0.0F, evStateOfCharge);
   }

   public void tick(float dt, boolean running, boolean reverseGear, float brakeInput, float parkingBrakeInput, float evStateOfCharge) {
      double step = Float.isFinite(dt) && dt > 0.0F ? Math.min(dt, 0.1) : 0.0;
      int currentIndicator = this.indicator;
      if (currentIndicator != INDICATOR_NONE) {
         this.blinkClock += step;
         while (this.blinkClock >= BLINK_PERIOD) {
            this.blinkClock -= BLINK_PERIOD;
         }
      } else {
         this.blinkClock = 0.0;
      }

      boolean blinkPhase = currentIndicator != INDICATOR_NONE && this.blinkClock < BLINK_ON_TIME;
      boolean leftBlink = blinkPhase && (currentIndicator == INDICATOR_LEFT || currentIndicator == INDICATOR_HAZARD);
      boolean rightBlink = blinkPhase && (currentIndicator == INDICATOR_RIGHT || currentIndicator == INDICATOR_HAZARD);
      boolean braking = (Float.isFinite(brakeInput) && brakeInput > 0.05F) || (Float.isFinite(parkingBrakeInput) && parkingBrakeInput > 0.05F);
      boolean parkingBrake = Float.isFinite(parkingBrakeInput) && parkingBrakeInput > 0.05F;
      boolean reversing = reverseGear;
      boolean engineRunning = running;
      boolean anyHeadlight = this.headlightMode != HEADLIGHTS_OFF;
      boolean lowBeam = this.headlightMode == HEADLIGHTS_LOW;
      boolean highBeam = this.headlightMode == HEADLIGHTS_HIGH;
      boolean fog = this.fogOn;
      boolean lowBattery = Float.isFinite(evStateOfCharge) && evStateOfCharge < 0.15F;

      this.leftBlinkOn = leftBlink;
      this.rightBlinkOn = rightBlink;
      this.brakeLightsOn = braking;
      this.reverseLightOn = reversing;
      this.runningSignal = engineRunning;

      Map<String, Double> base = this.baseSignals;
      base.clear();
      put(base, "lowbeam", lowBeam);
      put(base, "highbeam", highBeam);
      put(base, "lowhighbeam", anyHeadlight);
      put(base, "fog", fog);
      put(base, "fog_l", fog);
      put(base, "fog_r", fog);
      put(base, "rearfog", fog);
      put(base, "signal_l", leftBlink);
      put(base, "signal_r", rightBlink);
      put(base, "signal_left_input", currentIndicator == INDICATOR_LEFT || currentIndicator == INDICATOR_HAZARD);
      put(base, "signal_right_input", currentIndicator == INDICATOR_RIGHT || currentIndicator == INDICATOR_HAZARD);
      put(base, "hazard", currentIndicator == INDICATOR_HAZARD);
      put(base, "brakelights", braking);
      put(base, "reverse", reversing);
      put(base, "rearcam", reversing);
      put(base, "running", engineRunning);
      put(base, "enginerunning", engineRunning);
      put(base, "ignition", engineRunning);
      putDouble(base, "ignitionlevel", engineRunning ? 2.0 : 0.0);
      put(base, "electricalLoadCoef".toLowerCase(Locale.ROOT), true);
      put(base, "parkingbrakelight", parkingBrake);
      put(base, "drl", engineRunning);
      put(base, "drl_signal_l", engineRunning);
      put(base, "drl_signal_r", engineRunning);
      put(base, "brakelight_signal_l", braking || leftBlink);
      put(base, "brakelight_signal_r", braking || rightBlink);
      put(base, "lowhighbeam_signal_l", anyHeadlight || leftBlink);
      put(base, "lowhighbeam_signal_r", anyHeadlight || rightBlink);
      put(base, "lowfuel", lowBattery);
      put(base, "battery", lowBattery);
      put(base, "checkengine", false);
      put(base, "abs", false);
      put(base, "esc", false);
      put(base, "tcs", false);
      put(base, "oil", false);
      put(base, "lowpressure", false);
      put(base, "holodos", false);
      put(base, "lamp_tunnel", false);
      put(base, "lamp_main", false);
      put(base, "lamp_rl", false);
      put(base, "lamp_rr", false);
      put(base, "lamp_trunk", false);
      put(base, "lamp_frunk", false);
      this.customCache.clear();

      Map<String, GlowRule> currentRules = this.rules;
      for (GlowRule rule : currentRules.values()) {
         double value = 0.0;
         if (!rule.singleSignal.isEmpty()) {
            value = this.signalValue(rule.singleSignal, 0);
         } else {
            for (Map.Entry<String, Double> entry : rule.weights.entrySet()) {
               double weight = entry.getValue() == null ? 0.0 : entry.getValue();
               value += weight * this.signalValue(entry.getKey(), 0);
            }
         }

         int nextState;
         if (!(value > ON_THRESHOLD)) {
            nextState = 0;
         } else if (!rule.onIntense.isEmpty() && value >= INTENSE_THRESHOLD) {
            nextState = 2;
         } else {
            nextState = 1;
         }

         if (nextState == 1 && rule.on.isEmpty()) {
            nextState = rule.onIntense.isEmpty() ? 0 : 2;
         } else if (nextState == 2 && rule.onIntense.isEmpty()) {
            nextState = rule.on.isEmpty() ? 0 : 1;
         }

         rule.state = nextState;
      }
   }

   private static void put(Map<String, Double> base, String key, boolean value) {
      base.put(key, value ? 1.0 : 0.0);
   }

   private static void putDouble(Map<String, Double> base, String key, double value) {
      base.put(key, Double.isFinite(value) ? value : 0.0);
   }

   private double signalValue(String rawName, int depth) {
      if (rawName == null || rawName.isBlank() || depth > MAX_EXPR_DEPTH) {
         return 0.0;
      }

      String name = rawName.trim();
      if (name.length() > 10 && name.regionMatches(true, 0, "electrics.", 0, 10)) {
         Double base = this.baseSignals.get(name.substring(10).toLowerCase(Locale.ROOT));
         return base == null ? 0.0 : base;
      }

      String key = name.toLowerCase(Locale.ROOT);
      Double cached = this.customCache.get(key);
      if (cached != null) {
         return cached;
      }

      SignalExpr custom = this.customValues.get(key);
      if (custom != null) {
         double value = custom.eval((variable, nextDepth) -> this.signalValue(variable, nextDepth), depth + 1);
         if (!Double.isFinite(value)) {
            value = 0.0;
         }

         this.customCache.put(key, value);
         return value;
      }

      Double base = this.baseSignals.get(key);
      return base == null ? 0.0 : base;
   }

   private static String safe(String value) {
      return value == null ? "" : value.trim();
   }

   public static final class GlowRule {
      public final String key;
      public final String off;
      public final String on;
      public final String onIntense;
      public final String singleSignal;
      public final Map<String, Double> weights;
      public final float emissiveOnMax;
      private volatile int state;

      GlowRule(String key, String off, String on, String onIntense, String singleSignal, Map<String, Double> weights, float emissiveOnMax) {
         this.key = key;
         this.off = off;
         this.on = on;
         this.onIntense = onIntense;
         this.singleSignal = singleSignal;
         this.weights = weights;
         this.emissiveOnMax = emissiveOnMax;
      }

      public int state() {
         return this.state;
      }
   }

   @FunctionalInterface
   private interface SignalResolver {
      double resolve(String name, int depth);
   }

   @FunctionalInterface
   private interface SignalExpr {
      double eval(SignalResolver resolver, int depth);
   }

   private static final class ExprParser {
         private final String source;
         private int pos;

         private ExprParser(String source) {
            this.source = source;
         }

         static SignalExpr parse(String source) {
            if (source == null) {
               return null;
            }

            try {
               ExprParser parser = new ExprParser(source);
               SignalExpr expr = parser.parseExpression();
               if (expr == null) {
                  return (resolver, depth) -> 0.0;
               }

               return expr;
            } catch (RuntimeException failure) {
               return null;
            }
         }

         private SignalExpr parseExpression() {
            SignalExpr left = this.parseTerm();
            if (left == null) {
               return null;
            }

            while (true) {
               this.skipWhitespace();
               if (this.peek('+')) {
                  this.pos++;
                  SignalExpr right = this.parseTerm();
                  if (right == null) {
                     return left;
                  }

                  SignalExpr l = left;
                  left = (resolver, depth) -> l.eval(resolver, depth) + right.eval(resolver, depth);
               } else if (this.peek('-')) {
                  this.pos++;
                  SignalExpr right = this.parseTerm();
                  if (right == null) {
                     return left;
                  }

                  SignalExpr l = left;
                  left = (resolver, depth) -> l.eval(resolver, depth) - right.eval(resolver, depth);
               } else {
                  return left;
               }
            }
         }

         private SignalExpr parseTerm() {
            SignalExpr left = this.parseFactor();
            if (left == null) {
               return null;
            }

            while (true) {
               this.skipWhitespace();
               if (this.peek('*')) {
                  this.pos++;
                  SignalExpr right = this.parseFactor();
                  if (right == null) {
                     return left;
                  }

                  SignalExpr l = left;
                  left = (resolver, depth) -> l.eval(resolver, depth) * right.eval(resolver, depth);
               } else if (this.peek('/')) {
                  this.pos++;
                  SignalExpr right = this.parseFactor();
                  if (right == null) {
                     return left;
                  }

                  SignalExpr l = left;
                  left = (resolver, depth) -> {
                     double denominator = right.eval(resolver, depth);
                     return denominator == 0.0 ? 0.0 : l.eval(resolver, depth) / denominator;
                  };
               } else {
                  return left;
               }
            }
         }

         private SignalExpr parseFactor() {
            this.skipWhitespace();
            if (this.pos >= this.source.length()) {
               return null;
            }

            char c = this.source.charAt(this.pos);
            if (c == '+') {
               this.pos++;
               return this.parseFactor();
            } else if (c == '-') {
               this.pos++;
               SignalExpr inner = this.parseFactor();
               return inner == null ? null : (resolver, depth) -> -inner.eval(resolver, depth);
            } else if (c == '(') {
               this.pos++;
               SignalExpr inner = this.parseExpression();
               this.skipWhitespace();
               if (this.peek(')')) {
                  this.pos++;
               }

               return inner;
            } else if (Character.isDigit(c) || c == '.') {
               int start = this.pos;
               this.pos++;

               while (this.pos < this.source.length()) {
                  char d = this.source.charAt(this.pos);
                  if (!Character.isDigit(d) && d != '.') {
                     break;
                  }

                  this.pos++;
               }

               try {
                  double constant = Double.parseDouble(this.source.substring(start, this.pos));
                  return Double.isFinite(constant) ? (resolver, depth) -> constant : null;
               } catch (NumberFormatException failure) {
                  return null;
               }
            } else if (Character.isLetter(c) || c == '_') {
               int start = this.pos;
               this.pos++;

               while (this.pos < this.source.length()) {
                  char d = this.source.charAt(this.pos);
                  if (!Character.isLetterOrDigit(d) && d != '_' && d != '.') {
                     break;
                  }

                  this.pos++;
               }

               String name = this.source.substring(start, this.pos);
               int afterName = this.pos;
               this.skipWhitespace();
               if (this.peek('(')) {
                  this.pos++;
                  List<SignalExpr> args = new ArrayList<>();
                  this.skipWhitespace();
                  if (!this.peek(')')) {
                     while (true) {
                        SignalExpr arg = this.parseExpression();
                        if (arg == null) {
                           return null;
                        }

                        args.add(arg);
                        this.skipWhitespace();
                        if (this.peek(',')) {
                           this.pos++;
                           continue;
                        }

                        if (this.peek(')')) {
                           this.pos++;
                           break;
                        }

                        return null;
                     }
                  } else {
                     this.pos++;
                  }

                  SignalExpr call = function(name, args);
                  return call != null ? call : (resolver, depth) -> 0.0;
               }

               this.pos = afterName;
               return (resolver, depth) -> resolver.resolve(name, depth);
            } else {
               return null;
            }
         }

         private static SignalExpr function(String rawName, List<SignalExpr> args) {
            String name = rawName == null ? "" : rawName.toLowerCase(Locale.ROOT);
            switch (name) {
               case "clamp":
                  if (args.size() == 3) {
                     SignalExpr value = args.get(0);
                     SignalExpr low = args.get(1);
                     SignalExpr high = args.get(2);
                     return (resolver, depth) -> {
                        double lo = low.eval(resolver, depth);
                        double hi = high.eval(resolver, depth);
                        if (lo > hi) {
                           double swap = lo;
                           lo = hi;
                           hi = swap;
                        }

                        double v = value.eval(resolver, depth);
                        return v < lo ? lo : (v > hi ? hi : v);
                     };
                  }
                  break;
               case "min":
               case "max":
                  if (!args.isEmpty()) {
                     List<SignalExpr> copied = List.copyOf(args);
                     boolean minimum = "min".equals(name);
                     return (resolver, depth) -> {
                        double result = minimum ? Double.POSITIVE_INFINITY : Double.NEGATIVE_INFINITY;

                        for (SignalExpr arg : copied) {
                           double v = arg.eval(resolver, depth);
                           result = minimum ? Math.min(result, v) : Math.max(result, v);
                        }

                        return Double.isFinite(result) ? result : 0.0;
                     };
                  }
                  break;
               case "abs":
                  if (args.size() == 1) {
                     SignalExpr value = args.get(0);
                     return (resolver, depth) -> Math.abs(value.eval(resolver, depth));
                  }
                  break;
               case "floor":
                  if (args.size() == 1) {
                     SignalExpr value = args.get(0);
                     return (resolver, depth) -> Math.floor(value.eval(resolver, depth));
                  }
                  break;
               case "ceil":
                  if (args.size() == 1) {
                     SignalExpr value = args.get(0);
                     return (resolver, depth) -> Math.ceil(value.eval(resolver, depth));
                  }
                  break;
               case "round":
                  if (args.size() == 1) {
                     SignalExpr value = args.get(0);
                     return (resolver, depth) -> Math.rint(value.eval(resolver, depth));
                  }
                  break;
               case "sqrt":
                  if (args.size() == 1) {
                     SignalExpr value = args.get(0);
                     return (resolver, depth) -> {
                        double v = value.eval(resolver, depth);
                        return v <= 0.0 ? 0.0 : Math.sqrt(v);
                     };
                  }
                  break;
               case "sign":
                  if (args.size() == 1) {
                     SignalExpr value = args.get(0);
                     return (resolver, depth) -> Math.signum(value.eval(resolver, depth));
                  }
                  break;
               case "pow":
                  if (args.size() == 2) {
                     SignalExpr base = args.get(0);
                     SignalExpr exponent = args.get(1);
                     return (resolver, depth) -> {
                        double result = Math.pow(base.eval(resolver, depth), exponent.eval(resolver, depth));
                        return Double.isFinite(result) ? result : 0.0;
                     };
                  }
                  break;
               case "smoothstep":
                  if (args.size() == 3) {
                     SignalExpr edge0 = args.get(0);
                     SignalExpr edge1 = args.get(1);
                     SignalExpr value = args.get(2);
                     return (resolver, depth) -> {
                        double e0 = edge0.eval(resolver, depth);
                        double e1 = edge1.eval(resolver, depth);
                        if (e0 == e1) {
                           return 0.0;
                        }

                        double t = (value.eval(resolver, depth) - e0) / (e1 - e0);
                        t = Math.max(0.0, Math.min(1.0, t));
                        return t * t * (3.0 - 2.0 * t);
                     };
                  }
                  break;
               default:
                  return null;
            }

            return null;
         }

         private void skipWhitespace() {
            while (this.pos < this.source.length() && Character.isWhitespace(this.source.charAt(this.pos))) {
               this.pos++;
            }
         }

         private boolean peek(char expected) {
            return this.pos < this.source.length() && this.source.charAt(this.pos) == expected;
         }
      }
}
