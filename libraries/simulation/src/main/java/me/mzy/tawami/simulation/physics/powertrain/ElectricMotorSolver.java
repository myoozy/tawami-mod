package me.mzy.tawami.simulation.physics.powertrain;

import java.util.List;
import java.util.Map;

/**
 * Tawami pure-electric motor and battery model.
 *
 * <p>Motor: speed-dependent torque curve multiplied by driver throttle, integrated with rotor
 * inertia, constant Coulomb friction and viscous dynamic friction. The motor connects to the
 * existing wheel/differential/reaction solvers through the same State contract used by the
 * combustion engine path.</p>
 *
 * <p>Battery: energy is integrated from mechanical shaft work. Motoring draws
 * {@code mech / dischargeEfficiency}; regenerative braking (throttle released or brake applied)
 * returns {@code |mech| * regenEfficiency} while the battery has room. Positive torque is tapered
 * to zero as usable charge approaches zero.</p>
 */
public final class ElectricMotorSolver {
   private static final double RPM_TO_RAD_PER_SECOND = Math.PI / 30.0;
   private static final double KWH_TO_JOULE = 3600000.0;
   private static final double DEFAULT_DISCHARGE_EFFICIENCY = 0.92;
   private static final double DEFAULT_REGEN_EFFICIENCY = 0.65;
   private static final double COAST_REGEN_FRACTION = 0.45;
   private static final double REGEN_MIN_OMEGA = 2.0;
   private static final double REGEN_FADE_OMEGA = 6.0;

   private final String motorName;
   private final double[] curveRpm;
   private final double[] curveTorque;
   private final double maxRPM;
   private final double inertia;
   private final double friction;
   private final double dynamicFriction;
   private final double maxRegenTorque;
   private final double maxRegenPowerW;
   private final double dischargeEfficiency;
   private final double regenEfficiency;
   private final Battery battery;

   public ElectricMotorSolver(BaselinePowertrainConfig.Device motor, Map<String, Battery> batteries, List<String> diagnostics) {
      if (!"electricMotor".equals(motor.type())) {
         throw new IllegalArgumentException("electricMotor device required");
      }

      this.motorName = motor.name();
      Map<String, Object> p = motor.parameters();
      this.maxRPM = requirePositive(p.get("maxRPM"), "maxRPM");
      this.inertia = requirePositive(p.get("inertia"), "inertia");
      this.friction = nonnegativeOrZero(p.get("friction"), "friction");
      this.dynamicFriction = nonnegativeOrZero(p.get("dynamicFriction"), "dynamicFriction");

      Curve curve = parseCurve(p.get("torque"), this.maxRPM);
      this.curveRpm = curve.rpm;
      this.curveTorque = curve.torque;
      double peak = 0.0;

      for (double value : this.curveTorque) {
         peak = Math.max(peak, value);
      }

      double regenTorque = peak * 0.5;
      if (p.containsKey("maxRegenTorque")) {
         regenTorque = nonnegativeOrZero(p.get("maxRegenTorque"), "maxRegenTorque");
      } else if (p.containsKey("maximumWantedRegenTorque")) {
         regenTorque = Math.min(nonnegativeOrZero(p.get("maximumWantedRegenTorque"), "maximumWantedRegenTorque"), peak * 1.5);
      }

      this.maxRegenTorque = regenTorque;
      if (p.containsKey("maxRegenPower")) {
         double kw = nonnegativeOrZero(p.get("maxRegenPower"), "maxRegenPower");
         this.maxRegenPowerW = kw <= 0.0 ? 0.0 : kw * 1000.0;
      } else {
         this.maxRegenPowerW = Double.POSITIVE_INFINITY;
      }

      Battery attached = null;
      Object storage = p.get("energyStorage");
      if (storage instanceof String storageName && !storageName.isBlank()) {
         attached = batteries.get(storageName);
         if (attached == null) {
            diagnostics.add("Drive '" + this.motorName + "': energyStorage '" + storageName + "' was not found; battery energy is not tracked (Tawami policy)");
         }
      } else {
         diagnostics.add("Drive '" + this.motorName + "': electricMotor has no energyStorage; battery energy is not tracked (Tawami policy)");
      }

      this.battery = attached;
      double dischargeDefault = attached == null ? DEFAULT_DISCHARGE_EFFICIENCY : attached.dischargeEfficiency();
      double regenDefault = attached == null ? DEFAULT_REGEN_EFFICIENCY : attached.regenEfficiency();
      this.dischargeEfficiency = efficiencyOverride(p.get("tawamiDischargeEfficiency"), dischargeDefault, "tawamiDischargeEfficiency", diagnostics);
      this.regenEfficiency = efficiencyOverride(p.get("tawamiRegenEfficiency"), regenDefault, "tawamiRegenEfficiency", diagnostics);

      if (p.containsKey("electricalEfficiency")) {
         diagnostics.add(
            "Drive '" + this.motorName + "': electricalEfficiency is retained as metadata; Tawami uses explicit discharge/regen efficiencies "
               + "(defaults " + DEFAULT_DISCHARGE_EFFICIENCY + "/" + DEFAULT_REGEN_EFFICIENCY + ", override with tawamiDischargeEfficiency/tawamiRegenEfficiency)"
         );
      }
   }

   public double maxRPM() {
      return this.maxRPM;
   }

   public double inertia() {
      return this.inertia;
   }

   public double friction() {
      return this.friction;
   }

   public double dynamicFriction() {
      return this.dynamicFriction;
   }

   public double peakTorque() {
      double peak = 0.0;

      for (double value : this.curveTorque) {
         peak = Math.max(peak, value);
      }

      return peak;
   }

   public double compatibilityIdleRPM() {
      return Math.max(0.01, this.maxRPM * 0.05);
   }

   public Battery battery() {
      return this.battery;
   }

   public double stateOfCharge() {
      return this.battery == null ? Double.NaN : this.battery.stateOfCharge();
   }

   public double chargeKWh() {
      return this.battery == null ? Double.NaN : this.battery.chargeKWh();
   }

   public double capacityKWh() {
      return this.battery == null ? Double.NaN : this.battery.capacityKWh();
   }

   public void reset(NaturallyAspiratedEngineSolver.State state) {
      state.angularVelocity = 0.0;
      state.combustionTorque = 0.0;
      state.actualThrottle = 0.0;
      state.running = true;
      state.limiterActive = false;
      state.limiterCutFraction = 0.0;
   }

   public void step(
      NaturallyAspiratedEngineSolver.State state,
      double dt,
      double throttleInput,
      double brakeInput,
      double loadTorque,
      double torqueFactor,
      boolean coupled
   ) {
      if (!(dt > 0.0) || !Double.isFinite(dt)) {
         return;
      }

      double throttle = clamp(throttleInput, 0.0, 1.0);
      double brake = clamp(brakeInput, 0.0, 1.0);
      double factor = clamp(torqueFactor, 0.0, 1.0);
      double load = Double.isFinite(loadTorque) ? loadTorque : 0.0;
      double omega = state.angularVelocity;
      if (!Double.isFinite(omega) || omega < 0.0) {
         omega = 0.0;
      }

      double rpm = omega / RPM_TO_RAD_PER_SECOND;
      boolean limiter = rpm >= this.maxRPM;
      double available = limiter ? 0.0 : this.curveTorque(rpm);
      double command = 0.0;

      if (coupled && throttle > 0.0 && available > 0.0) {
         command = available * throttle * factor;
         if (this.battery != null) {
            double charge = this.battery.chargeJ();
            if (charge <= 0.0) {
               command = 0.0;
            } else if (command > 0.0 && omega > 1.0E-6) {
               double powerElectric = command * omega / this.dischargeEfficiency;
               double maxElectric = charge / dt;
               if (powerElectric > maxElectric) {
                  command *= maxElectric / powerElectric;
               }
            }
         }
      } else if (coupled && throttle <= 0.02 && omega > REGEN_MIN_OMEGA && this.maxRegenTorque > 0.0) {
         double scale = Math.max(COAST_REGEN_FRACTION, brake);
         double fade = clamp((omega - REGEN_MIN_OMEGA) / REGEN_FADE_OMEGA, 0.0, 1.0);
         double regenTorque = this.maxRegenTorque * scale * fade;
         if (Double.isFinite(this.maxRegenPowerW)) {
            regenTorque = this.maxRegenPowerW <= 0.0 ? 0.0 : Math.min(regenTorque, this.maxRegenPowerW / omega);
         }

         if (this.battery != null) {
            double room = this.battery.roomJ();
            if (room <= 0.0) {
               regenTorque = 0.0;
            } else {
               double maxByRoom = room / this.regenEfficiency / (omega * dt);
               regenTorque = Math.min(regenTorque, maxByRoom);
            }
         }

         command = -regenTorque;
      }

      double drivenOmega = omega + dt * (command - load) / this.inertia;
      double remainingSpeed = Math.max(0.0, Math.abs(drivenOmega) - dt * this.friction / this.inertia);
      double nextOmega = Math.copySign(remainingSpeed / (1.0 + dt * this.dynamicFriction / this.inertia), drivenOmega);
      if (nextOmega < 0.0) {
         nextOmega = 0.0;
      }

      double maxOmega = this.maxRPM * RPM_TO_RAD_PER_SECOND;
      if (nextOmega > maxOmega) {
         nextOmega = maxOmega;
      }

      if (this.battery != null && omega > 0.0) {
         if (command > 0.0) {
            this.battery.dischargeJ(command * omega * dt / this.dischargeEfficiency);
         } else if (command < 0.0) {
            this.battery.regenJ(-command * omega * dt * this.regenEfficiency);
         }
      }

      state.angularVelocity = nextOmega;
      state.combustionTorque = command;
      state.actualThrottle = throttle * factor;
      state.running = true;
      state.limiterActive = limiter;
      state.limiterCutFraction = limiter ? 1.0 : 0.0;
   }

   private double curveTorque(double rpm) {
      if (rpm <= this.curveRpm[0]) {
         return this.curveTorque[0];
      }

      for (int i = 1; i < this.curveRpm.length; i++) {
         if (rpm <= this.curveRpm[i]) {
            double span = this.curveRpm[i] - this.curveRpm[i - 1];
            double fraction = span <= 0.0 ? 0.0 : (rpm - this.curveRpm[i - 1]) / span;
            return this.curveTorque[i - 1] + (this.curveTorque[i] - this.curveTorque[i - 1]) * fraction;
         }
      }

      return this.curveTorque[this.curveTorque.length - 1];
   }

   private static Curve parseCurve(Object value, double maxRPM) {
      if (value instanceof Number n && Double.isFinite(n.doubleValue()) && n.doubleValue() >= 0.0) {
         return new Curve(new double[]{0.0, maxRPM}, new double[]{n.doubleValue(), n.doubleValue()});
      } else if (!(value instanceof List<?> rows)) {
         throw new IllegalArgumentException("torque requires a finite nonnegative scalar or [RPM, torque] curve");
      } else {
         int offset = !rows.isEmpty() && rows.getFirst() instanceof List<?> first && !first.isEmpty() && first.getFirst() instanceof String ? 1 : 0;
         int count = rows.size() - offset;
         if (count < 1) {
            throw new IllegalArgumentException("torque curve requires at least one point");
         }

         double[] rpm = new double[count];
         double[] torque = new double[count];

         for (int i = 0; i < count; i++) {
            Object item = rows.get(offset + i);
            if (!(item instanceof List<?> point) || point.size() < 2) {
               throw new IllegalArgumentException("torque curve points require [RPM, torque]");
            }

            double r = requireFinite(point.get(0), "torque curve RPM");
            double t = requireFinite(point.get(1), "torque curve torque");
            if (r < 0.0 || t < 0.0 || i > 0 && !(r > rpm[i - 1])) {
               throw new IllegalArgumentException("torque curve requires nonnegative torque and strictly increasing RPM");
            }

            rpm[i] = r;
            torque[i] = t;
         }

         return new Curve(rpm, torque);
      }
   }

   private static double requireFinite(Object value, String name) {
      if (value instanceof Number n && Double.isFinite(n.doubleValue())) {
         return n.doubleValue();
      } else {
         throw new IllegalArgumentException(name + " must be a finite number");
      }
   }

   private static double requirePositive(Object value, String name) {
      double d = requireFinite(value, name);
      if (!(d > 0.0)) {
         throw new IllegalArgumentException(name + " must be positive");
      }

      return d;
   }

   private static double nonnegativeOrZero(Object value, String name) {
      if (value == null) {
         return 0.0;
      }

      double d = requireFinite(value, name);
      if (d < 0.0) {
         throw new IllegalArgumentException(name + " must be nonnegative");
      }

      return d;
   }

   private static double efficiencyOverride(Object value, double fallback, String field, List<String> diagnostics) {
      if (value == null) {
         return fallback;
      }

      if (value instanceof Number n && Double.isFinite(n.doubleValue()) && n.doubleValue() > 0.0 && n.doubleValue() <= 1.0) {
         return n.doubleValue();
      }

      diagnostics.add(field + " must be in (0,1]; using " + fallback + " (Tawami policy)");
      return fallback;
   }

   private static double clamp(double value, double min, double max) {
      return Double.isFinite(value) ? Math.max(min, Math.min(max, value)) : min;
   }

   private record Curve(double[] rpm, double[] torque) {
   }

   public static final class Battery {
      private final String name;
      private final double capacityJ;
      private final double initialChargeJ;
      private final double dischargeEfficiency;
      private final double regenEfficiency;
      private double chargeJ;

      private Battery(String name, double capacityJ, double initialChargeJ, double dischargeEfficiency, double regenEfficiency) {
         this.name = name;
         this.capacityJ = capacityJ;
         this.chargeJ = this.initialChargeJ = Math.max(0.0, Math.min(capacityJ, initialChargeJ));

         this.dischargeEfficiency = dischargeEfficiency;
         this.regenEfficiency = regenEfficiency;
      }

      public static Battery fromDevice(BaselinePowertrainConfig.Device device, List<String> diagnostics) {
         Map<String, Object> p = device.parameters();
         double capacityKWh = requirePositive(p.get("batteryCapacity"), "batteryCapacity");
         double capacityJ = capacityKWh * KWH_TO_JOULE;
         double initialKWh = capacityKWh;
         if (p.containsKey("startingCapacity")) {
            Object starting = p.get("startingCapacity");
            if (starting instanceof Number n && Double.isFinite(n.doubleValue())) {
               initialKWh = Math.max(0.0, Math.min(capacityKWh, n.doubleValue()));
            } else {
               diagnostics.add("Battery '" + device.name() + "': startingCapacity is not a resolved finite number; using full capacity (Tawami policy)");
            }
         }

         double discharge = efficiencyOverride(p.get("tawamiDischargeEfficiency"), DEFAULT_DISCHARGE_EFFICIENCY, "tawamiDischargeEfficiency", diagnostics);
         double regen = efficiencyOverride(p.get("tawamiRegenEfficiency"), DEFAULT_REGEN_EFFICIENCY, "tawamiRegenEfficiency", diagnostics);
         return new Battery(device.name(), capacityJ, initialKWh * KWH_TO_JOULE, discharge, regen);
      }

      public String name() {
         return this.name;
      }

      public double capacityKWh() {
         return this.capacityJ / KWH_TO_JOULE;
      }

      public double chargeKWh() {
         return this.chargeJ / KWH_TO_JOULE;
      }

      public double stateOfCharge() {
         return this.capacityJ <= 0.0 ? 0.0 : this.chargeJ / this.capacityJ;
      }

      public double chargeJ() {
         return this.chargeJ;
      }

      public double roomJ() {
         return Math.max(0.0, this.capacityJ - this.chargeJ);
      }

      public double dischargeEfficiency() {
         return this.dischargeEfficiency;
      }

      public double regenEfficiency() {
         return this.regenEfficiency;
      }

      public void dischargeJ(double energyJ) {
         if (Double.isFinite(energyJ) && energyJ > 0.0) {
            this.chargeJ = Math.max(0.0, this.chargeJ - energyJ);
         }
      }

      public void regenJ(double energyJ) {
         if (Double.isFinite(energyJ) && energyJ > 0.0) {
            this.chargeJ = Math.min(this.capacityJ, this.chargeJ + energyJ);
         }
      }

      public void reset() {
         this.chargeJ = this.initialChargeJ;
      }
   }
}
