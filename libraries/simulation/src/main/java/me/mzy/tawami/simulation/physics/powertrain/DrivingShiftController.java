// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.input.LinearRamp;

import java.util.List;
import java.util.Map;

/** Driver-facing shift policy. The transmission solvers still own physical torque transfer. */
final class DrivingShiftController {
    private static final double SLIP_MIN_SPEED = 2.0;
    private static final double SLIDE_ENTER = Math.toRadians(12);
    private static final double SLIDE_EXIT = Math.toRadians(7);
    private static final double SPIN_ENTER_MPS = 3.0;
    private static final double SPIN_EXIT_MPS = 1.5;
    private static final double SPIN_SPEED_FRACTION = 0.15;
    private static final double SLIP_RELEASE_SECONDS = 0.30;
    private static final double PEDAL_OVERRIDE = 0.05;
    private static final double PEDAL_DISCONNECTED = 0.95;
    private static final double LIGHT_UPSHIFT_FRACTION = 0.40;
    private static final double FIRST_UPSHIFT_FRACTION = 0.55;
    private static final double FULL_UPSHIFT_FRACTION = 0.90;
    private static final double FULL_BRAKE_DOWNSHIFT_FRACTION = 0.95;
    private static final double SHIFT_HYSTERESIS = 0.05;
    private static final float SHIFT_PEDAL_DEADZONE = 0.05f;
    private static final double SHIFT_PEDAL_RAMP_SECONDS = 0.15;
    private static final double SHIFT_RPM_MARGIN = 0.97;
    private static final double AT_REDLINE_UPSHIFT_FRACTION = 0.96;
    private static final double LAUNCH_INPUT = 0.05;
    private static final double LAUNCH_START_IDLE_FACTOR = 1.25;
    private static final double LAUNCH_TARGET_IDLE_FACTOR = 2.0;
    private static final double ROLLING_LOCK_IDLE_FACTOR = 1.15;
    private static final double MATCH_RPM_BAND = 350;
    private static final double MAX_MATCH_SECONDS = 0.22;
    private static final double MANUAL_UPSHIFT_THROTTLE = 0.15;
    private static final double DCT_UPSHIFT_THROTTLE = 0.35;
    private static final double AT_UPSHIFT_THROTTLE = 0.75;
    private static final double DEFAULT_AT_SHIFT_SECONDS = 0.24;
    private static final double DEFAULT_LOCKUP_IDLE_FACTOR = 1.8;
    private static final double DEFAULT_LOCKUP_RANGE_RPM = 450;
    private static final double DEFAULT_LOCKUP_RATE = 5;
    private static final int DEFAULT_LOCKUP_MIN_GEAR = 2;
    private static final double DEFAULT_SHIFT_INTERVAL = 0.45;
    private static final double DEFAULT_MANUAL_SHIFT_DELAY = 0.13;
    private static final double DEFAULT_DCT_CLUTCH_TIME = 0.05;
    private static final double DEFAULT_REV_MATCH_THROTTLE = 0.50;
    private static final double DEFAULT_CLUTCH_IN_RATE = 30;
    private static final double DEFAULT_CLUTCH_OUT_RATE = 5;
    private static final double DEFAULT_DCT_LAUNCH_RATE = 5;

    enum Kind { MANUAL, DCT, AT }

    private final Kind kind;
    private final ManualGearboxSolver gearbox;
    private final double[] lowUp, highUp, lowDown, highDown;
    private final LinearRamp shiftThrottle = new LinearRamp(SHIFT_PEDAL_RAMP_SECONDS, SHIFT_PEDAL_RAMP_SECONDS);
    private final LinearRamp shiftBrake = new LinearRamp(SHIFT_PEDAL_RAMP_SECONDS, SHIFT_PEDAL_RAMP_SECONDS);
    private final double idle, max, interval, manualDelay, clutchIn, clutchOut, launchStart, launchTarget, blip, atThrottle, dctTime;
    private final double atShiftTime, lockupRpm, lockupRange, lockupMinGear, lockupInRate, lockupOutRate;
    private double cooldown, clearSlipTime, shiftTime, matchTime, assistPedal = 1;
    private double atStartRatio, lockup;
    private int atFromGear;
    private boolean holding, downshift, upshift, sport, clutchAssist, automaticPending;
    private int pending = -1;
    float throttle, pedal;

    DrivingShiftController(Kind kind, ManualGearboxSolver gearbox, double idle, double max,
                           Map<String, Object> authored, Map<String, Object> gearboxParameters) {
        this.kind = kind;
        this.gearbox = gearbox;
        this.idle = idle;
        this.max = max;
        int count = gearbox.gearCount();
        lowUp = new double[count];
        highUp = new double[count];
        lowDown = new double[count];
        highDown = new double[count];
        int previous = -1;
        for (int i = 0; i < count; i++) {
            if (gearbox.ratioAt(i) <= 0) continue;
            // JBeam reserves slots 0 and 1 for reverse and neutral.
            int slot = gearbox.forwardGearNumber(i) + 1;
            // Leave room for a return to first on slow approaches.
            double light = previous < 0 ? FIRST_UPSHIFT_FRACTION : LIGHT_UPSHIFT_FRACTION;
            lowUp[i] = shiftPoint(authored.get("lowShiftUpRPM"), slot, max * light);
            highUp[i] = shiftPoint(authored.get("highShiftUpRPM"), slot, max * FULL_UPSHIFT_FRACTION);
            if (previous >= 0) {
                double scale = gearbox.ratioAt(i) / gearbox.ratioAt(previous);
                lowDown[i] = downPoint(authored.get("lowShiftDownRPM"), slot, lowUp[previous], scale);
                highDown[i] = downPoint(authored.get("highShiftDownRPM"), slot, highUp[previous], scale);
            }
            previous = i;
        }
        interval = setting(authored, "transmissionGearChangeDelay", DEFAULT_SHIFT_INTERVAL);
        manualDelay = setting(authored, "transmissionShiftDelay", DEFAULT_MANUAL_SHIFT_DELAY);
        clutchIn = positiveSetting(authored, "clutchInRate", DEFAULT_CLUTCH_IN_RATE);
        clutchOut = kind == Kind.DCT ? DEFAULT_DCT_LAUNCH_RATE : positiveSetting(authored, "clutchOutRate", DEFAULT_CLUTCH_OUT_RATE);
        double launchLimit = Math.max(idle, max * SHIFT_RPM_MARGIN);
        launchStart = Math.clamp(setting(authored, "clutchLaunchStartRPM", idle * LAUNCH_START_IDLE_FACTOR), idle, launchLimit);
        launchTarget = Math.clamp(setting(authored, "clutchLaunchTargetRPM", idle * LAUNCH_TARGET_IDLE_FACTOR), launchStart, launchLimit);
        blip = Math.clamp(setting(authored, "revMatchThrottle", DEFAULT_REV_MATCH_THROTTLE), 0, 1);
        atThrottle = Math.clamp(setting(authored, "throttleCoefWhileShifting", AT_UPSHIFT_THROTTLE), 0, 1);
        dctTime = setting(authored, "dctClutchTime", setting(gearboxParameters, "tawamiClutchTime", DEFAULT_DCT_CLUTCH_TIME));
        double atMinTime = positiveSetting(authored, "minGearChangeTime", DEFAULT_AT_SHIFT_SECONDS);
        double atMaxTime = positiveSetting(authored, "maxGearChangeTime", atMinTime);
        atShiftTime = positiveSetting(authored, "sportGearChangeTime", Math.max(atMinTime, atMaxTime));
        lockupRpm = setting(authored, "torqueConverterLockupRPM", idle * DEFAULT_LOCKUP_IDLE_FACTOR);
        lockupRange = positiveSetting(authored, "torqueConverterLockupRange", DEFAULT_LOCKUP_RANGE_RPM);
        lockupMinGear = setting(authored, "torqueConverterLockupMinGear", DEFAULT_LOCKUP_MIN_GEAR);
        double lockupRate = positiveSetting(authored, "torqueConverterLockupRate", DEFAULT_LOCKUP_RATE);
        lockupInRate = positiveSetting(authored, "torqueConverterLockupInRate", lockupRate);
        lockupOutRate = positiveSetting(authored, "torqueConverterLockupOutRate", lockupRate);
        sport = defaultsToSport();
    }

    boolean defaultsToSport() { return kind != Kind.MANUAL; }
    boolean sport() { return sport; }
    boolean holding() { return sport && holding; }
    boolean clutchAssist() { return clutchAssist; }
    double dctTime() { return dctTime; }
    boolean atShifting() { return kind == Kind.AT && shiftTime > 0; }
    double lockup() { return lockup; }
    String displayedGear() { return atShifting() ? gearbox.labelAt(atFromGear) : gearbox.label(); }

    double ratio() {
        if (!atShifting()) return gearbox.ratio();
        double progress = atProgress();
        double blend = progress * progress * (3 - 2 * progress);
        return atStartRatio + (gearbox.ratio() - atStartRatio) * blend;
    }

    private double atProgress() { return 1 - shiftTime / atShiftTime; }

    void reset() {
        cooldown = clearSlipTime = shiftTime = matchTime = 0;
        shiftThrottle.reset();
        shiftBrake.reset();
        assistPedal = 1;
        lockup = 0;
        pending = -1;
        downshift = upshift = holding = clutchAssist = automaticPending = false;
    }

    void step(double dt, double mode, boolean autoClutch, boolean revMatch, boolean lift,
              long up, long down, float driverThrottle, float driverPedal, float driverBrake,
              boolean running, double rpm, double outputRpm,
              double speed, double outputRpmPerMps, double sideslip, double wheelSpin) {
        boolean nextSport = mode == 0 ? defaultsToSport() : mode > 0;
        if (sport != nextSport) {
            if (automaticPending) {
                pending = -1;
                automaticPending = false;
            }
            cooldown = interval;
        }
        sport = nextSport;
        clutchAssist = kind == Kind.MANUAL && (sport || autoClutch);
        boolean pedalOverride = kind == Kind.MANUAL && driverPedal > PEDAL_OVERRIDE;
        updateHold(dt, speed, sideslip, wheelSpin);
        cooldown = Math.max(0, cooldown - dt);
        shiftTime = Math.max(0, shiftTime - dt);
        throttle = driverThrottle;
        pedal = driverPedal;
        float smoothedThrottle = shiftPedalDemand(shiftThrottle.update(driverThrottle, (float) dt));
        float smoothedBrake = shiftPedalDemand(shiftBrake.update(driverBrake, (float) dt));
        boolean braking = driverBrake > SHIFT_PEDAL_DEADZONE || smoothedBrake > 0;
        boolean canUpshift = !braking && driverThrottle > SHIFT_PEDAL_DEADZONE && smoothedThrottle > 0;
        double upDemand = Math.max(shiftPedalDemand(driverThrottle), smoothedThrottle);

        if (automaticPending && (holding || pedalOverride || !sport)) {
            pending = -1;
            automaticPending = false;
        }
        int current = gearbox.index();
        boolean playerRequest = up != 0 || down != 0;
        if (playerRequest) {
            if (automaticPending) {
                pending = -1;
                automaticPending = false;
            }
            int from = pending >= 0 ? pending : current;
            int target = gearbox.shiftedIndex(gearbox.shiftedIndex(from, up), -down);
            if (target == current) pending = -1;
            if (target != current && allowsGear(target, outputRpm, kind != Kind.MANUAL || sport)) {
                if (kind == Kind.MANUAL && clutchAssist && !pedalOverride && running) {
                    if (target != pending) matchTime = manualDelay;
                    pending = target;
                } else {
                    pending = -1;
                    engage(target);
                }
            }
        } else if ((pending < 0 || automaticPending) && sport && !holding && running
                && !pedalOverride && cooldown == 0 && !atShifting()) {
            int target = automaticTarget(current, speed, outputRpmPerMps, outputRpm, rpm,
                    smoothedThrottle, upDemand, smoothedBrake, canUpshift);
            if (target != current) {
                if (kind == Kind.MANUAL) {
                    pending = target;
                    if (!automaticPending) matchTime = manualDelay;
                    automaticPending = true;
                } else engage(target);
            } else if (automaticPending) {
                pending = -1;
                automaticPending = false;
            }
        }

        if (kind == Kind.MANUAL && pending >= 0) {
            if (pedalOverride || !clutchAssist) engage(pending);
            else {
                assistPedal = Math.min(1, assistPedal + dt * clutchIn);
                if (assistPedal == 1) matchTime -= dt;
                if (matchTime <= 0 && assistPedal == 1) {
                    if (allowsGear(pending, outputRpm, automaticPending || sport)) engage(pending);
                    else {
                        pending = -1;
                        automaticPending = false;
                    }
                }
                pedal = (float) Math.max(pedal, assistPedal);
            }
            if (pending >= 0) {
                double targetRatio = gearbox.ratioAt(pending);
                if (lift && targetRatio > 0 && targetRatio < gearbox.ratioAt(current)) throttle *= MANUAL_UPSHIFT_THROTTLE;
                return;
            }
        }

        if (kind == Kind.AT) {
            double turbineRpm = outputRpm * gearbox.ratio();
            double desiredLockup = 0;
            if (running && !holding && !atShifting() && gearbox.ratio() > 0
                    && gearbox.forwardGearNumber(gearbox.index()) >= lockupMinGear) {
                desiredLockup = Math.clamp((turbineRpm - lockupRpm) / lockupRange, 0, 1);
            }
            lockup = Math.clamp(desiredLockup, Math.max(0, lockup - dt * lockupOutRate),
                    Math.min(1, lockup + dt * lockupInRate));
        }

        boolean blipping = running && downshift && shiftTime > 0 && blip > 0 && (kind == Kind.DCT || kind == Kind.MANUAL && revMatch)
                && (kind != Kind.MANUAL || driverPedal >= PEDAL_DISCONNECTED || clutchAssist && !pedalOverride);
        if (blipping) {
            double target = Math.min(max * SHIFT_RPM_MARGIN, outputRpm * gearbox.ratio());
            double gap = target - rpm;
            if (gap > 0) throttle = (float) Math.max(throttle, blip * Math.clamp(gap / MATCH_RPM_BAND, 0, 1));
            else shiftTime = 0;
        } else if (upshift && shiftTime > 0) {
            throttle *= switch (kind) {
                case DCT -> DCT_UPSHIFT_THROTTLE;
                case AT -> {
                    double progress = atProgress();
                    yield 1 - (1 - atThrottle) * 4 * progress * (1 - progress);
                }
                case MANUAL -> lift ? MANUAL_UPSHIFT_THROTTLE : 1;
            };
        }

        if ((clutchAssist && !pedalOverride) || kind == Kind.DCT) {
            double desired = blipping && kind == Kind.MANUAL && shiftTime > 0 ? 1
                    : launchPedal(running, rpm, Math.abs(outputRpm * gearbox.ratio()), driverThrottle);
            assistPedal = Math.clamp(desired, Math.max(0, assistPedal - dt * clutchOut), Math.min(1, assistPedal + dt * clutchIn));
            pedal = (float) Math.max(pedal, assistPedal);
        } else {
            assistPedal = pedal;
        }
    }

    private void updateHold(double dt, double speed, double sideslip, double wheelSpin) {
        double angle = speed >= SLIP_MIN_SPEED && Double.isFinite(sideslip) ? Math.abs(sideslip) : 0;
        double spin = wheelSpin - SPIN_SPEED_FRACTION * speed;
        if (angle >= SLIDE_ENTER || spin >= SPIN_ENTER_MPS) {
            holding = true;
            clearSlipTime = 0;
        } else if (holding) {
            clearSlipTime = angle <= SLIDE_EXIT && spin <= SPIN_EXIT_MPS ? clearSlipTime + dt : 0;
            if (clearSlipTime >= SLIP_RELEASE_SECONDS) holding = false;
        }
    }

    private int automaticTarget(int current, double speed, double outputRpmPerMps, double outputRpm, double rpm,
                                double downDemand, double upDemand, double brake, boolean canUpshift) {
        if (gearbox.ratio() <= 0 || !Double.isFinite(speed)
                || !Double.isFinite(outputRpmPerMps) || outputRpmPerMps <= 0) return current;

        double coupledOutputRpm = speed * outputRpmPerMps;
        int target = current;
        for (int gear = current - 1; gear >= 0; gear--) {
            double ratio = gearbox.ratioAt(gear);
            if (ratio <= 0) continue;
            double fromRatio = gearbox.ratioAt(target);
            double threshold = interpolate(lowDown[target], highDown[target], downDemand);
            double brakingLimit = max * FULL_BRAKE_DOWNSHIFT_FRACTION * fromRatio / ratio;
            if (coupledOutputRpm * fromRatio >= interpolate(threshold, brakingLimit, brake)
                    || !allowsGear(gear, outputRpm, true)) break;
            target = gear;
        }
        if (target != current) return target;
        double upThreshold = interpolate(lowUp[current], highUp[current], upDemand);
        boolean speedUpshift = coupledOutputRpm * gearbox.ratio() >= upThreshold;
        boolean redlineUpshift = kind == Kind.AT && rpm >= Math.max(upThreshold, max * AT_REDLINE_UPSHIFT_FRACTION);
        if (canUpshift && (speedUpshift || redlineUpshift)) {
            for (int gear = current + 1; gear < gearbox.gearCount(); gear++) {
                double nextRatio = gearbox.ratioAt(gear);
                if (nextRatio <= 0 || !allowsGear(gear, outputRpm, true)) continue;
                if (!speedUpshift && coupledOutputRpm * nextRatio < interpolate(lowDown[gear], highDown[gear], downDemand))
                    break;
                return gear;
            }
        }
        return current;
    }

    private static float shiftPedalDemand(float input) {
        return Math.max(0, (input - SHIFT_PEDAL_DEADZONE) / (1 - SHIFT_PEDAL_DEADZONE));
    }

    private static double interpolate(double low, double high, double demand) {
        return low + (high - low) * demand;
    }

    private double shiftPoint(Object value, int slot, double fallback) {
        if (value instanceof List<?> points) value = slot < points.size() ? points.get(slot) : null;
        return value instanceof Number n && n.doubleValue() > 0 && n.doubleValue() <= max
                ? n.doubleValue() : fallback;
    }

    private double downPoint(Object value, int slot, double lowerUp, double scale) {
        // Keep the post-downshift RPM below the lower gear's upshift point.
        double limit = (lowerUp - Math.min(max * SHIFT_HYSTERESIS, lowerUp * .2)) * scale;
        return Math.min(limit, shiftPoint(value, slot, limit));
    }

    private boolean allowsGear(int target, double outputRpm, boolean protect) {
        double ratio = gearbox.ratioAt(target);
        return !protect || ratio == 0 || Double.isFinite(outputRpm)
                && Math.abs(ratio * outputRpm) < max * SHIFT_RPM_MARGIN;
    }

    private void engage(int target) {
        double previousEffectiveRatio = ratio();
        double oldRatio = gearbox.ratio(), targetRatio = gearbox.ratioAt(target);
        if (!atShifting()) atFromGear = gearbox.index();
        atStartRatio = previousEffectiveRatio;
        upshift = oldRatio > targetRatio && targetRatio > 0;
        downshift = oldRatio > 0 && targetRatio > oldRatio;
        cooldown = interval;
        shiftTime = switch (kind) {
            case MANUAL -> downshift ? MAX_MATCH_SECONDS : manualDelay;
            case DCT -> dctTime;
            case AT -> oldRatio > 0 && targetRatio > 0 ? atShiftTime : 0;
        };
        pending = -1;
        automaticPending = false;
        gearbox.select(target);
    }

    private double launchPedal(boolean running, double rpm, double coupledRpm, double driverThrottle) {
        if (!running || gearbox.ratio() == 0) return 1;
        double rolling = Math.clamp((Math.min(rpm, coupledRpm) - idle)
                / Math.max(1, idle * (ROLLING_LOCK_IDLE_FACTOR - 1)), 0, 1);
        double launch = driverThrottle <= LAUNCH_INPUT ? 0
                : Math.clamp((rpm - launchStart) / Math.max(1, launchTarget - launchStart), 0, 1);
        return 1 - Math.max(rolling, launch);
    }

    private static double positiveSetting(Map<String, Object> values, String name, double fallback) {
        double value = setting(values, name, fallback);
        return value > 0 ? value : fallback;
    }

    private static double setting(Map<String, Object> values, String name, double fallback) {
        return values.get(name) instanceof Number number && Double.isFinite(number.doubleValue())
                && number.doubleValue() >= 0 ? number.doubleValue() : fallback;
    }
}
