// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.WheelLink;

/**
 * Volatile HUD/debug snapshot published at the end of every physics substep.
 * Only writes primitives and constant string literals so substep publishing allocates nothing.
 */
final class PowertrainTelemetry {
    volatile String drivingShiftDisplay = "";
    volatile float rpm, maxRpm, actualThrottle, clutchTorque, combustionTorque, activeRatio;
    volatile float wheelSpeedMps, airSpeedMps;
    volatile boolean running, limiting;
    volatile float limiterCutFraction;
    volatile String limiterType = "HARD";
    volatile String gearName = "N";
    volatile boolean turboActive;
    volatile float turboAngularVelocity;
    volatile float turboPressureTargetPSI;
    volatile float turboPressurePSI;
    volatile float turboSignedCurvePSI;
    volatile String turboObservation = "no turbo observer";
    volatile String turboSupplyType = "REQUEST";
    volatile String turboTorqueType = "NA FALLBACK";
    volatile float turboCombustionGain = 1;
    volatile boolean scActive;
    volatile float scPressure, scGain = 1;
    volatile String scObservation = "not equipped";
    volatile float targetInputRPM = Float.NaN, selectedSlipRPM = Float.NaN;
    volatile float clutchNominalCapacity = Float.NaN, maxTreadSpeed = Float.NaN;
    volatile String clutchCapacitySource = "n/a";

    void clearDrivingShiftDisplay() {
        drivingShiftDisplay = "";
    }

    void publish(SoftBodyVehicle vehicle, PowertrainDriveUnit[] units,
                 ProjectTurboPreparedDriver.SupplyMode turboSupplyMode, boolean turboTorqueEnabled) {
        targetInputRPM = selectedSlipRPM = clutchNominalCapacity = maxTreadSpeed = Float.NaN;
        clutchCapacitySource = "n/a";
        turboSupplyType = turboSupplyMode.name();
        turboTorqueType = turboTorqueEnabled ? "NA FALLBACK" : "OFF";
        turboActive = false;
        turboCombustionGain = 1;
        scActive = false;
        scPressure = 0;
        scGain = 1;
        scObservation = "not equipped";
        if (units.length == 0) {
            rpm = maxRpm = actualThrottle = clutchTorque = combustionTorque = activeRatio = turboAngularVelocity = limiterCutFraction = 0;
            wheelSpeedMps = 0;
            airSpeedMps = (float) vehicle.horizontalSpeedMps();
            limiterType = "HARD";
            turboPressurePSI = turboPressureTargetPSI = turboSignedCurvePSI = 0;
            running = limiting = false;
            gearName = "N";
            turboObservation = "no turbo observer";
            return;
        }
        PowertrainDriveUnit first = units[0];
        drivingShiftDisplay = first.shiftController == null ? "" : first.shiftController.sport()
                ? (first.shiftController.atShifting() ? "S · Shifting" : first.shiftController.holding() ? "S · Hold" : "S")
                : (first.shiftController.atShifting() ? "M · Shifting" : first.shiftController.clutchAssist() ? "M · Auto clutch" : "M");
        scActive = first.superchargerActive();
        scPressure = (float) first.superchargerPressurePSI();
        scGain = (float) first.superchargerAppliedCombustionGain();
        scObservation = first.superchargerDiagnostic();
        clutchNominalCapacity = (float) first.effectiveDryCapacity;
        // Reuse complete labels: publish runs every physics substep.
        boolean boostReserve = first.effectiveDryCapacity > first.nominalDryCapacity;
        if (first.hydraulic != null) {
            clutchCapacitySource = first.authoredDryCapacity ? "lockup authored"
                    : boostReserve ? "lockup boost reserve default" : "lockup NA reserve default";
        } else if (first.centrifugal != null) {
            clutchCapacitySource = first.authoredDryCapacity ? "centrifugal authored"
                    : boostReserve ? "centrifugal boost reserve default" : "centrifugal NA reserve default";
        } else {
            clutchCapacitySource = first.authoredDryCapacity ? "authored"
                    : boostReserve ? "boost reserve default" : "NA reserve default";
        }
        double output = 0, tread = 0, wheelSpeedSum = 0;
        int wheelSpeedCount = 0;
        for (int i = 0; i < first.wheels.length; i++) {
            WheelLink w = first.wheels[i];
            int wheelIdx = w.wheelIndex();
            double omega = vehicle.wheels.getAngularVelocity(wheelIdx);
            double radius = vehicle.wheels.tireRadius[wheelIdx];
            output += first.outputMap(i) * omega;
            double wheelTread = Math.abs(omega) * radius;
            tread = Math.max(tread, wheelTread);
            if (radius > 0.0 && Double.isFinite(wheelTread)) {
                wheelSpeedSum += wheelTread;
                wheelSpeedCount++;
            }
        }
        maxTreadSpeed = (float) tread;
        wheelSpeedMps = wheelSpeedCount > 0 ? (float) (wheelSpeedSum / wheelSpeedCount) : (float) tread;
        airSpeedMps = (float) vehicle.horizontalSpeedMps();
        if (first.hydraulic == null && first.totalRatio() != 0 && !(first.dct != null && first.dct.externalControl())) {
            double target = first.totalRatio() * output * 30 / Math.PI;
            targetInputRPM = (float) target;
            selectedSlipRPM = (float) (first.engine.angularVelocity * 30 / Math.PI - target);
        }
        if (first.turboObserver != null) {
            turboCombustionGain = (float) first.turboObserver.lastCombustionGain();
            if (turboTorqueEnabled && first.turboObserver.active()) turboTorqueType = "ON";
        }
        rpm = (float) (first.engine.angularVelocity * 30 / Math.PI);
        maxRpm = (float) first.parameters.maxRPM();
        actualThrottle = (float) first.engine.actualThrottle;
        combustionTorque = (float) first.engine.combustionTorque;
        clutchTorque = first.transmittedTorque;
        activeRatio = (float) first.totalRatio();
        running = first.engine.running;
        limiting = first.engine.limiterActive;
        limiterCutFraction = (float) first.engine.limiterCutFraction;
        limiterType = first.parameters.limiterMode().name();
        gearName = first.dct != null && first.dct.externalControl() ? "EXT"
                : first.shiftPolicyApplied ? first.shiftController.displayedGear() : first.gearbox.label();
        turboActive = first.turboObserver != null && first.turboObserver.active();
        turboAngularVelocity = first.turboObserver == null ? 0 : (float) first.turboObserver.omega();
        turboPressureTargetPSI = first.turboObserver == null ? 0 : (float) first.turboObserver.pressureTargetPSI();
        turboPressurePSI = first.turboObserver == null ? 0 : (float) first.turboObserver.pressurePSI();
        turboSignedCurvePSI = first.turboObserver == null ? 0 : (float) first.turboObserver.signedCurvePSI();
        turboObservation = first.turboObservationDiagnostic();
    }
}
