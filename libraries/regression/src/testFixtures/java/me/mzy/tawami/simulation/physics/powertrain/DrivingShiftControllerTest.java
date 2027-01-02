// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.powertrain.DrivingShiftController.Kind;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class DrivingShiftControllerTest {
    @Test void launchReleasesUnderLoadAndRecoversEvenWithFastWheels() {
        var c = controller(Kind.MANUAL, Map.of());
        gears.select(2);
        step(c, .3, -1, 0, .6f, 0, 1700, 0, 0, 0, 0);
        assertEquals(0, c.pedal);
        step(c, .04, -1, 0, .6f, 0, 760, 500, 5, 0, 0);
        assertEquals(1, c.pedal);
        step(c, .3, -1, 0, .6f, 0, 850, 0, 0, 0, 0);
        assertEquals(1, c.pedal);
        step(c, .05, -1, 0, .6f, 0, 1700, 0, 0, 0, 0);
        assertEquals(.75, c.pedal, .001);
    }

    @Test void authoredPointsUseCurrentForwardGearAndThrottle() {
        var c = controller(Kind.AT, Map.of("lowShiftUpRPM", List.of(0, 0, 2700, 3900),
                "highShiftUpRPM", 4800, "lowShiftDownRPM", List.of(0, 0, 0, 1100),
                "highShiftDownRPM", 2600, "transmissionGearChangeDelay", 0));
        gears.select(2);
        drive(c, .5, .1f, 0, 8.5);
        assertEquals(3, gears.index());
        drive(c, .5, .1f, 0, 14);
        assertEquals(3, gears.index());
        drive(c, .5, 0, 0, 5);
        assertEquals(3, gears.index());
        drive(c, .5, 1, 0, 10);
        assertEquals(2, gears.index());
        drive(c, .5, 1, 0, 13.5);
        assertEquals(3, gears.index());
        drive(c, .5, 0, 0, 4);
        assertEquals(2, gears.index());
    }

    private final ManualGearboxSolver gears = new ManualGearboxSolver(new double[]{-3, 0, 3, 2, 1.2});

    @Test void sportUpshiftUsesThrottleAndCoastingCanStillDownshift() {
        var controller = controller(Kind.AT, Map.of("transmissionGearChangeDelay", 0.0));
        assertTrue(controller.defaultsToSport());
        assertTrue(controller(Kind.DCT, Map.of()).defaultsToSport());
        assertFalse(controller(Kind.MANUAL, Map.of()).defaultsToSport());
        gears.select(2);
        // With this driveline, first reaches 90% at 54 km/h.
        drive(controller, .5, 1, 0, 14.99);
        assertEquals(2, gears.index());
        drive(controller, .5, .2f, 0, 14.99);
        assertEquals(3, gears.index());
        drive(controller, .5, 0, 0, 25);
        assertEquals(3, gears.index(), "lifting never requests an upshift");
        drive(controller, .5, 0, 0, 8);
        assertEquals(2, gears.index());
    }

    @Test void brakeTakesPriorityWhenBothPedalsWouldRequestOppositeShifts() {
        var controller = controller(Kind.AT, Map.of("transmissionGearChangeDelay", 0.0));
        gears.select(3);
        // At this speed light throttle wants third and full brake wants first.
        drive(controller, .01, .06f, 1, 15.5);
        assertEquals(3, gears.index(), "braking inhibits the upshift immediately");
        for (int i = 0; i < 10; i++) drive(controller, .02, .06f, 1, 15.5);
        assertEquals(2, gears.index());
        for (int i = 0; i < 10; i++) drive(controller, .05, .06f, 1, 15.5);
        assertEquals(2, gears.index(), "continued overlap does not reverse the downshift");
        for (int i = 0; i < 8; i++) drive(controller, .05, 1, 0, 15.5);
        assertEquals(3, gears.index(), "releasing the brake restores automatic upshifts");
    }

    @Test void pedalNoiseAndSmallChangesAroundTheShiftPointDoNotHunt() {
        var controller = controller(Kind.AT, Map.of("transmissionGearChangeDelay", 0.0));
        gears.select(2);
        for (int i = 0; i < 30; i++) drive(controller, .02, i % 2 == 0 ? .04f : 0, .04f, 14);
        assertEquals(2, gears.index());
        drive(controller, .5, 1, 0, 15.1);
        assertEquals(3, gears.index());
        for (int i = 0; i < 50; i++) {
            drive(controller, .02, i % 2 == 0 ? .98f : 1, i % 2 == 0 ? .04f : 0, i % 2 == 0 ? 14.9 : 15.1);
            assertEquals(3, gears.index());
        }
    }

    private static void drive(DrivingShiftController controller, double dt, float throttle, float brake, double speed) {
        controller.step(dt, 0, true, true, false, 0, 0, throttle, 0, brake,
                true, 4000, 120 * speed, speed, 120, 0, 0);
    }

    @Test void sportWaitsWhenTheTargetWouldOverrevOrTheSpeedBandsAreUnavailable() {
        var controller = controller(Kind.DCT, Map.of());
        gears.select(3);
        controller.step(.5, 0, true, true, false, 0, 0, 0, 0, 0,
                true, 4000, 2000, 8, 120, 0, 0);
        assertEquals(3, gears.index());
        controller.step(.5, 0, true, true, false, 0, 0, 0, 0, 0,
                true, 4000, 1200, 8, Double.NaN, 0, 0);
        assertEquals(3, gears.index());
        controller.step(.5, 0, true, true, false, 0, 0, 0, 0, 0,
                true, 4000, 1200, 8, 120, 0, 0);
        assertEquals(2, gears.index());
    }

    @Test void slidingAndBurnoutHoldDespiteCrossingShiftPointsAndReleaseWithDelay() {
        var controller = controller(Kind.DCT, Map.of());
        gears.select(2);
        step(controller, .5, 0, 0, .6f, 0, 5800, 1950, 25, .35, 0);
        assertTrue(controller.holding());
        assertEquals(2, gears.index());
        step(controller, .25, 0, 0, .6f, 0, 5800, 1950, 24, .05, 0);
        assertEquals(2, gears.index());
        step(controller, .1, 0, 0, .6f, 0, 5800, 1950, 22, .02, 0);
        assertFalse(controller.holding());
        assertEquals(3, gears.index());

        step(controller, .5, 0, 0, .8f, 0, 5500, 1950, 0, Double.NaN, 15);
        assertTrue(controller.holding());
        assertEquals(3, gears.index(), "keep the gear even when road speed requests a downshift");
        step(controller, .01, -1, -1, .2f, 0, 4000, 1400, 0, Double.NaN, 15);
        assertEquals(2, gears.index(), "manual selection still works while the tires spin");
    }

    @Test void pedalCancelsAPendingAutomaticManualShift() {
        var controller = controller(Kind.MANUAL, Map.of());
        gears.select(2);
        step(controller, .5, 1, 0, 0, 0, 1200, 400, 5, 0, 0);
        assertEquals(2, gears.index());
        step(controller, .01, 1, 0, .8f, 0, 5800, 1950, 20, 0, 0);
        step(controller, .2, 1, 0, .8f, 1, 5800, 1950, 20, 0, 0);
        assertEquals(2, gears.index());
        assertEquals(1, controller.pedal);
    }

    @Test void brakingCancelsAnUnfinishedAutomaticManualUpshift() {
        var controller = controller(Kind.MANUAL, Map.of("transmissionGearChangeDelay", 0.0));
        gears.select(2);
        controller.step(.02, 1, true, true, false, 0, 0, 1, 0, 0,
                true, 5000, 1800, 18, 100, 0, 0);
        assertEquals(2, gears.index());
        controller.step(.20, 1, true, true, false, 0, 0, 1, 0, 1,
                true, 5000, 1800, 18, 100, 0, 0);
        assertEquals(2, gears.index());
    }

    @Test void dctAndAtManageTorqueEvenInManualSelectionMode() {
        for (Kind kind : List.of(Kind.DCT, Kind.AT)) {
            var controller = controller(kind, Map.of());
            gears.select(2);
            step(controller, .001, -1, 1, .8f, 0, 4000, 1400, 20, 0, 0);
            assertEquals(3, gears.index());
            if (kind == Kind.AT) {
                step(controller, .10, -1, 0, .8f, 0, 4000, 1400, 20, 0, 0);
            }
            assertTrue(controller.throttle < .8);
            step(controller, .001, -1, -1, 0, 0, 2500, 1400, 20, 0, 0);
            assertEquals(2, gears.index());
            if (kind == Kind.DCT) assertTrue(controller.throttle > 0);
            else assertEquals(0, controller.throttle);
        }
    }

    @Test void manualLiftAndRevMatchingCanBeSwitchedOffIndependentlyOfPedalInput() {
        var controller = controller(Kind.MANUAL, Map.of());
        gears.select(2);
        controller.step(.001, -1, false, false, true, 1, 0, .8f, 1, 0,
                true, 4000, 1400, 20, 100, 0, 0);
        assertEquals(3, gears.index());
        assertTrue(controller.throttle < .8);
        controller.step(.001, -1, false, false, false, 0, 1, 0, 1, 0,
                true, 2500, 1400, 20, 100, 0, 0);
        assertEquals(2, gears.index());
        assertEquals(0, controller.throttle);
    }

    @Test void automaticGearChangeStillBlendsRatiosAndRestoresLockup() {
        var controller = controller(Kind.AT, Map.of("sportGearChangeTime", .30));
        gears.select(2);
        step(controller, .01, 0, 0, 1, 0, 4000, 1800, 18, 0, 0);
        assertEquals(3, gears.index());
        assertEquals(3, controller.ratio(), 1e-8);
        assertEquals("1", controller.displayedGear());
        step(controller, .15, 0, 0, 1, 0, 4000, 1800, 18, 0, 0);
        assertEquals(2.5, controller.ratio(), 1e-8);
        step(controller, .45, 0, 0, 0, 0, 3600, 1800, 18, 0, 0);
        assertEquals(3, gears.index(), "lifting the throttle at unchanged speed keeps the same gear");
        assertEquals(2, controller.ratio(), 1e-8);
        assertEquals("2", controller.displayedGear());
        assertTrue(controller.lockup() > 0);
    }

    @Test void automaticUpshiftsAtRedlineUnderConverterSlipWithoutHuntingAtStandstill() {
        var controller = controller(Kind.AT, Map.of("highShiftUpRPM", 5600, "highShiftDownRPM", 2600));
        gears.select(2);
        // At standstill (speed = 0), converter stall near redline must not prematurely upshift into 2nd.
        step(controller, .20, 0, 0, 1, 0, 5850, 0, 0, 0, 0);
        assertEquals(2, gears.index());
        // With wheelspin hold active, redline must still hold the gear.
        step(controller, .20, 0, 0, 1, 0, 5850, 1500, 15, 0, 6);
        assertEquals(2, gears.index());
        // Once rolling above 2nd gear's downshift threshold without slip hold, redline engine RPM upshifts even
        // while ground-speed turbine RPM (15 * 100 * 3 = 4500) is still below highShiftUpRPM (5600).
        controller.reset();
        gears.select(2);
        step(controller, .20, 0, 0, 1, 0, 5850, 1500, 15, 0, 0);
        assertEquals(3, gears.index());
    }

    private DrivingShiftController controller(Kind kind, Map<String, Object> authored) {
        return new DrivingShiftController(kind, gears, 800, 6000, authored, Map.of());
    }

    private static void step(DrivingShiftController controller, double dt, double mode, int shifts,
                             float throttle, float pedal, double rpm, double outputRpm,
                             double speed, double angle, double spin) {
        controller.step(dt, mode, true, true, false, Math.max(0, shifts), Math.max(0, -shifts),
                throttle, pedal, 0, true, rpm, outputRpm, speed, 100, angle, spin);
    }
}
