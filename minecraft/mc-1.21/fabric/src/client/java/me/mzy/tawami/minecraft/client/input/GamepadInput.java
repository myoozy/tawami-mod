package me.mzy.tawami.minecraft.client.input;

import me.mzy.tawami.assets.config.TawamiConfig.Gamepad;
import me.mzy.tawami.minecraft.Tawami;
import net.fabricmc.api.EnvType;
import net.fabricmc.api.Environment;
import org.lwjgl.glfw.GLFW;
import org.lwjgl.glfw.GLFWGamepadState;

import java.nio.ByteBuffer;
import java.nio.FloatBuffer;
import java.util.Locale;

/**
 * Polls the first connected controller for Tawami vehicle controls.
 * Uses GLFW's standard gamepad mapping (Xbox layout) when available, and falls back to a raw
 * PlayStation 4 / DualShock 4 DirectInput mapping when GLFW reports the device only as a joystick.
 * Keyboard/mouse input remains active and is combined with gamepad input.
 */
@Environment(EnvType.CLIENT)
public final class GamepadInput {
    private final GLFWGamepadState state = GLFWGamepadState.create();
    private int rawJoystickId = -1;
    private int loggedJoystickId = -2;
    private float leftTriggerBaseline = Float.NaN;
    private float rightTriggerBaseline = Float.NaN;
    public boolean available;
    public boolean rawPs4;
    public float steering;
    public float throttle;
    public float brake;
    public float clutch;
    public boolean starter;
    public boolean shiftUp;
    public boolean shiftDown;
    public boolean shiftMode;
    public boolean autoClutch;
    public boolean rangeBox;
    public boolean reset;
    public boolean exit;
    public boolean headlight;
    public boolean leftIndicator;
    public boolean rightIndicator;
    public boolean hazard;
    public boolean fog;

    public void poll(Gamepad config) {
        available = false;
        rawPs4 = false;
        steering = 0.0f;
        throttle = 0.0f;
        brake = 0.0f;
        clutch = 0.0f;
        starter = false;
        shiftUp = false;
        shiftDown = false;
        shiftMode = false;
        autoClutch = false;
        rangeBox = false;
        reset = false;
        exit = false;
        headlight = false;
        leftIndicator = false;
        rightIndicator = false;
        hazard = false;
        fog = false;
        if (config == null || Boolean.FALSE.equals(config.enabled)) {
            return;
        }

        int standardJoystick = -1;
        for (int id = 0; id <= GLFW.GLFW_JOYSTICK_LAST; id++) {
            if (GLFW.glfwJoystickPresent(id) && GLFW.glfwJoystickIsGamepad(id)) {
                standardJoystick = id;
                break;
            }
        }

        if (standardJoystick >= 0 && GLFW.glfwGetGamepadState(standardJoystick, state)) {
            rawJoystickId = -1;
            leftTriggerBaseline = Float.NaN;
            rightTriggerBaseline = Float.NaN;
            available = true;
            if (loggedJoystickId != standardJoystick) {
                loggedJoystickId = standardJoystick;
                Tawami.LOGGER.info("Tawami gamepad: standard mapping for '{}' (id={})",
                        GLFW.glfwGetGamepadName(standardJoystick), standardJoystick);
            }

            double steerDeadzone = clamp01(config.steeringDeadzone == null ? 0.15 : config.steeringDeadzone, 0.0, 0.95);
            double triggerDeadzone = clamp01(config.triggerDeadzone == null ? 0.05 : config.triggerDeadzone, 0.0, 0.95);
            steering = applyDeadzone(standardAxis(state, config.steeringAxis, false), (float) steerDeadzone);
            throttle = applyDeadzone(standardAxis(state, config.throttleAxis, true), (float) triggerDeadzone);
            brake = applyDeadzone(standardAxis(state, config.brakeAxis, true), (float) triggerDeadzone);
            clutch = standardButton(state, config.clutchButton) ? 1.0f : 0.0f;
            starter = standardButton(state, config.starter);
            shiftUp = standardButton(state, config.shiftUp);
            shiftDown = standardButton(state, config.shiftDown);
            shiftMode = standardButton(state, config.shiftModeToggle);
            autoClutch = standardButton(state, config.autoClutchToggle);
            rangeBox = standardButton(state, config.rangeBoxToggle);
            reset = standardButton(state, config.resetVehicle);
            exit = standardButton(state, config.exitVehicle);
            headlight = standardButton(state, config.headlightToggle);
            leftIndicator = standardButton(state, config.leftIndicator);
            rightIndicator = standardButton(state, config.rightIndicator);
            hazard = standardButton(state, config.hazardToggle);
            fog = standardButton(state, config.fogToggle);
            return;
        }

        pollRawPlayStation(config);
    }

    private void pollRawPlayStation(Gamepad config) {
        int found = -1;
        for (int id = 0; id <= GLFW.GLFW_JOYSTICK_LAST; id++) {
            if (!GLFW.glfwJoystickPresent(id) || GLFW.glfwJoystickIsGamepad(id)) {
                continue;
            }
            String name = GLFW.glfwGetJoystickName(id);
            if (name != null && isPlayStationName(name)) {
                found = id;
                break;
            }
        }

        if (found < 0) {
            rawJoystickId = -1;
            return;
        }

        FloatBuffer axes = GLFW.glfwGetJoystickAxes(found);
        ByteBuffer buttons = GLFW.glfwGetJoystickButtons(found);
        if (axes == null || buttons == null) {
            rawJoystickId = -1;
            return;
        }

        if (rawJoystickId != found) {
            rawJoystickId = found;
            leftTriggerBaseline = Float.NaN;
            rightTriggerBaseline = Float.NaN;
        }

        available = true;
        rawPs4 = true;
        if (loggedJoystickId != found) {
            loggedJoystickId = found;
            Tawami.LOGGER.info("Tawami gamepad: raw PlayStation mapping for '{}' (id={})",
                    GLFW.glfwGetJoystickName(found), found);
        }

        double steerDeadzone = clamp01(config.steeringDeadzone == null ? 0.15 : config.steeringDeadzone, 0.0, 0.95);
        double triggerDeadzone = clamp01(config.triggerDeadzone == null ? 0.05 : config.triggerDeadzone, 0.0, 0.95);
        float steerRaw = rawAxis(axes, config.steeringAxis, false);
        float throttleRaw = rawAxis(axes, config.throttleAxis, false);
        float brakeRaw = rawAxis(axes, config.brakeAxis, false);
        if (isTriggerAxis(config.throttleAxis)) {
            rightTriggerBaseline = calibrateBaseline(rightTriggerBaseline, throttleRaw);
            throttleRaw = normalizeTrigger(throttleRaw, rightTriggerBaseline);
        }
        if (isTriggerAxis(config.brakeAxis)) {
            leftTriggerBaseline = calibrateBaseline(leftTriggerBaseline, brakeRaw);
            brakeRaw = normalizeTrigger(brakeRaw, leftTriggerBaseline);
        }

        steering = applyDeadzone(steerRaw, (float) steerDeadzone);
        throttle = applyDeadzone(Math.max(0.0f, throttleRaw), (float) triggerDeadzone);
        brake = applyDeadzone(Math.max(0.0f, brakeRaw), (float) triggerDeadzone);
        clutch = rawButton(buttons, canonicalButtonName(config.clutchButton)) ? 1.0f : 0.0f;
        starter = rawButton(buttons, canonicalButtonName(config.starter));
        shiftUp = rawButton(buttons, canonicalButtonName(config.shiftUp));
        shiftDown = rawButton(buttons, canonicalButtonName(config.shiftDown));
        shiftMode = rawButton(buttons, canonicalButtonName(config.shiftModeToggle));
        autoClutch = rawButton(buttons, canonicalButtonName(config.autoClutchToggle));
        rangeBox = rawButton(buttons, canonicalButtonName(config.rangeBoxToggle));
        reset = rawButton(buttons, canonicalButtonName(config.resetVehicle));
        exit = rawButton(buttons, canonicalButtonName(config.exitVehicle));
        headlight = rawButton(buttons, canonicalButtonName(config.headlightToggle));
        leftIndicator = rawButton(buttons, canonicalButtonName(config.leftIndicator));
        rightIndicator = rawButton(buttons, canonicalButtonName(config.rightIndicator));
        hazard = rawButton(buttons, canonicalButtonName(config.hazardToggle));
        fog = rawButton(buttons, canonicalButtonName(config.fogToggle));
    }

    private static boolean isPlayStationName(String rawName) {
        String name = rawName.toLowerCase(Locale.ROOT);
        return name.contains("ps4")
                || name.contains("ps5")
                || name.contains("dualshock")
                || name.contains("dualsense")
                || name.contains("wireless controller")
                || name.contains("playstation")
                || name.contains("sony");
    }

    private static float calibrateBaseline(float baseline, float raw) {
        if (!Float.isFinite(raw)) {
            return Float.NaN;
        }
        return Float.isFinite(baseline) ? Math.min(baseline, raw) : raw;
    }

    private static float normalizeTrigger(float raw, float baseline) {
        if (!Float.isFinite(raw)) {
            return 0.0f;
        }
        float base = Float.isFinite(baseline) ? Math.min(baseline, raw) : -1.0f;
        float span = Math.max(1.0e-4f, 1.0f - base);
        return Math.max(0.0f, Math.min(1.0f, (raw - base) / span));
    }

    private static boolean isTriggerAxis(String name) {
        if (name == null) {
            return false;
        }
        String key = name.trim().toLowerCase(Locale.ROOT);
        return key.equals("left_trigger") || key.equals("right_trigger") || key.equals("lt") || key.equals("rt");
    }

    /** Canonical button names understood by both the standard and raw PlayStation mapping. */
    private static String canonicalButtonName(String name) {
        if (name == null) {
            return "";
        }
        String key = name.trim().toLowerCase(Locale.ROOT);
        switch (key) {
            case "select":
                return "back";
            case "left_thumb":
                return "ls";
            case "right_thumb":
                return "rs";
            case "left_bumper":
                return "lb";
            case "right_bumper":
                return "rb";
            default:
                return key;
        }
    }

    private static boolean rawButton(ByteBuffer buttons, String name) {
        int index;
        switch (name) {
            case "x":
            case "square":
                index = 0;
                break;
            case "a":
            case "cross":
                index = 1;
                break;
            case "b":
            case "circle":
                index = 2;
                break;
            case "y":
            case "triangle":
                index = 3;
                break;
            case "lb":
            case "l1":
                index = 4;
                break;
            case "rb":
            case "r1":
                index = 5;
                break;
            case "lt":
            case "l2":
                index = 6;
                break;
            case "rt":
            case "r2":
                index = 7;
                break;
            case "back":
            case "share":
                index = 8;
                break;
            case "start":
            case "options":
                index = 9;
                break;
            case "ls":
            case "l3":
                index = 10;
                break;
            case "rs":
            case "r3":
                index = 11;
                break;
            case "guide":
            case "ps":
                index = 12;
                break;
            case "dpad_up":
                index = 13;
                break;
            case "dpad_right":
                index = 14;
                break;
            case "dpad_down":
                index = 15;
                break;
            case "dpad_left":
                index = 16;
                break;
            default:
                return false;
        }
        return index < buttons.limit() && buttons.get(index) != 0;
    }

    private static float rawAxis(FloatBuffer axes, String name, boolean normalizeTrigger) {
        if (name == null || name.isBlank()) {
            return 0.0f;
        }
        int index;
        switch (name.trim().toLowerCase(Locale.ROOT)) {
            case "left_x":
                index = 0;
                break;
            case "left_y":
                index = 1;
                break;
            case "right_x":
                index = 2;
                break;
            case "right_y":
                index = 3;
                break;
            case "left_trigger":
            case "lt":
                index = 4;
                break;
            case "right_trigger":
            case "rt":
                index = 5;
                break;
            default:
                return 0.0f;
        }
        if (index >= axes.limit()) {
            return 0.0f;
        }
        float value = axes.get(index);
        return Float.isFinite(value) ? Math.max(-1.0f, Math.min(1.0f, value)) : 0.0f;
    }

    private static float standardAxis(GLFWGamepadState state, String name, boolean normalizeTrigger) {
        if (name == null || name.isBlank()) {
            return 0.0f;
        }
        int code;
        switch (name.trim().toLowerCase(Locale.ROOT)) {
            case "left_x":
                code = GLFW.GLFW_GAMEPAD_AXIS_LEFT_X;
                break;
            case "left_y":
                code = GLFW.GLFW_GAMEPAD_AXIS_LEFT_Y;
                break;
            case "right_x":
                code = GLFW.GLFW_GAMEPAD_AXIS_RIGHT_X;
                break;
            case "right_y":
                code = GLFW.GLFW_GAMEPAD_AXIS_RIGHT_Y;
                break;
            case "left_trigger":
            case "lt":
                code = GLFW.GLFW_GAMEPAD_AXIS_LEFT_TRIGGER;
                break;
            case "right_trigger":
            case "rt":
                code = GLFW.GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER;
                break;
            default:
                return 0.0f;
        }
        float raw = state.axes(code);
        if (!Float.isFinite(raw)) {
            return 0.0f;
        }
        if (normalizeTrigger && (code == GLFW.GLFW_GAMEPAD_AXIS_LEFT_TRIGGER
                || code == GLFW.GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER)) {
            raw = (raw + 1.0f) * 0.5f;
        }
        return Math.max(-1.0f, Math.min(1.0f, raw));
    }

    private static boolean standardButton(GLFWGamepadState state, String name) {
        if (name == null || name.isBlank()) {
            return false;
        }
        int code;
        switch (name.trim().toLowerCase(Locale.ROOT)) {
            case "a":
            case "cross":
                code = GLFW.GLFW_GAMEPAD_BUTTON_A;
                break;
            case "b":
            case "circle":
                code = GLFW.GLFW_GAMEPAD_BUTTON_B;
                break;
            case "x":
            case "square":
                code = GLFW.GLFW_GAMEPAD_BUTTON_X;
                break;
            case "y":
            case "triangle":
                code = GLFW.GLFW_GAMEPAD_BUTTON_Y;
                break;
            case "back":
            case "select":
            case "share":
                code = GLFW.GLFW_GAMEPAD_BUTTON_BACK;
                break;
            case "guide":
                code = GLFW.GLFW_GAMEPAD_BUTTON_GUIDE;
                break;
            case "start":
            case "options":
                code = GLFW.GLFW_GAMEPAD_BUTTON_START;
                break;
            case "ls":
            case "left_thumb":
            case "l3":
                code = GLFW.GLFW_GAMEPAD_BUTTON_LEFT_THUMB;
                break;
            case "rs":
            case "right_thumb":
            case "r3":
                code = GLFW.GLFW_GAMEPAD_BUTTON_RIGHT_THUMB;
                break;
            case "lb":
            case "left_bumper":
            case "l1":
                code = GLFW.GLFW_GAMEPAD_BUTTON_LEFT_BUMPER;
                break;
            case "rb":
            case "right_bumper":
            case "r1":
                code = GLFW.GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER;
                break;
            case "dpad_up":
                code = GLFW.GLFW_GAMEPAD_BUTTON_DPAD_UP;
                break;
            case "dpad_right":
                code = GLFW.GLFW_GAMEPAD_BUTTON_DPAD_RIGHT;
                break;
            case "dpad_down":
                code = GLFW.GLFW_GAMEPAD_BUTTON_DPAD_DOWN;
                break;
            case "dpad_left":
                code = GLFW.GLFW_GAMEPAD_BUTTON_DPAD_LEFT;
                break;
            default:
                return false;
        }
        return state.buttons(code) == GLFW.GLFW_PRESS;
    }

    private static float applyDeadzone(float value, float deadzone) {
        float magnitude = Math.abs(value);
        if (magnitude <= deadzone) {
            return 0.0f;
        }
        float scaled = (magnitude - deadzone) / Math.max(1.0e-4f, 1.0f - deadzone);
        return Math.copySign(Math.min(1.0f, scaled), value);
    }

    private static double clamp01(Double value, double min, double max) {
        double v = value == null || !Double.isFinite(value) ? min : value;
        return Math.max(min, Math.min(max, v));
    }
}
