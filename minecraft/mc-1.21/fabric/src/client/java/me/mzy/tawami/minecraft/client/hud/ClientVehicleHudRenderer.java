package me.mzy.tawami.minecraft.client.hud;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import net.fabricmc.fabric.api.client.rendering.v1.HudRenderCallback;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.text.Text;

/**
 * Minimal vehicle HUD replacing the vanilla experience bar with a symmetrical
 * inward-converging RPM shift-light strip, a bracketed gear indicator above,
 * and wheel-speed km/h inside the center cutout.
 */
public final class ClientVehicleHudRenderer {
    private static final int BAR_WIDTH = 182;
    private static final int BAR_HEIGHT = 5;
    private static final int CENTER_GAP = 28;
    private static final int WING_WIDTH = (BAR_WIDTH - CENTER_GAP) / 2;
    private static final int SEGMENTS_PER_WING = 15;
    private static final int SEGMENT_STEP = 5;
    private static final int SEGMENT_LIT_WIDTH = 4;

    private static final int BORDER_COLOR = 0xFF1A1A1A;
    private static final int TRACK_COLOR = 0xCC1E1E1E;
    private static final int SEGMENT_OFF_COLOR = 0xFF2B2B2B;
    private static final int BEZEL_FILL_COLOR = 0xDD101010;
    private static final int BEZEL_BORDER_COLOR = 0xFF3A3A3A;
    private static final int GREEN_COLOR = 0xFF72D946;
    private static final int AMBER_COLOR = 0xFFF2C94C;
    private static final int RED_COLOR = 0xFFE03E36;
    private static final int RED_FLASH_COLOR = 0xFFFF7A70;
    private static final int TEXT_WHITE = 0xFFFFFFFF;
    private static final int TEXT_AMBER = 0xFFF2C94C;
    private static final int TEXT_RED = 0xFFFF5555;

    private static final double RPM_SMOOTH_RATE = 18.0;
    private static final float MPS_TO_KMH = 3.6f;

    private record HudState(int vehicleId, float engineRpm, float maxRpm, float wheelSpeedMps,
                            boolean limiting, String gear, String shiftMode, int fallbackCount) {}

    private static volatile HudState state;
    private static double physicsTotalMs;
    private static float smoothedRpmRatio;
    private static int lastSmoothedVehicleId = -1;
    private static long lastFrameNanos;

    private ClientVehicleHudRenderer() {}

    /** True while the local player is riding an active Tawami vehicle. */
    public static boolean isRidingVehicle(MinecraftClient client) {
        HudState snapshot = state;
        return snapshot != null
                && client != null
                && client.player != null
                && client.player.getVehicle() != null
                && client.player.getVehicle().getId() == snapshot.vehicleId();
    }

    /** Called at the client tick barrier, after the previous physics worker has joined. */
    public static void publish(MinecraftClient client, double totalMs) {
        physicsTotalMs = totalMs;
        if (client.player == null || client.player.getVehicle() == null) {
            state = null;
            return;
        }
        int vehicleId = client.player.getVehicle().getId();
        SoftBodyVehicle vehicle = ClientVehicleManager.getVehicle(vehicleId);
        if (vehicle == null) {
            state = null;
            return;
        }
        state = new HudState(vehicleId,
                vehicle.powertrain.debugEngineRPM(),
                vehicle.powertrain.debugMaxRPM(),
                vehicle.powertrain.debugWheelSpeedMps(),
                vehicle.powertrain.debugEngineLimiting(),
                vehicle.powertrain.debugCurrentGearName(),
                vehicle.powertrain.drivingShiftDisplay(),
                vehicle.powertrain.fallbackCount());
    }

    public static void register() {
        HudRenderCallback.EVENT.register((drawContext, tickCounter) -> {
            MinecraftClient client = MinecraftClient.getInstance();
            if (client.options.hudHidden || client.player == null || client.world == null) return;
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal(String.format("Physics total: %.2f ms", physicsTotalMs)), 10, 10, TEXT_WHITE);

            HudState snapshot = state;
            if (snapshot == null
                    || client.player.getVehicle() == null
                    || client.player.getVehicle().getId() != snapshot.vehicleId()) {
                lastSmoothedVehicleId = -1;
                lastFrameNanos = 0L;
                return;
            }

            if (snapshot.fallbackCount() > 0) {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal("Powertrain fallback active (" + snapshot.fallbackCount() + ") - see log"),
                        10, 20, 0xFFAA00);
            }

            float targetRatio = snapshot.maxRpm() > 1.0f
                    ? Math.clamp(snapshot.engineRpm() / snapshot.maxRpm(), 0.0f, 1.0f)
                    : 0.0f;
            float ratio = updateSmoothedRatio(snapshot.vehicleId(), targetRatio);
            boolean flash = (snapshot.limiting() || ratio >= 0.94f)
                    && ((System.currentTimeMillis() / 90L) & 1L) == 0L;

            renderExperienceDashboard(drawContext, client, snapshot, ratio, flash);
        });
    }

    private static float updateSmoothedRatio(int vehicleId, float targetRatio) {
        long now = System.nanoTime();
        if (vehicleId != lastSmoothedVehicleId || lastFrameNanos == 0L) {
            lastSmoothedVehicleId = vehicleId;
            lastFrameNanos = now;
            smoothedRpmRatio = targetRatio;
            return smoothedRpmRatio;
        }
        double dt = Math.clamp((now - lastFrameNanos) * 1.0e-9, 0.0, 0.1);
        lastFrameNanos = now;
        float alpha = (float) (1.0 - Math.exp(-RPM_SMOOTH_RATE * dt));
        smoothedRpmRatio += (targetRatio - smoothedRpmRatio) * alpha;
        return smoothedRpmRatio;
    }

    private static void renderExperienceDashboard(DrawContext ctx, MinecraftClient client,
                                                  HudState snapshot, float rpmRatio, boolean flash) {
        int width = client.getWindow().getScaledWidth();
        int height = client.getWindow().getScaledHeight();
        int centerX = width / 2;
        int barX = centerX - BAR_WIDTH / 2;
        int barY = height - 29;
        int leftWingEnd = centerX - CENTER_GAP / 2;
        int rightWingStart = centerX + CENTER_GAP / 2;

        // Left and right RPM wings framed identically to the vanilla experience bar.
        drawWingFrame(ctx, barX, barY, WING_WIDTH, BAR_HEIGHT);
        drawWingFrame(ctx, rightWingStart, barY, WING_WIDTH, BAR_HEIGHT);

        int litSegments = Math.round(rpmRatio * SEGMENTS_PER_WING);
        for (int i = 0; i < SEGMENTS_PER_WING; i++) {
            float fraction = (i + 1) / (float) SEGMENTS_PER_WING;
            int color = i < litSegments ? segmentColor(fraction, flash) : SEGMENT_OFF_COLOR;

            // Converge inward: index 0 is on the outer edge, index N-1 is next to the speed bezel.
            int leftSegX = barX + 1 + i * SEGMENT_STEP;
            int rightSegX = barX + BAR_WIDTH - 1 - i * SEGMENT_STEP - SEGMENT_LIT_WIDTH;
            ctx.fill(leftSegX, barY + 1, leftSegX + SEGMENT_LIT_WIDTH, barY + BAR_HEIGHT - 1, color);
            ctx.fill(rightSegX, barY + 1, rightSegX + SEGMENT_LIT_WIDTH, barY + BAR_HEIGHT - 1, color);
        }

        // Center speed bezel inside the cutout between both wings.
        ctx.fill(leftWingEnd - 1, barY - 2, rightWingStart + 1, barY + BAR_HEIGHT + 1, BEZEL_BORDER_COLOR);
        ctx.fill(leftWingEnd, barY - 1, rightWingStart, barY + BAR_HEIGHT, BEZEL_FILL_COLOR);
        String speedText = Integer.toString(Math.round(Math.abs(snapshot.wheelSpeedMps()) * MPS_TO_KMH));
        int speedWidth = client.textRenderer.getWidth(speedText);
        ctx.drawTextWithShadow(client.textRenderer, speedText,
                centerX - speedWidth / 2, barY - 1, TEXT_WHITE);

        // Bracketed gear indicator directly above the center cutout (in the hearts/hunger gap).
        String gearLabel = "[" + (snapshot.gear() == null || snapshot.gear().isEmpty() ? "N" : snapshot.gear()) + "]";
        int gearWidth = client.textRenderer.getWidth(gearLabel);
        int gearX = centerX - gearWidth / 2;
        int gearY = barY - 12;
        int gearColor = flash ? TEXT_RED : (rpmRatio >= 0.82f ? TEXT_AMBER : TEXT_WHITE);
        ctx.fill(gearX - 2, gearY - 1, gearX + gearWidth + 2, gearY + 9, BEZEL_FILL_COLOR);
        ctx.drawTextWithShadow(client.textRenderer, gearLabel, gearX, gearY, gearColor);
    }

    private static void drawWingFrame(DrawContext ctx, int x, int y, int width, int height) {
        ctx.fill(x, y, x + width, y + height, BORDER_COLOR);
        ctx.fill(x + 1, y + 1, x + width - 1, y + height - 1, TRACK_COLOR);
    }

    private static int segmentColor(float fraction, boolean flash) {
        if (fraction > 0.82f) {
            return flash ? RED_FLASH_COLOR : RED_COLOR;
        }
        if (fraction > 0.60f) {
            return AMBER_COLOR;
        }
        return GREEN_COLOR;
    }
}
