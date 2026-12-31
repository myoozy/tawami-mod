package me.mzy.tawami.minecraft.client.hud;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import net.fabricmc.fabric.api.client.rendering.v1.HudRenderCallback;
import net.minecraft.client.MinecraftClient;
import net.minecraft.text.Text;

/** Minimal powertrain HUD for the Tawami vehicle the local player is riding. */
public final class ClientVehicleHudRenderer {
    private record HudState(int vehicleId, float engineRpm, String gear, String shiftMode,
                            float turboPressurePsi, boolean superchargerActive,
                            float superchargerPressurePsi, int fallbackCount) {}

    private static volatile HudState state;
    private static double physicsTotalMs;

    private ClientVehicleHudRenderer() {}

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
        boolean superchargerActive = vehicle.powertrain.driveCount() > 0
                && vehicle.powertrain.superchargerActive(0);
        state = new HudState(vehicleId,
                vehicle.powertrain.debugEngineRPM(),
                vehicle.powertrain.debugCurrentGearName(),
                vehicle.powertrain.drivingShiftDisplay(),
                vehicle.powertrain.debugTurboPressurePSI(),
                superchargerActive,
                vehicle.powertrain.debugSuperchargerPressurePSI(),
                vehicle.powertrain.fallbackCount());
    }

    public static void register() {
        HudRenderCallback.EVENT.register((drawContext, tickCounter) -> {
            MinecraftClient client = MinecraftClient.getInstance();
            HudState snapshot = state;
            if (client.options.hudHidden || client.player == null || client.world == null) return;
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal(String.format("Physics total: %.2f ms", physicsTotalMs)), 10, 10, 0xFFFFFF);
            if (snapshot == null
                    || client.player.getVehicle() == null
                    || client.player.getVehicle().getId() != snapshot.vehicleId()) return;

            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal(String.format("Engine RPM: %.0f", snapshot.engineRpm())), 10, 20, 0xFFFFFF);
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal("Gear: " + snapshot.gear() + (snapshot.shiftMode().isEmpty() ? "" : "  " + snapshot.shiftMode())), 10, 30, 0xFFFFFF);
            int y = 40;
            if (Float.isFinite(snapshot.turboPressurePsi())) {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Turbo pressure proxy: %.2f PSI", snapshot.turboPressurePsi())), 10, y, 0xFFFFFF);
                y += 10;
            }
            if (snapshot.superchargerActive()) {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Supercharger pressure proxy: %.2f PSI", snapshot.superchargerPressurePsi())), 10, y, 0xFFFFFF);
                y += 10;
            }
            if (snapshot.fallbackCount() > 0) {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal("Powertrain fallback active (" + snapshot.fallbackCount() + ") - see log"),
                        10, y, 0xFFAA00);
            }
        });
    }
}
