package me.mzy.tawami.minecraft.client.hud;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.lights.VehicleLighting;
import net.fabricmc.fabric.api.client.rendering.v1.HudRenderCallback;
import net.minecraft.client.MinecraftClient;
import net.minecraft.text.Text;

import java.util.Locale;

/** Minimal powertrain HUD for the Tawami vehicle the local player is riding. */
public final class ClientVehicleHudRenderer {
    private record HudState(int vehicleId, float engineRpm, String gear, String shiftMode,
                            float turboPressurePsi, float superchargerPressurePsi,
                            String lightsText, boolean electric, float batterySoc,
                            float batteryChargeKWh, float batteryCapacityKWh) {}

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
        boolean electric = vehicle.powertrain.isElectricDrive();
        state = new HudState(vehicleId,
                vehicle.powertrain.debugEngineRPM(),
                vehicle.powertrain.debugCurrentGearName(),
                vehicle.powertrain.drivingShiftDisplay(),
                vehicle.powertrain.debugTurboPressurePSI(),
                vehicle.powertrain.debugSuperchargerPressurePSI(),
                lightsText(vehicle.lighting),
                electric,
                electric ? vehicle.powertrain.debugBatterySOC() : Float.NaN,
                electric ? vehicle.powertrain.debugBatteryChargeKWh() : Float.NaN,
                electric ? vehicle.powertrain.debugBatteryCapacityKWh() : Float.NaN);
    }

    private static String lightsText(VehicleLighting lighting) {
        StringBuilder text = new StringBuilder();
        switch (lighting.headlightMode()) {
            case VehicleLighting.HEADLIGHTS_LOW:
                text.append("LOW");
                break;
            case VehicleLighting.HEADLIGHTS_HIGH:
                text.append("HIGH");
                break;
            default:
                text.append("OFF");
        }
        switch (lighting.indicator()) {
            case VehicleLighting.INDICATOR_LEFT:
                text.append(" + L*");
                break;
            case VehicleLighting.INDICATOR_RIGHT:
                text.append(" + R*");
                break;
            case VehicleLighting.INDICATOR_HAZARD:
                text.append(" + HAZ*");
                break;
            default:
                break;
        }
        if (lighting.isBrakeLightsOn()) {
            text.append(" + BRAKE");
        }
        if (lighting.isReverseLightOn()) {
            text.append(" + REV");
        }
        if (lighting.isFogOn()) {
            text.append(" + FOG");
        }
        return text.toString();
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

            if (snapshot.electric()) {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format(Locale.ROOT, "Motor RPM: %.0f", snapshot.engineRpm())), 10, 20, 0xFFFFFF);
            } else {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Engine RPM: %.0f", snapshot.engineRpm())), 10, 20, 0xFFFFFF);
            }
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal("Gear: " + snapshot.gear() + (snapshot.shiftMode().isEmpty() ? "" : "  " + snapshot.shiftMode())), 10, 30, 0xFFFFFF);
            if (snapshot.electric()) {
                int batteryPercent = Float.isFinite(snapshot.batterySoc())
                        ? (int) Math.round(Math.max(0f, Math.min(1f, snapshot.batterySoc())) * 100.0f) : 0;
                String battery = Float.isFinite(snapshot.batteryChargeKWh()) && Float.isFinite(snapshot.batteryCapacityKWh())
                        ? String.format(Locale.ROOT, "Battery: %d%% (%.1f / %.1f kWh)", batteryPercent,
                                snapshot.batteryChargeKWh(), snapshot.batteryCapacityKWh())
                        : String.format(Locale.ROOT, "Battery: %d%%", batteryPercent);
                drawContext.drawTextWithShadow(client.textRenderer, Text.literal(battery), 10, 40, 0xFFFFFF);
                int barX = 10;
                int barY = 52;
                int barWidth = 100;
                int barHeight = 5;
                drawContext.fill(barX, barY, barX + barWidth, barY + barHeight, 0x66000000);
                int filled = Math.round(barWidth * (batteryPercent / 100.0f));
                int barColor = batteryPercent < 15 ? 0xFFE53935 : 0xFF4CAF50;
                drawContext.fill(barX, barY, barX + filled, barY + barHeight, barColor);
            } else {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Turbo pressure proxy: %.2f PSI", snapshot.turboPressurePsi())), 10, 40, 0xFFFFFF);
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Supercharger pressure proxy: %.2f PSI", snapshot.superchargerPressurePsi())), 10, 50, 0xFFFFFF);
            }
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal("Lights: " + snapshot.lightsText()), 10, snapshot.electric() ? 62 : 60, 0xFFFFFF);
        });
    }
}
