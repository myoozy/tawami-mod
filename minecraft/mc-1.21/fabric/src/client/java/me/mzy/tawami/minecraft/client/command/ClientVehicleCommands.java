package me.mzy.tawami.minecraft.client.command;

import com.mojang.brigadier.arguments.BoolArgumentType;
import com.mojang.brigadier.arguments.StringArgumentType;
import com.mojang.brigadier.builder.LiteralArgumentBuilder;
import com.mojang.brigadier.context.CommandContext;
import com.mojang.brigadier.suggestion.Suggestions;
import com.mojang.brigadier.suggestion.SuggestionsBuilder;
import me.mzy.tawami.assets.material.VehiclePaintColor;
import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import net.minecraft.client.MinecraftClient;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.minecraft.client.render.LatchDebugRenderer;
import me.mzy.tawami.minecraft.client.render.LowBeamDecal;
import me.mzy.tawami.minecraft.network.VehicleSpawnPayload;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandManager;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandRegistrationCallback;
import net.fabricmc.fabric.api.client.command.v2.FabricClientCommandSource;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.command.CommandSource;
import net.minecraft.text.Text;

import java.util.List;
import java.util.Locale;
import java.util.concurrent.CompletableFuture;

/** Client-local vehicle command so suggestions can use this client's asset roots. */
public final class ClientVehicleCommands {
    private ClientVehicleCommands() {
    }

    public static void register(VehicleCatalog catalog) {
        ClientCommandRegistrationCallback.EVENT.register((dispatcher, registryAccess) -> {
            var colorArgument = ClientCommandManager.argument("color", StringArgumentType.string())
                    .suggests((context, builder) -> suggestNames(
                            VehiclePaintColor.colorNames(), builder))
                    .executes(context -> requestSpawn(
                            context,
                            StringArgumentType.getString(context, "pcFile"),
                            StringArgumentType.getString(context, "color")));
            var pcArgument = ClientCommandManager.argument("pcFile", StringArgumentType.string())
                    .suggests((context, builder) -> suggestNames(
                            catalog.pcFiles(StringArgumentType.getString(context, "name")), builder))
                    .executes(context -> requestSpawn(
                            context, StringArgumentType.getString(context, "pcFile"), ""))
                    .then(colorArgument);
            var nameArgument = ClientCommandManager.argument("name", StringArgumentType.string())
                    .suggests((context, builder) ->
                            suggestNames(catalog.vehicleNames(), builder))
                    .executes(context -> {
                        String vehicleName = StringArgumentType.getString(context, "name");
                        String defaultPc = catalog.defaultPc(vehicleName);
                        return requestSpawn(context, defaultPc != null ? defaultPc : "", "");
                    })
                    .then(pcArgument);
            dispatcher.register(ClientCommandManager.literal("spawnvehicle").then(nameArgument));
            dispatcher.register(ClientCommandManager.literal("tawami")
                    .then(ClientCommandManager.literal("transmission")
                            .then(ClientCommandManager.literal("sport").executes(context ->
                                    setTransmission(context, ElectricSignals.SHIFT_MODE, true, "Sport mode")))
                            .then(ClientCommandManager.literal("manual").executes(context ->
                                    setTransmission(context, ElectricSignals.SHIFT_MODE, false, "Manual mode")))
                            .then(transmissionAssist("clutch", ElectricSignals.AUTO_CLUTCH))
                            .then(transmissionAssist("rev-match", ElectricSignals.AUTO_REV_MATCH))
                            .then(transmissionAssist("upshift-lift", ElectricSignals.AUTO_UPSHIFT_LIFT)))
                    .then(ClientCommandManager.literal("debug")
                            .then(ClientCommandManager.literal("beams")
                                    .then(ClientCommandManager.literal("on").executes(context -> setBeamDebug(context, true)))
                                    .then(ClientCommandManager.literal("off").executes(context -> setBeamDebug(context, false))))
                            .then(ClientCommandManager.literal("handles")
                                    .then(ClientCommandManager.literal("on").executes(context -> setHandleDebug(context, true)))
                                    .then(ClientCommandManager.literal("off").executes(context -> setHandleDebug(context, false))))
                            .then(ClientCommandManager.literal("lowbeam")
                                    .then(ClientCommandManager.literal("eyes").executes(context ->
                                            setLowBeamMode(context, LowBeamDecal.BlendMode.EYES)))
                                    .then(ClientCommandManager.literal("shadow").executes(context ->
                                            setLowBeamMode(context, LowBeamDecal.BlendMode.SHADOW)))
                                    .then(ClientCommandManager.literal("occlusion")
                                            .then(ClientCommandManager.literal("on").executes(context ->
                                                    setLowBeamOcclusion(context, true)))
                                            .then(ClientCommandManager.literal("off").executes(context ->
                                                    setLowBeamOcclusion(context, false))))
                                    .then(ClientCommandManager.literal("subdiv")
                                            .then(ClientCommandManager.literal("off").executes(context ->
                                                    setLowBeamSubdiv(context, 0)))
                                            .then(ClientCommandManager.literal("1").executes(context ->
                                                    setLowBeamSubdiv(context, 1)))
                                            .then(ClientCommandManager.literal("2").executes(context ->
                                                    setLowBeamSubdiv(context, 2)))
                                            .then(ClientCommandManager.literal("on").executes(context ->
                                                    setLowBeamSubdiv(context, 2)))))));
        });
    }

    private static CompletableFuture<Suggestions> suggestNames(List<String> names, SuggestionsBuilder builder) {
        String prefix = builder.getRemainingLowerCase();
        if (prefix.startsWith("\"") || prefix.startsWith("'")) {
            prefix = prefix.substring(1);
        }
        for (String name : names) {
            if (CommandSource.shouldSuggest(prefix, name.toLowerCase(Locale.ROOT))) {
                builder.suggest(StringArgumentType.escapeIfRequired(name));
            }
        }
        return builder.buildFuture();
    }

    private static LiteralArgumentBuilder<FabricClientCommandSource> transmissionAssist(String name, String signal) {
        return ClientCommandManager.literal(name)
                .then(ClientCommandManager.argument("enabled", BoolArgumentType.bool()).executes(context -> {
                    boolean enabled = BoolArgumentType.getBool(context, "enabled");
                    return setTransmission(context, signal, enabled, name + (enabled ? " enabled" : " disabled"));
                }));
    }

    private static int setTransmission(CommandContext<FabricClientCommandSource> context, String signal,
                                       boolean enabled, String feedback) {
        var vehicle = VehicleInputHandler.findControlledVehicle(MinecraftClient.getInstance());
        if (vehicle == null) {
            context.getSource().sendError(Text.literal("Enter a Tawami vehicle first"));
            return 0;
        }
        VehicleInputHandler.setShiftPreference(vehicle.electrics, signal, enabled);
        context.getSource().sendFeedback(Text.literal(feedback));
        return 1;
    }

    private static int setBeamDebug(CommandContext<FabricClientCommandSource> context, boolean enabled) {
        BeamDebugRenderer.setEnabled(enabled);
        context.getSource().sendFeedback(Text.literal("Tawami beam wireframe " + (enabled ? "enabled" : "disabled")));
        return 1;
    }

    private static int setHandleDebug(CommandContext<FabricClientCommandSource> context, boolean enabled) {
        LatchDebugRenderer.setEnabled(enabled);
        context.getSource().sendFeedback(Text.literal(enabled
                ? "Door handle hitboxes shown. Aim at a green outline to use the handle."
                : "Door handle hitboxes hidden."));
        return 1;
    }

    private static int setLowBeamMode(CommandContext<FabricClientCommandSource> context, LowBeamDecal.BlendMode mode) {
        LowBeamDecal.setBlendMode(mode);
        context.getSource().sendFeedback(Text.literal("Tawami low beam layer: " + mode.name().toLowerCase(Locale.ROOT)));
        return 1;
    }

    private static int setLowBeamOcclusion(CommandContext<FabricClientCommandSource> context, boolean enabled) {
        LowBeamDecal.setOcclusionEnabled(enabled);
        context.getSource().sendFeedback(Text.literal("Tawami low beam occlusion " + (enabled ? "enabled" : "disabled")));
        return 1;
    }

    private static int setLowBeamSubdiv(CommandContext<FabricClientCommandSource> context, int depth) {
        LowBeamDecal.setBoundarySubdivDepth(depth);
        context.getSource().sendFeedback(Text.literal("Tawami low beam boundary subdivision depth: " + depth));
        return 1;
    }
    private static int requestSpawn(CommandContext<FabricClientCommandSource> context, String pcFile, String color) {
        if (!ClientPlayNetworking.canSend(VehicleSpawnPayload.ID)) {
            context.getSource().sendError(Text.literal("The server does not support Tawami vehicle spawning"));
            return 0;
        }
        String canonicalColor = VehiclePaintColor.canonical(color);
        if (canonicalColor == null) {
            context.getSource().sendError(Text.literal("Invalid paint color '" + color
                    + "'. Use a color name or #RRGGBB."));
            return 0;
        }
        String vehicleName = StringArgumentType.getString(context, "name");
        ClientPlayNetworking.send(new VehicleSpawnPayload(vehicleName, pcFile, canonicalColor));
        return 1;
    }
}
