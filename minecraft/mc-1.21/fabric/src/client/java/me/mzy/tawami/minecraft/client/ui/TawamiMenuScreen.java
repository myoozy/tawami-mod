package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.assets.material.VehiclePaintColor;
import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.TawamiClient;
import me.mzy.tawami.minecraft.client.config.TawamiConfigManager;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.minecraft.client.render.LatchDebugRenderer;
import me.mzy.tawami.minecraft.network.VehicleSpawnPayload;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.lights.VehicleLighting;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.gui.screen.Screen;
import net.minecraft.client.gui.widget.ButtonWidget;
import net.minecraft.client.gui.widget.SliderWidget;
import net.minecraft.client.gui.widget.TextFieldWidget;
import net.minecraft.text.Text;

import java.util.List;
import java.util.Locale;
import java.util.function.Consumer;

/**
 * Minecraft-native menu integrating spawning, paint selection, transmission,
 * lights, debug toggles, gamepad settings and live collision softness tuning.
 * Follows the game language (Chinese for zh_* languages, English otherwise).
 * Commands remain available alongside this screen.
 */
public final class TawamiMenuScreen extends Screen {
    private static volatile boolean openRequested;
    private static volatile VehicleCatalog pendingCatalog;

    /** Queues opening after the current chat/command or key screen transition finishes. */
    public static void requestOpen(VehicleCatalog catalog) {
        if (catalog != null) {
            pendingCatalog = catalog;
            openRequested = true;
        }
    }

    /** Client-tick hook that opens a queued menu once no other screen is active. */
    public static void tickPendingOpen(net.minecraft.client.MinecraftClient client) {
        if (!openRequested || client.player == null || client.currentScreen != null) return;
        VehicleCatalog catalog = pendingCatalog;
        if (catalog == null) {
            openRequested = false;
            return;
        }
        openRequested = false;
        pendingCatalog = null;
        client.setScreen(new TawamiMenuScreen(catalog));
        me.mzy.tawami.minecraft.Tawami.LOGGER.info("Opened Tawami menu screen");
    }

    private enum Page {
        SPAWN("Spawn", "生成"),
        VEHICLE("Vehicle", "车辆"),
        LIGHTS("Lights", "灯光"),
        DEBUG("Debug", "调试"),
        SETTINGS("Settings", "设置");

        final String en;
        final String zh;

        Page(String en, String zh) {
            this.en = en;
            this.zh = zh;
        }
    }

    private static final int ROW_HEIGHT = 20;
    private static final int ROW_STEP = 24;
    private static final int TEXT = 0xFFFFFF;
    private static final int MUTED = 0xA0A0A0;
    private static final int OK = 0x66FF88;
    private static final int ERROR = 0xFF6666;

    private final VehicleCatalog catalog;
    private final List<String> colorNames = VehiclePaintColor.colorNames();
    private Page page = Page.SPAWN;
    private int vehicleIndex;
    private int pcIndex;
    private int colorIndex;
    private int latchIndex;
    private String hexInput = "";
    private String status = "";
    private boolean statusError;
    private boolean detailedTimings;
    private boolean chinese;
    private TextFieldWidget hexField;
    private int left;
    private int top;
    private int contentWidth;
    private int contentTop;
    private int statusY;

    public TawamiMenuScreen(VehicleCatalog catalog) {
        super(Text.empty());
        this.catalog = catalog;
        this.detailedTimings = TawamiConfigManager.get().diagnostics.physicsDetailedTimings;
    }

    @Override
    protected void init() {
        chinese = isChineseLanguage();
        int panelHeight = 248;
        contentWidth = Math.min(420, Math.max(220, this.width - 12));
        left = (this.width - contentWidth) / 2;
        top = Math.max(4, (this.height - panelHeight) / 2);
        contentTop = top + 44;
        statusY = Math.min(this.height - 10, top + 232);
        clearChildren();
        hexField = null;
        buildTabs();
        switch (page) {
            case SPAWN -> buildSpawnPage();
            case VEHICLE -> buildVehiclePage();
            case LIGHTS -> buildLightsPage();
            case DEBUG -> buildDebugPage();
            case SETTINGS -> buildSettingsPage();
        }
    }

    private boolean isChineseLanguage() {
        if (client == null || client.options == null || client.options.language == null) return false;
        return client.options.language.toLowerCase(Locale.ROOT).startsWith("zh");
    }

    private String t(String en, String zh) {
        return chinese ? zh : en;
    }

    @Override
    public boolean shouldPause() {
        return false;
    }

    @Override
    public void removed() {
        super.removed();
        TawamiConfigManager.save();
    }

    private void rebuild() {
        init();
    }

    private void buildTabs() {
        Page[] pages = Page.values();
        int tabWidth = contentWidth / pages.length;
        int x = left;
        for (Page tab : pages) {
            int width = tab == pages[pages.length - 1] ? left + contentWidth - x : tabWidth;
            String label = t(tab.en, tab.zh);
            ButtonWidget button = ButtonWidget.builder(Text.literal(tab == page ? "[" + label + "]" : label),
                    ignored -> {
                        page = tab;
                        rebuild();
                    }).dimensions(x, top + 15, width - 1, ROW_HEIGHT).build();
            button.active = tab != page;
            addDrawableChild(button);
            x += tabWidth;
        }
    }

    private void buildSpawnPage() {
        List<String> vehicles = catalog.vehicleNames();
        int y = contentTop;
        int arrow = 22;
        String vehicleName = selectedVehicleName();
        addButton("<", left, y, arrow, ROW_HEIGHT, vehicles.size() > 1,
                () -> cycleVehicle(-1));
        addButton(vehicleName.isEmpty() ? t("No vehicles found", "未找到车辆") : vehicleName,
                left + arrow + 2, y, contentWidth - (arrow + 2) * 2 - 4, ROW_HEIGHT, vehicles.size() > 1,
                () -> cycleVehicle(1));
        addButton(">", left + contentWidth - arrow, y, arrow, ROW_HEIGHT, vehicles.size() > 1,
                () -> cycleVehicle(1));
        y += ROW_STEP;

        List<String> pcs = catalog.pcFiles(vehicleName);
        String pcName = selectedPcFile(pcs);
        String defaultConfig = t("(default config)", "(默认配置)");
        addButton("<", left, y, arrow, ROW_HEIGHT, pcs.size() > 1,
                () -> cyclePc(pcs, -1));
        addButton(pcs.isEmpty() ? defaultConfig : (pcName.isEmpty() ? defaultConfig : pcName),
                left + arrow + 2, y, contentWidth - (arrow + 2) * 2 - 4, ROW_HEIGHT, pcs.size() > 1,
                () -> cyclePc(pcs, 1));
        addButton(">", left + contentWidth - arrow, y, arrow, ROW_HEIGHT, pcs.size() > 1,
                () -> cyclePc(pcs, 1));
        y += ROW_STEP;

        String colorName = selectedColorName();
        addButton("<", left, y, arrow, ROW_HEIGHT, colorNames.size() > 1,
                () -> cycleColor(-1));
        addButton(t("Paint: ", "车漆：") + colorName, left + arrow + 2, y,
                contentWidth - (arrow + 2) * 2 - 4, ROW_HEIGHT, colorNames.size() > 1,
                () -> cycleColor(1));
        addButton(">", left + contentWidth - arrow, y, arrow, ROW_HEIGHT, colorNames.size() > 1,
                () -> cycleColor(1));
        y += ROW_STEP;

        TextFieldWidget field = new TextFieldWidget(textRenderer, left, y, contentWidth - 54, ROW_HEIGHT,
                Text.literal(t("Hex color", "Hex 颜色")));
        field.setMaxLength(12);
        field.setPlaceholder(Text.literal(t("#RRGGBB (optional override)", "#RRGGBB（可选自定义）")));
        field.setText(hexInput);
        field.setChangedListener(value -> hexInput = value);
        hexField = field;
        addDrawableChild(field);
        addButton(t("Clear", "清除"), left + contentWidth - 50, y, 50, ROW_HEIGHT, !hexInput.isEmpty(), () -> {
            hexInput = "";
            if (hexField != null) hexField.setText("");
        });
        y += ROW_STEP;

        addButton(t("Spawn Vehicle", "生成车辆"), left, y, contentWidth, ROW_HEIGHT, !vehicleName.isEmpty(),
                () -> spawnVehicle(vehicleName, pcName));
    }

    private void buildVehiclePage() {
        SoftBodyVehicle vehicle = targetVehicle();
        boolean hasVehicle = vehicle != null;
        int y = contentTop;
        int half = contentWidth / 2 - 2;
        boolean sport = hasVehicle && isSportMode(vehicle);
        addButton((sport ? "• " : "") + t("Sport", "运动"), left, y, half, ROW_HEIGHT, hasVehicle, () -> {
            SoftBodyVehicle target = targetVehicle();
            if (target != null) {
                VehicleInputHandler.setShiftPreference(target.electrics, ElectricSignals.SHIFT_MODE, true);
                setStatus(t("Transmission: Sport mode", "变速箱：运动模式"), false);
            }
            rebuild();
        });
        addButton((!sport ? "• " : "") + t("Manual", "手动"), left + half + 4, y, half, ROW_HEIGHT, hasVehicle, () -> {
            SoftBodyVehicle target = targetVehicle();
            if (target != null) {
                VehicleInputHandler.setShiftPreference(target.electrics, ElectricSignals.SHIFT_MODE, false);
                setStatus(t("Transmission: Manual mode", "变速箱：手动模式"), false);
            }
            rebuild();
        });
        y += ROW_STEP;

        int third = (contentWidth - 8) / 3;
        String clutch = t("Clutch", "自动离合");
        String revMatch = t("RevMatch", "补油匹配");
        String upshiftLift = t("UpshiftLift", "升挡收油");
        addButton(assistLabel(vehicle, ElectricSignals.AUTO_CLUTCH, clutch), left, y, third,
                ROW_HEIGHT, hasVehicle, () -> toggleAssist(ElectricSignals.AUTO_CLUTCH, t("Auto clutch", "自动离合")));
        addButton(assistLabel(vehicle, ElectricSignals.AUTO_REV_MATCH, revMatch), left + third + 4, y,
                third, ROW_HEIGHT, hasVehicle, () -> toggleAssist(ElectricSignals.AUTO_REV_MATCH, t("Rev match", "补油匹配")));
        addButton(assistLabel(vehicle, ElectricSignals.AUTO_UPSHIFT_LIFT, upshiftLift),
                left + (third + 4) * 2, y, contentWidth - (third + 4) * 2, ROW_HEIGHT, hasVehicle,
                () -> toggleAssist(ElectricSignals.AUTO_UPSHIFT_LIFT, t("Upshift lift", "升挡收油")));
        y += ROW_STEP;

        float softness = hasVehicle
                ? vehicle.collisionSoftness()
                : (float) TawamiConfigManager.get().collision.softness;
        softness = Math.max(SoftBodyVehicle.COLLISION_SOFTNESS_MIN,
                Math.min(SoftBodyVehicle.COLLISION_SOFTNESS_MAX, softness));
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT,
                SoftBodyVehicle.COLLISION_SOFTNESS_MIN, SoftBodyVehicle.COLLISION_SOFTNESS_MAX,
                softness, t("Collision Softness", "碰撞软硬"), "%.2fx", value -> {
            TawamiConfigManager.get().collision.softness = value;
            SoftBodyVehicle target = targetVehicle();
            if (target != null) target.setCollisionSoftness(value);
        }));
        y += ROW_STEP;

        addButton(t("Hard 0.75x", "更硬 0.75x"), left, y, third, ROW_HEIGHT, true,
                () -> applyTuningPreset(0.75f));
        addButton("BeamNG 1.0x", left + third + 4, y, third, ROW_HEIGHT, true,
                () -> applyTuningPreset(1.0f));
        addButton(t("Soft 1.5x", "更软 1.5x"), left + (third + 4) * 2, y, contentWidth - (third + 4) * 2,
                ROW_HEIGHT, true, () -> applyTuningPreset(1.5f));
        y += ROW_STEP;

        List<SoftBodyVehicle.LatchHandle> latches = hasVehicle ? vehicle.latchHandles() : List.of();
        if (!latches.isEmpty()) {
            int index = Math.floorMod(latchIndex, latches.size());
            SoftBodyVehicle.LatchHandle handle = latches.get(index);
            String group = handle.latchGroup() == null || handle.latchGroup().isBlank()
                    ? t("Latch ", "锁扣 ") + (index + 1) : handle.latchGroup();
            int toggleWidth = latches.size() > 1 ? contentWidth - 66 : contentWidth;
            addButton(t("Toggle ", "切换 ") + group, left, y, toggleWidth, ROW_HEIGHT, true, () -> {
                SoftBodyVehicle target = targetVehicle();
                if (target != null && !target.latchHandles().isEmpty()) {
                    int current = Math.floorMod(latchIndex, target.latchHandles().size());
                    target.queueLatchToggle(target.latchHandles().get(current));
                    setStatus(t("Latch toggled: ", "已切换锁扣：") + group, false);
                }
                rebuild();
            });
            if (latches.size() > 1) {
                addButton(t("Next", "下一个"), left + toggleWidth + 4, y, 62, ROW_HEIGHT, true, () -> {
                    latchIndex = Math.floorMod(latchIndex + 1, latches.size());
                    rebuild();
                });
            }
            y += ROW_STEP;
        }

        addButton(t("Reset Vehicle", "重置车辆"), left, y, contentWidth, ROW_HEIGHT,
                hasVehicle && client != null && client.player != null, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) {
                        VehicleInputHandler.resetControlledVehicleAtPlayer(client, target);
                        setStatus(t("Vehicle reset at player", "车辆已重置到玩家位置"), false);
                    }
                    rebuild();
                });
    }

    private void buildLightsPage() {
        SoftBodyVehicle vehicle = targetVehicle();
        boolean hasVehicle = vehicle != null;
        VehicleLighting lighting = hasVehicle ? vehicle.lighting : null;
        int y = contentTop;
        addButton(t("Headlights: ", "大灯：") + headlightLabel(lighting), left, y, contentWidth, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleHeadlights();
                    rebuild();
                });
        y += ROW_STEP;

        int half = contentWidth / 2 - 2;
        boolean leftOn = lighting != null && lighting.indicator() == VehicleLighting.INDICATOR_LEFT;
        boolean rightOn = lighting != null && lighting.indicator() == VehicleLighting.INDICATOR_RIGHT;
        addButton(t("Left Indicator: ", "左转向灯：") + onOff(leftOn), left, y, half, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleLeftIndicator();
                    rebuild();
                });
        addButton(t("Right Indicator: ", "右转向灯：") + onOff(rightOn), left + half + 4, y, half,
                ROW_HEIGHT, hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleRightIndicator();
                    rebuild();
                });
        y += ROW_STEP;

        boolean hazardOn = lighting != null && lighting.indicator() == VehicleLighting.INDICATOR_HAZARD;
        boolean fogOn = lighting != null && lighting.isFogOn();
        addButton(t("Hazard: ", "双闪：") + onOff(hazardOn), left, y, half, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleHazard();
                    rebuild();
                });
        addButton(t("Fog: ", "雾灯：") + onOff(fogOn), left + half + 4, y, half, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleFog();
                    rebuild();
                });
    }

    private void buildDebugPage() {
        int y = contentTop;
        addButton(t("Beam Wireframes: ", "梁线框：") + onOff(BeamDebugRenderer.isEnabled()), left, y, contentWidth,
                ROW_HEIGHT, true, () -> {
                    BeamDebugRenderer.setEnabled(!BeamDebugRenderer.isEnabled());
                    rebuild();
                });
        y += ROW_STEP;
        addButton(t("Latch Hitboxes: ", "锁扣碰撞箱：") + onOff(LatchDebugRenderer.isEnabled()), left, y, contentWidth,
                ROW_HEIGHT, true, () -> {
                    LatchDebugRenderer.setEnabled(!LatchDebugRenderer.isEnabled());
                    rebuild();
                });
        y += ROW_STEP;
        String trace = TawamiClient.PHYSICS_WORLD.eventTraceRecording() ? t("RECORDING", "记录中")
                : TawamiClient.PHYSICS_WORLD.eventTraceWriting() ? t("SAVING...", "保存中...") : t("OFF", "关");
        addButton(t("Physics Trace: ", "物理追踪：") + trace, left, y, contentWidth, ROW_HEIGHT, true, () -> {
            boolean recording = TawamiClient.PHYSICS_WORLD.eventTraceRecording();
            boolean writing = TawamiClient.PHYSICS_WORLD.eventTraceWriting();
            boolean started = TawamiClient.PHYSICS_WORLD.toggleEventTrace();
            setStatus(started ? t("Physics trace started", "物理追踪已开始")
                    : recording ? t("Physics trace stopped; saving...", "物理追踪已停止，正在保存...")
                    : writing ? t("Physics trace is still saving", "物理追踪仍在保存")
                    : t("Physics trace unavailable", "物理追踪不可用"), false);
            rebuild();
        });
        y += ROW_STEP;
        addButton(t("Detailed Timings: ", "详细计时：") + onOff(detailedTimings), left, y, contentWidth,
                ROW_HEIGHT, true, () -> {
                    detailedTimings = !detailedTimings;
                    TawamiConfigManager.get().diagnostics.physicsDetailedTimings = detailedTimings;
                    TawamiClient.PHYSICS_WORLD.setDetailedTimingsEnabled(detailedTimings);
                    TawamiConfigManager.save();
                    rebuild();
                });
        y += ROW_STEP;

        float contactRelaxation = (float) TawamiConfigManager.get().collision.relaxation;
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.05f, 1.0f,
                contactRelaxation, t("Contact Relaxation", "接触松弛"), "%.2f", value -> {
            TawamiConfigManager.get().collision.relaxation = value;
            TawamiClient.PHYSICS_WORLD.setContactRelaxation(value);
        }));
        y += ROW_STEP;

        float plasticRelaxation = (float) TawamiConfigManager.get().collision.plasticRelaxation;
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.05f, 1.0f,
                plasticRelaxation, t("Plastic Relaxation", "塑性松弛"), "%.2f", value -> {
            TawamiConfigManager.get().collision.plasticRelaxation = value;
            TawamiClient.PHYSICS_WORLD.setPlasticRelaxation(value);
        }));
    }

    private void buildSettingsPage() {
        TawamiConfig config = TawamiConfigManager.get();
        TawamiConfig.Gamepad gamepad = config.gamepad;
        int y = contentTop;
        boolean enabled = !Boolean.FALSE.equals(gamepad.enabled);
        addButton(t("Gamepad: ", "手柄：") + onOff(enabled), left, y, contentWidth, ROW_HEIGHT, true, () -> {
            TawamiConfig.Gamepad current = TawamiConfigManager.get().gamepad;
            current.enabled = Boolean.FALSE.equals(current.enabled);
            TawamiConfigManager.save();
            rebuild();
        });
        y += ROW_STEP;

        float steerDeadzone = (float) (gamepad.steeringDeadzone == null ? 0.15 : gamepad.steeringDeadzone);
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.0f, 0.5f,
                Math.max(0.0f, Math.min(0.5f, steerDeadzone)), t("Steering Deadzone", "转向死区"), "%.2f", value -> {
            TawamiConfigManager.get().gamepad.steeringDeadzone = (double) value;
        }));
        y += ROW_STEP;

        float triggerDeadzone = (float) (gamepad.triggerDeadzone == null ? 0.05 : gamepad.triggerDeadzone);
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.0f, 0.5f,
                Math.max(0.0f, Math.min(0.5f, triggerDeadzone)), t("Trigger Deadzone", "扳机死区"), "%.2f", value -> {
            TawamiConfigManager.get().gamepad.triggerDeadzone = (double) value;
        }));
        y += ROW_STEP;

        addButton(t("Reset Deadzones", "重置死区"), left, y, contentWidth, ROW_HEIGHT, true, () -> {
            TawamiConfigManager.get().gamepad.steeringDeadzone = 0.15;
            TawamiConfigManager.get().gamepad.triggerDeadzone = 0.05;
            setStatus(t("Gamepad deadzones reset", "手柄死区已重置"), false);
            rebuild();
        });
    }

    @Override
    public void render(DrawContext context, int mouseX, int mouseY, float delta) {
        super.render(context, mouseX, mouseY, delta);
        context.drawCenteredTextWithShadow(textRenderer, Text.literal(t("Tawami Menu", "Tawami 菜单")),
                this.width / 2, top, TEXT);

        if (page == Page.VEHICLE || page == Page.LIGHTS) {
            SoftBodyVehicle vehicle = targetVehicle();
            String label;
            if (vehicle == null) {
                label = t("No vehicle nearby - enter a vehicle or stand within 16 blocks",
                        "附近没有车辆——请上车或靠近到 16 格内");
            } else {
                boolean controlled = client != null
                        && VehicleInputHandler.findControlledVehicle(client) == vehicle;
                label = t("Target: Vehicle #", "目标：车辆 #") + vehicle.vehicleId
                        + (controlled ? t(" (driving)", "（驾驶中）") : t(" (nearby)", "（附近）"));
            }
            context.drawCenteredTextWithShadow(textRenderer, Text.literal(label),
                    this.width / 2, top + 32, MUTED);
        }

        if (page == Page.VEHICLE) {
            context.drawCenteredTextWithShadow(textRenderer,
                    Text.literal(t("Collision softness: crash crumple only, suspension springs unchanged, higher = softer",
                            "碰撞软硬：仅影响碰撞溃缩，不改变悬挂弹簧，越高越易变形")),
                    this.width / 2, statusY - 12, MUTED);
        } else if (page == Page.SETTINGS) {
            context.drawCenteredTextWithShadow(textRenderer,
                    Text.literal(t("Settings save to config/tawami.json when this screen closes",
                            "关闭本界面时自动保存到 config/tawami.json")),
                    this.width / 2, statusY - 12, MUTED);
        } else if (page == Page.DEBUG) {
            context.drawCenteredTextWithShadow(textRenderer,
                    Text.literal(t("Debug commands /tawami debug ... are also still available",
                            "调试命令 /tawami debug ... 仍可使用")),
                    this.width / 2, statusY - 12, MUTED);
        }

        if (!status.isEmpty()) {
            context.drawCenteredTextWithShadow(textRenderer, Text.literal(status),
                    this.width / 2, statusY, statusError ? ERROR : OK);
        }
    }

    private ButtonWidget addButton(String label, int x, int y, int width, int height,
                                   boolean enabled, Runnable action) {
        ButtonWidget button = ButtonWidget.builder(Text.literal(label), ignored -> action.run())
                .dimensions(x, y, width, height).build();
        button.active = enabled;
        addDrawableChild(button);
        return button;
    }

    private SoftBodyVehicle targetVehicle() {
        if (client == null) return null;
        SoftBodyVehicle controlled = VehicleInputHandler.findControlledVehicle(client);
        if (controlled != null) return controlled;
        return client.player == null ? null : ClientVehicleManager.nearestVehicle(client.player, 16.0);
    }

    private String selectedVehicleName() {
        List<String> vehicles = catalog.vehicleNames();
        if (vehicles.isEmpty()) return "";
        vehicleIndex = Math.floorMod(vehicleIndex, vehicles.size());
        return vehicles.get(vehicleIndex);
    }

    private String selectedPcFile(List<String> pcs) {
        if (pcs.isEmpty()) return "";
        pcIndex = Math.floorMod(pcIndex, pcs.size());
        return pcs.get(pcIndex);
    }

    private String selectedColorName() {
        if (colorNames.isEmpty()) return "white";
        colorIndex = Math.floorMod(colorIndex, colorNames.size());
        return colorNames.get(colorIndex);
    }

    private void cycleVehicle(int delta) {
        List<String> vehicles = catalog.vehicleNames();
        if (vehicles.isEmpty()) return;
        vehicleIndex = Math.floorMod(vehicleIndex + delta, vehicles.size());
        pcIndex = 0;
        status = "";
        rebuild();
    }

    private void cyclePc(List<String> pcs, int delta) {
        if (pcs.isEmpty()) return;
        pcIndex = Math.floorMod(pcIndex + delta, pcs.size());
        rebuild();
    }

    private void cycleColor(int delta) {
        if (colorNames.isEmpty()) return;
        colorIndex = Math.floorMod(colorIndex + delta, colorNames.size());
        rebuild();
    }

    private void spawnVehicle(String vehicleName, String pcName) {
        if (!ClientPlayNetworking.canSend(VehicleSpawnPayload.ID)) {
            setStatus(t("The server does not support Tawami vehicle spawning",
                    "服务器不支持 Tawami 生成车辆"), true);
            rebuild();
            return;
        }
        String rawColor = hexInput.trim().isEmpty() ? selectedColorName() : hexInput.trim();
        String canonicalColor = VehiclePaintColor.canonical(rawColor);
        if (canonicalColor == null) {
            setStatus(t("Invalid paint color '" + rawColor + "'. Use a color name or #RRGGBB.",
                    "无效车漆颜色 '" + rawColor + "'，请使用颜色名或 #RRGGBB。"), true);
            rebuild();
            return;
        }
        ClientPlayNetworking.send(new VehicleSpawnPayload(vehicleName, pcName, canonicalColor));
        setStatus(t("Spawn requested: ", "已请求生成：") + vehicleName, false);
        close();
    }

    private boolean isSportMode(SoftBodyVehicle vehicle) {
        double value = vehicle.electrics.get(ElectricSignals.SHIFT_MODE);
        return value == 0 ? vehicle.powertrain.defaultSportMode() : value > 0;
    }

    private String assistLabel(SoftBodyVehicle vehicle, String signal, String name) {
        if (vehicle == null) return name + ": -";
        double value = vehicle.electrics.get(signal);
        String state = value > 0 ? t("ON", "开") : value < 0 ? t("OFF", "关") : t("AUTO", "自动");
        return name + ": " + state;
    }

    private void toggleAssist(String signal, String name) {
        SoftBodyVehicle target = targetVehicle();
        if (target == null) return;
        boolean enable = target.electrics.get(signal) < 0;
        VehicleInputHandler.setShiftPreference(target.electrics, signal, enable);
        setStatus(name + (enable ? t(" enabled", " 已开启") : t(" disabled", " 已关闭")), false);
        rebuild();
    }

    private void applyTuningPreset(float scale) {
        float clamped = Math.max(SoftBodyVehicle.COLLISION_SOFTNESS_MIN,
                Math.min(SoftBodyVehicle.COLLISION_SOFTNESS_MAX, scale));
        TawamiConfigManager.get().collision.softness = clamped;
        SoftBodyVehicle target = targetVehicle();
        if (target != null) target.setCollisionSoftness(clamped);
        setStatus(String.format(Locale.ROOT, t("Collision softness: %.2fx", "碰撞软硬：%.2fx"), clamped), false);
        rebuild();
    }

    private String headlightLabel(VehicleLighting lighting) {
        if (lighting == null) return t("OFF", "关");
        return switch (lighting.headlightMode()) {
            case VehicleLighting.HEADLIGHTS_LOW -> t("LOW", "近光");
            case VehicleLighting.HEADLIGHTS_HIGH -> t("HIGH", "远光");
            default -> t("OFF", "关");
        };
    }

    private String onOff(boolean value) {
        return value ? t("ON", "开") : t("OFF", "关");
    }

    private void setStatus(String message, boolean error) {
        status = message == null ? "" : message;
        statusError = error;
    }

    /** Slider mapped to a floating-point range with a formatted value label. */
    private static final class ValueSlider extends SliderWidget {
        private final float min;
        private final float max;
        private final String label;
        private final String format;
        private final Consumer<Float> applier;

        ValueSlider(int x, int y, int width, int height, float min, float max, float initial,
                    String label, String format, Consumer<Float> applier) {
            super(x, y, width, height, Text.empty(), normalized(initial, min, max));
            this.min = min;
            this.max = max;
            this.label = label;
            this.format = format;
            this.applier = applier;
            updateMessage();
        }

        private static double normalized(float value, float min, float max) {
            if (!(max > min)) return 0.0;
            return Math.max(0.0, Math.min(1.0, (value - min) / (max - min)));
        }

        private float currentValue() {
            return (float) (min + value * (max - min));
        }

        @Override
        protected void updateMessage() {
            String number = String.format(Locale.ROOT, format, currentValue());
            setMessage(Text.literal(label + ": " + number));
        }

        @Override
        protected void applyValue() {
            applier.accept(currentValue());
        }
    }
}
