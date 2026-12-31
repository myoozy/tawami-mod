package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.assets.material.RgbaColor;
import me.mzy.tawami.assets.material.VehiclePaintColor;
import me.mzy.tawami.assets.vehicle.ResolvedEntry;
import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import me.mzy.tawami.minecraft.client.config.TawamiConfigManager;
import me.mzy.tawami.minecraft.network.VehicleItemGrantPayload;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.gui.screen.Screen;
import net.minecraft.client.gui.screen.ingame.CreativeInventoryScreen;
import net.minecraft.client.gui.screen.ingame.InventoryScreen;
import net.minecraft.client.gui.widget.ButtonWidget;
import net.minecraft.client.gui.widget.TextFieldWidget;
import net.minecraft.client.sound.PositionedSoundInstance;
import net.minecraft.sound.SoundEvents;
import net.minecraft.text.Text;
import net.minecraft.util.Identifier;
import net.minecraft.util.math.MathHelper;
import org.lwjgl.glfw.GLFW;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Vanilla-aligned vehicle picker opened from the Tawami tab on the Creative
 * Inventory screen.
 *
 * <p>Strictly matches the vanilla {@link CreativeInventoryScreen} dimensions
 * ({@code 195x136}) and places the return-to-inventory toggle tab at the exact
 * same right-edge coordinate. Renders crisp vanilla panels without the 1.21
 * menu blur pass.
 */
public class VehiclePickerScreen extends Screen {
    // Exact vanilla CreativeInventoryScreen dimensions
    private static final int VANILLA_W = 195;
    private static final int VANILLA_H = 136;

    private static final int COLOR_BG = 0xFFC6C6C6;
    private static final int COLOR_LIGHT = 0xFFFFFFFF;
    private static final int COLOR_DARK = 0xFF555555;
    private static final int COLOR_BORDER = 0xFF000000;
    private static final int COLOR_WELL = 0xFF8B8B8B;
    private static final int COLOR_WELL_DARK = 0xFF373737;
    private static final int COLOR_TEXT = 0xFF404040;
    private static final int COLOR_CARD = 0xFFAFAFAF;
    private static final int COLOR_CARD_HOVER = 0xFFC4C4C4;
    private static final int COLOR_SELECTED = 0xFF5D7A9E;
    private static final int COLOR_PREVIEW_BG = 0xFF2B2B2B;

    private static final int SCROLLBAR_WIDTH = 14;
    private static final Identifier SCROLLER_TEXTURE =
            Identifier.ofVanilla("container/creative_inventory/scroller");
    private static final Identifier SCROLLER_DISABLED_TEXTURE =
            Identifier.ofVanilla("container/creative_inventory/scroller_disabled");
    private static final String[] SWATCH_COLORS = {
            "white", "silver", "black", "red",
            "orange", "yellow", "green", "blue"
    };
    private static final int PALETTE_BTN_W = 14;
    private static final int PALETTE_BTN_H = 12;
    private static final int PALETTE_BTN_GAP = 2;
    private static final int PAINT_SLOT_COUNT = 3;
    private static final int SLOT_CHIP_W = 13;
    private static final int SLOT_CHIP_H = 9;
    private static final int SLOT_CHIP_GAP = 2;
    private static final int PICKER_SV_SIZE = 68;
    private static final int PICKER_HUE_W = 10;
    private static final int PICKER_GAP = 5;
    private static final int PICKER_PAD = 6;
    private static final int PICKER_FOOTER_H = 14;
    private static final int PICKER_W = PICKER_PAD * 2 + PICKER_SV_SIZE + PICKER_GAP + PICKER_HUE_W;
    private static final int PICKER_H = PICKER_PAD * 2 + PICKER_SV_SIZE + PICKER_GAP + PICKER_FOOTER_H;

    private final VehicleCatalog catalog;
    private final VehicleThumbnailCache thumbnails;
    private final Screen parentInventoryScreen;
    private final int targetWidth;
    private final int targetHeight;
    private final boolean creativeParent;

    private int panelX;
    private int panelY;
    private int panelW;
    private int panelH;

    // Level 1 state
    private TextFieldWidget searchField;
    private List<String> filteredVehicles = List.of();
    private double vehicleScroll;
    private boolean draggingVehicleScroll;

    // Level 2 state (null selectedVehicle means Level 1)
    private String selectedVehicle;
    private List<String> configEntries = List.of();
    private String selectedPc = "";
    private double configScroll;
    private boolean draggingConfigScroll;

    private TextFieldWidget paintField;
    private final String[] selectedPaints = { "", "", "" };
    private int activePaintSlot = 0;
    private ButtonWidget backButton;
    private ButtonWidget takeButton;

    // Color picker popup state
    private boolean colorPickerOpen;
    private boolean draggingSv;
    private boolean draggingHue;
    private boolean syncingPaintField;
    private float pickerHue = 0.0f;
    private float pickerSat = 1.0f;
    private float pickerVal = 1.0f;

    public VehiclePickerScreen(VehicleCatalog catalog, VehicleThumbnailCache thumbnails, Screen parentCreativeScreen) {
        this(catalog, thumbnails, parentCreativeScreen, VANILLA_W, VANILLA_H, true);
    }

    public VehiclePickerScreen(VehicleCatalog catalog, VehicleThumbnailCache thumbnails, Screen parentInventoryScreen,
                               int targetWidth, int targetHeight, boolean creativeParent) {
        super(Text.translatable("gui.tawami.vehicles.title"));
        this.catalog = catalog;
        this.thumbnails = thumbnails;
        this.parentInventoryScreen = parentInventoryScreen;
        this.targetWidth = targetWidth;
        this.targetHeight = targetHeight;
        this.creativeParent = creativeParent;
    }

    @Override
    public boolean shouldPause() {
        return false;
    }

    @Override
    protected void init() {
        TawamiConfig.VehiclePicker pickerCfg = TawamiConfigManager.get().vehiclePicker;
        double scale = pickerCfg != null ? pickerCfg.scale : 1.0;
        this.panelW = Math.min(this.width - 64, (int) Math.round(targetWidth * scale));
        this.panelH = Math.min(this.height - 24, (int) Math.round(targetHeight * scale));
        this.panelX = (this.width - this.panelW) / 2;
        this.panelY = (this.height - this.panelH) / 2;

        clearChildren();
        if (selectedVehicle == null) {
            initVehicleListWidgets();
        } else {
            initDetailWidgets();
        }
    }

    private void initVehicleListWidgets() {
        int searchW = Math.min(90, panelW - 92);
        int searchX = panelX + panelW - searchW - 7;
        int searchY = panelY + 5;
        String prevQuery = searchField != null ? searchField.getText() : "";
        searchField = new TextFieldWidget(textRenderer, searchX, searchY, searchW, 12,
                Text.translatable("gui.tawami.vehicles.search"));
        searchField.setPlaceholder(Text.translatable("gui.tawami.vehicles.search"));
        searchField.setMaxLength(48);
        searchField.setText(prevQuery);
        searchField.setChangedListener(text -> {
            vehicleScroll = 0;
            refreshFilteredVehicles();
        });
        addDrawableChild(searchField);
        refreshFilteredVehicles();
    }

    private void initDetailWidgets() {
        backButton = ButtonWidget.builder(Text.literal("<"), btn -> {
            selectedVehicle = null;
            selectedPc = "";
            configScroll = 0;
            closeColorPicker();
            init();
        }).dimensions(panelX + 6, panelY + 5, 16, 14).build();
        addDrawableChild(backButton);

        int rightX = detailRightX();
        int rightW = detailRightW();
        int paintY = detailPaintY();

        int paintFieldW = Math.max(24, rightW - 8 - PALETTE_BTN_W - PALETTE_BTN_GAP);
        paintField = new TextFieldWidget(textRenderer, rightX + 4, paintY + 26, paintFieldW, PALETTE_BTN_H,
                Text.translatable("gui.tawami.vehicles.paint"));
        paintField.setPlaceholder(Text.translatable("gui.tawami.vehicles.paint_placeholder"));
        paintField.setMaxLength(24);
        paintField.setText(activePaint());
        paintField.setChangedListener(text -> {
            setActivePaint(text);
            updateTakeButtonState();
            if (!syncingPaintField) {
                syncPickerFromPaint(text);
            }
        });
        addDrawableChild(paintField);

        takeButton = ButtonWidget.builder(Text.translatable("gui.tawami.vehicles.take_item"), btn -> grantSelectedVehicle())
                .dimensions(rightX, panelY + panelH - 21, rightW, 15)
                .build();
        addDrawableChild(takeButton);
        updateTakeButtonState();
    }

    private void updateTakeButtonState() {
        if (takeButton != null) {
            takeButton.active = VehiclePaintColor.canonicalPalette(
                    selectedPaints[0], selectedPaints[1], selectedPaints[2]) != null;
        }
    }

    private void refreshFilteredVehicles() {
        String query = searchField == null ? "" : searchField.getText().trim().toLowerCase(Locale.ROOT);
        List<String> all = catalog.vehicleNames();
        if (query.isEmpty()) {
            filteredVehicles = all;
        } else {
            List<String> matches = new ArrayList<>();
            for (String name : all) {
                if (name.toLowerCase(Locale.ROOT).contains(query)) {
                    matches.add(name);
                }
            }
            filteredVehicles = matches;
        }
        vehicleScroll = MathHelper.clamp(vehicleScroll, 0.0, maxVehicleScroll());
    }

    private void openVehicleDetail(String vehicleName) {
        this.selectedVehicle = vehicleName;
        String defaultPc = catalog.defaultPc(vehicleName);
        this.selectedPc = defaultPc != null ? defaultPc : "";
        this.configEntries = PaintColorPickerMath.visibleConfigs(catalog.pcFiles(vehicleName));
        closeColorPicker();
        int selectedIndex = this.configEntries.indexOf(this.selectedPc);
        this.configScroll = selectedIndex > 0
                ? MathHelper.clamp(selectedIndex * 14.0, 0.0, maxConfigScroll())
                : 0.0;
        init();
    }

    private void grantSelectedVehicle() {
        if (selectedVehicle == null) {
            return;
        }
        String canonical = VehiclePaintColor.canonicalPalette(
                selectedPaints[0], selectedPaints[1], selectedPaints[2]);
        if (canonical == null) {
            return;
        }
        if (ClientPlayNetworking.canSend(VehicleItemGrantPayload.ID)) {
            ClientPlayNetworking.send(new VehicleItemGrantPayload(selectedVehicle, selectedPc, canonical));
        }
        close();
    }

    private void returnToParentInventory() {
        MinecraftClient client = MinecraftClient.getInstance();
        if (client.player != null) {
            if (creativeParent && client.player.isCreative()) {
                client.setScreen(new CreativeInventoryScreen(
                        client.player,
                        client.player.networkHandler.getEnabledFeatures(),
                        client.options.getOperatorItemsTab().getValue()));
            } else {
                client.setScreen(new InventoryScreen(client.player));
            }
        } else if (parentInventoryScreen != null) {
            client.setScreen(parentInventoryScreen);
        } else {
            close();
        }
    }

    /**
     * Override 1.21's default menu blur: use the exact same crisp translucent
     * backdrop as vanilla inventory screens, then draw our panel underneath
     * child widgets so nothing is blurred.
     */
    @Override
    public void renderBackground(DrawContext context, int mouseX, int mouseY, float delta) {
        this.renderInGameBackground(context);
        drawReturnTab(context, mouseX, mouseY);
        drawVanillaPanel(context, panelX, panelY, panelW, panelH);
        if (selectedVehicle == null) {
            renderVehicleList(context, mouseX, mouseY);
        } else {
            renderVehicleDetail(context, mouseX, mouseY);
        }
    }

    @Override
    public void render(DrawContext context, int mouseX, int mouseY, float delta) {
        super.render(context, mouseX, mouseY, delta);
        if (selectedVehicle != null && colorPickerOpen) {
            context.getMatrices().push();
            context.getMatrices().translate(0.0f, 0.0f, 200.0f);
            renderColorPickerPopup(context, mouseX, mouseY);
            context.getMatrices().pop();
        }
        if (isOverReturnTab(mouseX, mouseY)) {
            context.drawTooltip(textRenderer, Text.translatable("gui.tawami.vehicles.back_to_inventory"), mouseX, mouseY);
        } else if (selectedVehicle != null
                && !(colorPickerOpen && isInside(mouseX, mouseY, pickerPopupX(), pickerPopupY(), PICKER_W, PICKER_H))) {
            if (isInside(mouseX, mouseY, paletteBtnX(), paletteBtnY(), PALETTE_BTN_W, PALETTE_BTN_H)) {
                context.drawTooltip(textRenderer, Text.translatable("gui.tawami.vehicles.color_picker"), mouseX, mouseY);
            } else {
                for (int s = 0; s < PAINT_SLOT_COUNT; s++) {
                    if (isInside(mouseX, mouseY, slotChipX(s), slotChipY(), SLOT_CHIP_W, SLOT_CHIP_H)) {
                        context.drawTooltip(textRenderer,
                                Text.translatable("gui.tawami.vehicles.paint_slot", s + 1), mouseX, mouseY);
                        break;
                    }
                }
            }
        }
    }

    private int gridColumns() {
        TawamiConfig.VehiclePicker pickerCfg = TawamiConfigManager.get().vehiclePicker;
        return pickerCfg != null ? pickerCfg.columns : 2;
    }

    private int cardHeight() {
        int cols = gridColumns();
        int cardW = (gridW() - 6 - 4 * (cols - 1)) / cols;
        return MathHelper.clamp((int) Math.round(cardW * 0.58), 42, 76);
    }

    private boolean isOverReturnTab(double mouseX, double mouseY) {
        return InventoryVehicleTabHelper.isOverTab(mouseX, mouseY, panelX, panelY, panelW);
    }

    private void drawReturnTab(DrawContext context, int mouseX, int mouseY) {
        int tx = InventoryVehicleTabHelper.tabX(panelX, panelW);
        int ty = InventoryVehicleTabHelper.tabY(panelY);
        boolean hovered = isOverReturnTab(mouseX, mouseY);
        InventoryVehicleTabHelper.drawRightSideTabBackground(context, tx, ty, hovered);
        drawCurvedReturnArrow(context, tx + 7, ty + 7, hovered ? 0xFF202020 : 0xFF383838);
    }

    /** Crisp 12x12 curved U-turn return arrow (↩). */
    private static void drawCurvedReturnArrow(DrawContext ctx, int x, int y, int color) {
        int shadow = 0x55FFFFFF;
        // Subtle light drop edge
        ctx.fill(x + 3, y + 4, x + 9, y + 6, shadow);
        ctx.fill(x + 3, y + 10, x + 9, y + 12, shadow);

        // Top-left arrowhead pointing left
        ctx.fill(x, y + 3, x + 1, y + 4, color);
        ctx.fill(x + 1, y + 2, x + 2, y + 5, color);
        ctx.fill(x + 2, y + 1, x + 3, y + 6, color);
        ctx.fill(x + 3, y, x + 4, y + 7, color);
        // Top shaft going right
        ctx.fill(x + 4, y + 3, x + 9, y + 5, color);
        // Right U-turn curve going down
        ctx.fill(x + 9, y + 4, x + 11, y + 10, color);
        ctx.fill(x + 10, y + 5, x + 12, y + 9, color);
        // Bottom return tail going left
        ctx.fill(x + 3, y + 9, x + 10, y + 11, color);
    }

    private void renderVehicleList(DrawContext context, int mouseX, int mouseY) {
        context.drawText(textRenderer, this.title, panelX + 7, panelY + 7, COLOR_TEXT, false);

        int gridX = gridX();
        int gridY = gridY();
        int gridW = gridW();
        int gridH = gridH();
        drawRecessedWell(context, gridX, gridY, gridW, gridH);

        if (filteredVehicles.isEmpty()) {
            Text empty = Text.translatable("gui.tawami.vehicles.empty");
            int textW = textRenderer.getWidth(empty);
            context.drawText(textRenderer, empty, gridX + (gridW - textW) / 2, gridY + gridH / 2 - 4, 0xFFEEEEEE, true);
            return;
        }

        int cols = gridColumns();
        int cardGap = 4;
        int innerW = gridW - 6;
        int cardW = (innerW - cardGap * (cols - 1)) / cols;
        int cardH = cardHeight();
        int scrollPx = (int) Math.round(vehicleScroll);

        context.enableScissor(gridX + 1, gridY + 1, gridX + gridW - 1, gridY + gridH - 1);
        for (int i = 0; i < filteredVehicles.size(); i++) {
            int col = i % cols;
            int row = i / cols;
            int cx = gridX + 3 + col * (cardW + cardGap);
            int cy = gridY + 3 + row * (cardH + cardGap) - scrollPx;
            if (cy + cardH < gridY || cy > gridY + gridH) {
                continue;
            }
            String vehicleName = filteredVehicles.get(i);
            boolean hovered = isInside(mouseX, mouseY, gridX + 1, gridY + 1, gridW - 2, gridH - 2)
                    && isInside(mouseX, mouseY, cx, cy, cardW, cardH);

            drawCard(context, cx, cy, cardW, cardH, hovered, false);
            int thumbH = cardH - 14;
            drawPreviewBox(context, cx + 2, cy + 2, cardW - 4, thumbH, catalog.defaultPreview(vehicleName));

            String label = trimToWidth(vehicleName, cardW - 6);
            context.drawText(textRenderer, label, cx + 3, cy + cardH - 10, 0xFF202020, false);
        }
        context.disableScissor();

        drawScrollbar(context, gridX + gridW + 2, gridY, SCROLLBAR_WIDTH, gridH, vehicleScroll, maxVehicleScroll());
    }

    private void renderVehicleDetail(DrawContext context, int mouseX, int mouseY) {
        String titleText = trimToWidth(selectedVehicle, panelW - 32);
        context.drawText(textRenderer, titleText, panelX + 26, panelY + 8, COLOR_TEXT, false);

        // Left section: Configuration list
        int leftX = detailLeftX();
        int leftW = detailLeftW();
        int listTop = detailListY();
        int listH = detailListH();
        context.drawText(textRenderer, Text.translatable("gui.tawami.vehicles.configs"),
                leftX, listTop - 9, COLOR_TEXT, false);
        drawRecessedWell(context, leftX, listTop, leftW, listH);

        int rowH = 14;
        int scrollPx = (int) Math.round(configScroll);
        context.enableScissor(leftX + 1, listTop + 1, leftX + leftW - 1, listTop + listH - 1);
        for (int i = 0; i < configEntries.size(); i++) {
            int ry = listTop + 2 + i * rowH - scrollPx;
            if (ry + rowH < listTop || ry > listTop + listH) {
                continue;
            }
            String pc = configEntries.get(i);
            boolean isSelected = pc.equals(selectedPc);
            boolean hovered = isInside(mouseX, mouseY, leftX + 1, listTop + 1, leftW - 2, listH - 2)
                    && isInside(mouseX, mouseY, leftX + 2, ry, leftW - 4, rowH - 1);
            int bg = isSelected ? COLOR_SELECTED : (hovered ? COLOR_CARD_HOVER : COLOR_CARD);
            context.fill(leftX + 2, ry, leftX + leftW - 2, ry + rowH - 1, bg);

            String label = pc.isEmpty()
                    ? Text.translatable("gui.tawami.vehicles.default_config").getString()
                    : stripPcSuffix(pc);
            int textColor = isSelected ? 0xFFFFFFFF : 0xFF202020;
            context.drawText(textRenderer, trimToWidth(label, leftW - 8), leftX + 4, ry + 3, textColor, isSelected);
        }
        context.disableScissor();

        drawScrollbar(context, leftX + leftW + 1, listTop, 12, listH, configScroll, maxConfigScroll());

        // Right section: Preview + separate Paint Color panel
        int rightX = detailRightX();
        int rightW = detailRightW();
        int previewY = panelY + 23;
        int previewH = detailPreviewH();
        drawPreviewBox(context, rightX, previewY, rightW, previewH, catalog.configPreview(selectedVehicle, selectedPc));

        // Distinct Paint Color sub-panel
        int paintY = detailPaintY();
        int paintH = 42;
        drawSubPanel(context, rightX, paintY, rightW, paintH);
        int labelMaxW = Math.max(12, slotChipX(0) - (rightX + 4) - 2);
        context.drawText(textRenderer,
                trimToWidth(Text.translatable("gui.tawami.vehicles.paint").getString(), labelMaxW),
                rightX + 4, paintY + 3, COLOR_TEXT, false);

        // 3 paint slot selector chips (Slot 1 / 2 / 3)
        int chipY = slotChipY();
        for (int s = 0; s < PAINT_SLOT_COUNT; s++) {
            int cx = slotChipX(s);
            RgbaColor slotColor = VehiclePaintColor.parse(selectedPaints[s]);
            boolean slotInvalid = VehiclePaintColor.canonical(selectedPaints[s]) == null;
            boolean isActiveSlot = (s == activePaintSlot);
            int borderColor = slotInvalid ? 0xFFB02020 : (isActiveSlot ? 0xFFFFFF55 : COLOR_BORDER);
            int fillColor = slotColor != null ? toArgb(slotColor) : 0xFFE8E8E8;
            context.fill(cx - 1, chipY - 1, cx + SLOT_CHIP_W + 1, chipY + SLOT_CHIP_H + 1, borderColor);
            context.fill(cx, chipY, cx + SLOT_CHIP_W, chipY + SLOT_CHIP_H, fillColor);
            String num = Integer.toString(s + 1);
            int numX = cx + (SLOT_CHIP_W - textRenderer.getWidth(num)) / 2;
            int numColor = isDarkColor(fillColor) ? 0xFFFFFFFF : 0xFF202020;
            context.drawText(textRenderer, num, numX, chipY + 1, numColor, false);
        }

        String canonical = VehiclePaintColor.canonical(activePaint());

        // Single clean row of 8 compact swatches inside the Paint sub-panel
        int swatchGap = 2;
        int swatchCount = SWATCH_COLORS.length;
        int swatchW = (rightW - 8 - swatchGap * (swatchCount - 1)) / swatchCount;
        int swatchH = 9;
        int swatchY = paintY + 14;
        for (int i = 0; i < swatchCount; i++) {
            int sx = rightX + 4 + i * (swatchW + swatchGap);
            String colorName = SWATCH_COLORS[i];
            RgbaColor rgba = VehiclePaintColor.parse(colorName);
            boolean active = colorName.equalsIgnoreCase(canonical);
            int borderColor = active ? 0xFFFFFF55 : COLOR_BORDER;
            context.fill(sx - 1, swatchY - 1, sx + swatchW + 1, swatchY + swatchH + 1, borderColor);
            if (rgba != null) {
                context.fill(sx, swatchY, sx + swatchW, swatchY + swatchH, toArgb(rgba));
            }
        }

        // Small palette toggle button beside the RGB input box
        int btnX = paletteBtnX();
        int btnY = paletteBtnY();
        boolean btnHover = isInside(mouseX, mouseY, btnX, btnY, PALETTE_BTN_W, PALETTE_BTN_H)
                && !(colorPickerOpen && isInside(mouseX, mouseY, pickerPopupX(), pickerPopupY(), PICKER_W, PICKER_H));
        drawPaletteButton(context, btnX, btnY, PALETTE_BTN_W, PALETTE_BTN_H, btnHover, colorPickerOpen);
    }

    private void drawPreviewBox(DrawContext context, int x, int y, int w, int h, ResolvedEntry entry) {
        context.fill(x, y, x + w, y + h, COLOR_PREVIEW_BG);
        VehicleThumbnailCache.Thumbnail thumb = thumbnails.getOrRequest(entry);
        if (thumb != null) {
            double scale = Math.min((double) w / thumb.width(), (double) h / thumb.height());
            int drawW = Math.max(1, (int) Math.round(thumb.width() * scale));
            int drawH = Math.max(1, (int) Math.round(thumb.height() * scale));
            int dx = x + (w - drawW) / 2;
            int dy = y + (h - drawH) / 2;
            context.drawTexture(thumb.textureId(), dx, dy, drawW, drawH, 0.0f, 0.0f,
                    thumb.width(), thumb.height(), thumb.width(), thumb.height());
        } else {
            Text placeholder = Text.translatable("gui.tawami.vehicles.no_preview");
            int pw = textRenderer.getWidth(placeholder);
            context.drawText(textRenderer, placeholder, x + (w - pw) / 2, y + h / 2 - 4, 0xFF888888, false);
        }
    }

    @Override
    public boolean mouseClicked(double mouseX, double mouseY, int button) {
        if (button == 0) {
            if (selectedVehicle != null && colorPickerOpen) {
                if (handleColorPickerClick(mouseX, mouseY)) {
                    return true;
                }
            }

            if (isOverReturnTab(mouseX, mouseY)) {
                playClickSound();
                returnToParentInventory();
                return true;
            }

            if (selectedVehicle == null) {
                if (handleVehicleListClick(mouseX, mouseY)) {
                    return true;
                }
            } else {
                if (handleDetailClick(mouseX, mouseY)) {
                    return true;
                }
            }
        }
        return super.mouseClicked(mouseX, mouseY, button);
    }

    private boolean handleVehicleListClick(double mouseX, double mouseY) {
        int gridX = gridX();
        int gridY = gridY();
        int gridW = gridW();
        int gridH = gridH();
        if (isInside(mouseX, mouseY, gridX + gridW + 2, gridY, SCROLLBAR_WIDTH, gridH) && maxVehicleScroll() > 0) {
            draggingVehicleScroll = true;
            updateVehicleScrollFromMouse(mouseY);
            return true;
        }
        if (!isInside(mouseX, mouseY, gridX + 1, gridY + 1, gridW - 2, gridH - 2)) {
            return false;
        }
        int cols = gridColumns();
        int cardGap = 4;
        int innerW = gridW - 6;
        int cardW = (innerW - cardGap * (cols - 1)) / cols;
        int cardH = cardHeight();
        int scrollPx = (int) Math.round(vehicleScroll);
        for (int i = 0; i < filteredVehicles.size(); i++) {
            int col = i % cols;
            int row = i / cols;
            int cx = gridX + 3 + col * (cardW + cardGap);
            int cy = gridY + 3 + row * (cardH + cardGap) - scrollPx;
            if (isInside(mouseX, mouseY, cx, cy, cardW, cardH)) {
                playClickSound();
                openVehicleDetail(filteredVehicles.get(i));
                return true;
            }
        }
        return false;
    }

    private boolean handleDetailClick(double mouseX, double mouseY) {
        int leftX = detailLeftX();
        int leftW = detailLeftW();
        int listTop = detailListY();
        int listH = detailListH();

        if (isInside(mouseX, mouseY, leftX + leftW + 1, listTop, 12, listH) && maxConfigScroll() > 0) {
            draggingConfigScroll = true;
            updateConfigScrollFromMouse(mouseY);
            return true;
        }
        if (isInside(mouseX, mouseY, leftX + 1, listTop + 1, leftW - 2, listH - 2)) {
            int rowH = 14;
            int index = (int) ((mouseY - listTop - 2 + configScroll) / rowH);
            if (index >= 0 && index < configEntries.size()) {
                playClickSound();
                selectedPc = configEntries.get(index);
                return true;
            }
        }

        // Paint slot chips (1 / 2 / 3)
        int chipY = slotChipY();
        for (int s = 0; s < PAINT_SLOT_COUNT; s++) {
            if (isInside(mouseX, mouseY, slotChipX(s), chipY, SLOT_CHIP_W, SLOT_CHIP_H)) {
                playClickSound();
                selectPaintSlot(s);
                return true;
            }
        }

        // Paint swatches
        int rightX = detailRightX();
        int rightW = detailRightW();
        int paintY = detailPaintY();
        int swatchGap = 2;
        int swatchCount = SWATCH_COLORS.length;
        int swatchW = (rightW - 8 - swatchGap * (swatchCount - 1)) / swatchCount;
        int swatchH = 9;
        int swatchY = paintY + 14;
        for (int i = 0; i < swatchCount; i++) {
            int sx = rightX + 4 + i * (swatchW + swatchGap);
            if (isInside(mouseX, mouseY, sx, swatchY, swatchW, swatchH)) {
                playClickSound();
                // Clicking an already-selected swatch resets this slot to default paint.
                String clicked = SWATCH_COLORS[i];
                String next = clicked.equalsIgnoreCase(VehiclePaintColor.canonical(activePaint())) ? "" : clicked;
                setActivePaint(next);
                if (paintField != null) {
                    paintField.setText(next);
                }
                updateTakeButtonState();
                return true;
            }
        }

        // Palette toggle button next to RGB input box
        if (isInside(mouseX, mouseY, paletteBtnX(), paletteBtnY(), PALETTE_BTN_W, PALETTE_BTN_H)) {
            playClickSound();
            if (colorPickerOpen) {
                closeColorPicker();
            } else {
                openColorPicker();
            }
            return true;
        }
        return false;
    }

    @Override
    public boolean mouseDragged(double mouseX, double mouseY, int button, double deltaX, double deltaY) {
        if (draggingSv) {
            updateSvFromMouse(mouseX, mouseY);
            return true;
        }
        if (draggingHue) {
            updateHueFromMouse(mouseY);
            return true;
        }
        if (draggingVehicleScroll) {
            updateVehicleScrollFromMouse(mouseY);
            return true;
        }
        if (draggingConfigScroll) {
            updateConfigScrollFromMouse(mouseY);
            return true;
        }
        return super.mouseDragged(mouseX, mouseY, button, deltaX, deltaY);
    }

    @Override
    public boolean mouseReleased(double mouseX, double mouseY, int button) {
        draggingVehicleScroll = false;
        draggingConfigScroll = false;
        draggingSv = false;
        draggingHue = false;
        return super.mouseReleased(mouseX, mouseY, button);
    }

    @Override
    public boolean mouseScrolled(double mouseX, double mouseY, double horizontalAmount, double verticalAmount) {
        if (selectedVehicle == null) {
            vehicleScroll = MathHelper.clamp(vehicleScroll - verticalAmount * 20.0, 0.0, maxVehicleScroll());
            return true;
        }
        int leftX = detailLeftX();
        int leftW = detailLeftW();
        int listTop = detailListY();
        int listH = detailListH();
        if (isInside(mouseX, mouseY, leftX, listTop, leftW + 14, listH)) {
            configScroll = MathHelper.clamp(configScroll - verticalAmount * 14.0, 0.0, maxConfigScroll());
            return true;
        }
        return super.mouseScrolled(mouseX, mouseY, horizontalAmount, verticalAmount);
    }

    @Override
    public boolean keyPressed(int keyCode, int scanCode, int modifiers) {
        boolean typing = (searchField != null && searchField.isFocused())
                || (paintField != null && paintField.isFocused());
        if (!typing && client != null && client.options.inventoryKey.matchesKey(keyCode, scanCode)) {
            close();
            return true;
        }
        if (keyCode == GLFW.GLFW_KEY_ESCAPE && colorPickerOpen) {
            closeColorPicker();
            return true;
        }
        if (keyCode == GLFW.GLFW_KEY_ESCAPE && selectedVehicle != null && !typing) {
            selectedVehicle = null;
            selectedPc = "";
            closeColorPicker();
            init();
            return true;
        }
        return super.keyPressed(keyCode, scanCode, modifiers);
    }

    private void updateVehicleScrollFromMouse(double mouseY) {
        double max = maxVehicleScroll();
        if (max <= 0) {
            vehicleScroll = 0;
            return;
        }
        int gridY = gridY();
        int gridH = gridH();
        double ratio = MathHelper.clamp((mouseY - gridY - 10.0) / Math.max(1.0, gridH - 20.0), 0.0, 1.0);
        vehicleScroll = ratio * max;
    }

    private void updateConfigScrollFromMouse(double mouseY) {
        double max = maxConfigScroll();
        if (max <= 0) {
            configScroll = 0;
            return;
        }
        int listTop = detailListY();
        int listH = detailListH();
        double ratio = MathHelper.clamp((mouseY - listTop - 10.0) / Math.max(1.0, listH - 20.0), 0.0, 1.0);
        configScroll = ratio * max;
    }

    private double maxVehicleScroll() {
        int cols = gridColumns();
        int rows = (filteredVehicles.size() + cols - 1) / cols;
        int cardH = cardHeight();
        int totalH = rows == 0 ? 0 : 6 + rows * cardH + (rows - 1) * 4;
        return Math.max(0.0, totalH - gridH());
    }

    private double maxConfigScroll() {
        int totalH = 4 + configEntries.size() * 14;
        return Math.max(0.0, totalH - detailListH());
    }

    private int gridX() {
        return panelX + 6;
    }

    private int gridY() {
        return panelY + 21;
    }

    private int gridW() {
        return panelW - 12 - SCROLLBAR_WIDTH - 2;
    }

    private int gridH() {
        return panelH - 27;
    }

    private int detailLeftX() {
        return panelX + 6;
    }

    private int detailLeftW() {
        return Math.min(72, (panelW - 28) / 2 - 4);
    }

    private int detailListY() {
        return panelY + 32;
    }

    private int detailListH() {
        return panelH - 38;
    }

    private int detailRightX() {
        return detailLeftX() + detailLeftW() + 16;
    }

    private int detailRightW() {
        return panelX + panelW - 6 - detailRightX();
    }

    private int detailPreviewH() {
        return Math.max(40, panelH - 92);
    }

    private int detailPaintY() {
        return panelY + 23 + detailPreviewH() + 3;
    }

    private int paletteBtnX() {
        return detailRightX() + detailRightW() - 4 - PALETTE_BTN_W;
    }

    private int paletteBtnY() {
        return detailPaintY() + 26;
    }

    private int pickerPopupX() {
        int besideX = panelX + panelW + 4;
        if (besideX + PICKER_W <= this.width - 4) {
            return besideX;
        }
        return MathHelper.clamp(paletteBtnX() + PALETTE_BTN_W - PICKER_W, 4, Math.max(4, this.width - PICKER_W - 4));
    }

    private int pickerPopupY() {
        int besideX = panelX + panelW + 4;
        if (besideX + PICKER_W <= this.width - 4) {
            return MathHelper.clamp(panelY + panelH - PICKER_H, 4, Math.max(4, this.height - PICKER_H - 4));
        }
        return MathHelper.clamp(paletteBtnY() - PICKER_H - 2, 4, Math.max(4, this.height - PICKER_H - 4));
    }

    private String activePaint() {
        return selectedPaints[activePaintSlot];
    }

    private void setActivePaint(String value) {
        selectedPaints[activePaintSlot] = value == null ? "" : value;
    }

    private void selectPaintSlot(int slot) {
        activePaintSlot = MathHelper.clamp(slot, 0, PAINT_SLOT_COUNT - 1);
        String text = activePaint();
        if (paintField != null) {
            syncingPaintField = true;
            try {
                paintField.setText(text);
            } finally {
                syncingPaintField = false;
            }
        }
        syncPickerFromPaint(text);
    }

    private int slotChipX(int slot) {
        int totalW = PAINT_SLOT_COUNT * SLOT_CHIP_W + (PAINT_SLOT_COUNT - 1) * SLOT_CHIP_GAP;
        int startX = detailRightX() + detailRightW() - 4 - totalW;
        return startX + slot * (SLOT_CHIP_W + SLOT_CHIP_GAP);
    }

    private int slotChipY() {
        return detailPaintY() + 2;
    }

    private static boolean isDarkColor(int argb) {
        int r = (argb >> 16) & 0xFF;
        int g = (argb >> 8) & 0xFF;
        int b = argb & 0xFF;
        return (0.299 * r + 0.587 * g + 0.114 * b) < 128.0;
    }

    private void openColorPicker() {
        syncPickerFromPaint(activePaint());
        colorPickerOpen = true;
        draggingSv = false;
        draggingHue = false;
    }

    private void closeColorPicker() {
        colorPickerOpen = false;
        draggingSv = false;
        draggingHue = false;
    }

    private void syncPickerFromPaint(String paintText) {
        RgbaColor parsed = VehiclePaintColor.parse(paintText);
        if (parsed != null) {
            float[] hsv = PaintColorPickerMath.rgbToHsv(parsed.r(), parsed.g(), parsed.b(), pickerHue);
            pickerHue = hsv[0];
            pickerSat = hsv[1];
            pickerVal = hsv[2];
        }
    }

    private void applyPickerColor() {
        int argb = PaintColorPickerMath.hsvToArgb(pickerHue, pickerSat, pickerVal);
        String hex = PaintColorPickerMath.toHex(argb);
        setActivePaint(hex);
        if (paintField != null) {
            syncingPaintField = true;
            try {
                paintField.setText(hex);
            } finally {
                syncingPaintField = false;
            }
        }
        updateTakeButtonState();
    }

    private boolean handleColorPickerClick(double mouseX, double mouseY) {
        int px = pickerPopupX();
        int py = pickerPopupY();
        int svX = px + PICKER_PAD;
        int svY = py + PICKER_PAD;
        int hueX = svX + PICKER_SV_SIZE + PICKER_GAP;
        int hueY = svY;
        int footerY = svY + PICKER_SV_SIZE + PICKER_GAP;
        int closeX = px + PICKER_W - PICKER_PAD - 12;
        int closeY = footerY + 1;

        if (isInside(mouseX, mouseY, svX, svY, PICKER_SV_SIZE, PICKER_SV_SIZE)) {
            draggingSv = true;
            updateSvFromMouse(mouseX, mouseY);
            return true;
        }
        if (isInside(mouseX, mouseY, hueX, hueY, PICKER_HUE_W, PICKER_SV_SIZE)) {
            draggingHue = true;
            updateHueFromMouse(mouseY);
            return true;
        }
        if (isInside(mouseX, mouseY, closeX, closeY, 12, 12)) {
            playClickSound();
            closeColorPicker();
            return true;
        }
        if (isInside(mouseX, mouseY, px, py, PICKER_W, PICKER_H)) {
            return true;
        }
        if (isInside(mouseX, mouseY, paletteBtnX(), paletteBtnY(), PALETTE_BTN_W, PALETTE_BTN_H)) {
            playClickSound();
            closeColorPicker();
            return true;
        }
        // Clicking outside dismisses the popup and lets the click proceed naturally.
        closeColorPicker();
        return false;
    }

    private void updateSvFromMouse(double mouseX, double mouseY) {
        int svX = pickerPopupX() + PICKER_PAD;
        int svY = pickerPopupY() + PICKER_PAD;
        pickerSat = (float) MathHelper.clamp((mouseX - svX) / (PICKER_SV_SIZE - 1.0), 0.0, 1.0);
        pickerVal = (float) MathHelper.clamp(1.0 - (mouseY - svY) / (PICKER_SV_SIZE - 1.0), 0.0, 1.0);
        applyPickerColor();
    }

    private void updateHueFromMouse(double mouseY) {
        int hueY = pickerPopupY() + PICKER_PAD;
        pickerHue = (float) MathHelper.clamp((mouseY - hueY) / (PICKER_SV_SIZE - 1.0), 0.0, 1.0);
        applyPickerColor();
    }

    private void renderColorPickerPopup(DrawContext context, int mouseX, int mouseY) {
        int px = pickerPopupX();
        int py = pickerPopupY();
        drawVanillaPanel(context, px, py, PICKER_W, PICKER_H);

        int svX = px + PICKER_PAD;
        int svY = py + PICKER_PAD;
        context.fill(svX - 1, svY - 1, svX + PICKER_SV_SIZE + 1, svY + PICKER_SV_SIZE + 1, COLOR_BORDER);
        for (int dx = 0; dx < PICKER_SV_SIZE; dx++) {
            float sat = dx / (float) (PICKER_SV_SIZE - 1);
            int topColor = PaintColorPickerMath.hsvToArgb(pickerHue, sat, 1.0f);
            context.fillGradient(svX + dx, svY, svX + dx + 1, svY + PICKER_SV_SIZE, topColor, 0xFF000000);
        }

        int pickedArgb = PaintColorPickerMath.hsvToArgb(pickerHue, pickerSat, pickerVal);
        int cx = svX + Math.round(pickerSat * (PICKER_SV_SIZE - 1));
        int cy = svY + Math.round((1.0f - pickerVal) * (PICKER_SV_SIZE - 1));
        context.fill(cx - 2, cy - 2, cx + 3, cy + 3, COLOR_BORDER);
        context.fill(cx - 1, cy - 1, cx + 2, cy + 2, COLOR_LIGHT);
        context.fill(cx, cy, cx + 1, cy + 1, pickedArgb);

        int hueX = svX + PICKER_SV_SIZE + PICKER_GAP;
        int hueY = svY;
        context.fill(hueX - 1, hueY - 1, hueX + PICKER_HUE_W + 1, hueY + PICKER_SV_SIZE + 1, COLOR_BORDER);
        int[] hueStops = {
                0xFFFF0000, 0xFFFFFF00, 0xFF00FF00,
                0xFF00FFFF, 0xFF0000FF, 0xFFFF00FF, 0xFFFF0000
        };
        for (int i = 0; i < 6; i++) {
            int y0 = hueY + (i * PICKER_SV_SIZE) / 6;
            int y1 = hueY + ((i + 1) * PICKER_SV_SIZE) / 6;
            context.fillGradient(hueX, y0, hueX + PICKER_HUE_W, y1, hueStops[i], hueStops[i + 1]);
        }
        int hy = hueY + Math.round(pickerHue * (PICKER_SV_SIZE - 1));
        context.fill(hueX - 1, hy - 1, hueX + PICKER_HUE_W + 1, hy + 2, COLOR_BORDER);
        context.fill(hueX, hy, hueX + PICKER_HUE_W, hy + 1, COLOR_LIGHT);

        // Footer: live preview swatch + #rrggbb + close button
        int footerY = svY + PICKER_SV_SIZE + PICKER_GAP;
        context.fill(svX - 1, footerY + 1, svX + 13, footerY + 13, COLOR_BORDER);
        context.fill(svX, footerY + 2, svX + 12, footerY + 12, pickedArgb);

        String hex = PaintColorPickerMath.toHex(pickedArgb);
        context.drawText(textRenderer, hex, svX + 16, footerY + 3, COLOR_TEXT, false);

        int closeX = px + PICKER_W - PICKER_PAD - 12;
        int closeY = footerY + 1;
        boolean closeHover = isInside(mouseX, mouseY, closeX, closeY, 12, 12);
        drawMiniButton(context, closeX, closeY, 12, 12, closeHover, false);
        context.drawText(textRenderer, "x", closeX + 3, closeY + 2, COLOR_TEXT, false);
    }

    private static void drawPaletteButton(DrawContext ctx, int x, int y, int w, int h, boolean hovered, boolean active) {
        drawMiniButton(ctx, x, y, w, h, hovered, active);
        // 2x2 vivid color quadrant icon centered inside the button
        int ix = x + (w - 8) / 2;
        int iy = y + (h - 6) / 2;
        ctx.fill(ix - 1, iy - 1, ix + 9, iy + 7, COLOR_BORDER);
        ctx.fill(ix, iy, ix + 4, iy + 3, 0xFFE03838);
        ctx.fill(ix + 4, iy, ix + 8, iy + 3, 0xFFF2D42E);
        ctx.fill(ix, iy + 3, ix + 4, iy + 6, 0xFF2EB84A);
        ctx.fill(ix + 4, iy + 3, ix + 8, iy + 6, 0xFF2E6CE6);
    }

    private static void drawMiniButton(DrawContext ctx, int x, int y, int w, int h, boolean hovered, boolean pressed) {
        int bg = pressed ? COLOR_CARD : (hovered ? COLOR_CARD_HOVER : COLOR_BG);
        int topLeft = pressed ? COLOR_DARK : COLOR_LIGHT;
        int bottomRight = pressed ? COLOR_LIGHT : COLOR_DARK;
        ctx.fill(x, y, x + w, y + h, COLOR_BORDER);
        ctx.fill(x + 1, y + 1, x + w - 1, y + h - 1, bg);
        ctx.fill(x + 1, y + 1, x + w - 1, y + 2, topLeft);
        ctx.fill(x + 1, y + 1, x + 2, y + h - 1, topLeft);
        ctx.fill(x + 1, y + h - 2, x + w - 1, y + h - 1, bottomRight);
        ctx.fill(x + w - 2, y + 1, x + w - 1, y + h - 1, bottomRight);
    }

    private String trimToWidth(String text, int maxWidth) {
        if (textRenderer.getWidth(text) <= maxWidth) {
            return text;
        }
        String ellipsis = "...";
        int ellipsisW = textRenderer.getWidth(ellipsis);
        return textRenderer.trimToWidth(text, Math.max(0, maxWidth - ellipsisW)) + ellipsis;
    }

    private static String stripPcSuffix(String pcFileName) {
        return pcFileName.toLowerCase(Locale.ROOT).endsWith(".pc")
                ? pcFileName.substring(0, pcFileName.length() - 3)
                : pcFileName;
    }

    private static int toArgb(RgbaColor color) {
        int r = MathHelper.clamp(Math.round(color.r() * 255.0f), 0, 255);
        int g = MathHelper.clamp(Math.round(color.g() * 255.0f), 0, 255);
        int b = MathHelper.clamp(Math.round(color.b() * 255.0f), 0, 255);
        return 0xFF000000 | (r << 16) | (g << 8) | b;
    }

    private static boolean isInside(double mx, double my, int x, int y, int w, int h) {
        return mx >= x && mx < x + w && my >= y && my < y + h;
    }

    private static void playClickSound() {
        MinecraftClient.getInstance().getSoundManager().play(
                PositionedSoundInstance.master(SoundEvents.UI_BUTTON_CLICK, 1.0f));
    }

    public static void drawVanillaPanel(DrawContext ctx, int x, int y, int w, int h) {
        // Classic Minecraft 2px rounded panel corners (matches CreativeInventoryScreen silhouette)
        ctx.fill(x + 2, y - 1, x + w - 2, y, COLOR_BORDER);
        ctx.fill(x + 2, y + h, x + w - 2, y + h + 1, COLOR_BORDER);
        ctx.fill(x - 1, y + 2, x, y + h - 2, COLOR_BORDER);
        ctx.fill(x + w, y + 2, x + w + 1, y + h - 2, COLOR_BORDER);
        // Rounded outer corner pixels
        ctx.fill(x, y, x + 2, y + 1, COLOR_BORDER);
        ctx.fill(x, y, x + 1, y + 2, COLOR_BORDER);
        ctx.fill(x + w - 2, y, x + w, y + 1, COLOR_BORDER);
        ctx.fill(x + w - 1, y, x + w, y + 2, COLOR_BORDER);
        ctx.fill(x, y + h - 1, x + 2, y + h, COLOR_BORDER);
        ctx.fill(x, y + h - 2, x + 1, y + h, COLOR_BORDER);
        ctx.fill(x + w - 2, y + h - 1, x + w, y + h, COLOR_BORDER);
        ctx.fill(x + w - 1, y + h - 2, x + w, y + h, COLOR_BORDER);

        // Main panel body (clipped cleanly inside the rounded border)
        ctx.fill(x + 1, y, x + w - 1, y + h, COLOR_BG);
        ctx.fill(x, y + 1, x + w, y + h - 1, COLOR_BG);

        // Top-left white bevel & bottom-right dark bevel
        ctx.fill(x + 2, y, x + w - 2, y + 2, COLOR_LIGHT);
        ctx.fill(x, y + 2, x + 2, y + h - 2, COLOR_LIGHT);
        ctx.fill(x + 1, y + 1, x + 3, y + 3, COLOR_LIGHT);
        ctx.fill(x + 2, y + h - 2, x + w - 2, y + h, COLOR_DARK);
        ctx.fill(x + w - 2, y + 2, x + w, y + h - 2, COLOR_DARK);
        ctx.fill(x + w - 3, y + h - 3, x + w - 1, y + h - 1, COLOR_DARK);
    }

    private static void drawSubPanel(DrawContext ctx, int x, int y, int w, int h) {
        ctx.fill(x, y, x + w, y + h, 0xFFB8B8B8);
        ctx.fill(x, y, x + w, y + 1, COLOR_DARK);
        ctx.fill(x, y, x + 1, y + h, COLOR_DARK);
        ctx.fill(x, y + h - 1, x + w, y + h, COLOR_LIGHT);
        ctx.fill(x + w - 1, y, x + w, y + h, COLOR_LIGHT);
    }

    private static void drawRecessedWell(DrawContext ctx, int x, int y, int w, int h) {
        ctx.fill(x, y, x + w, y + h, COLOR_WELL);
        ctx.fill(x, y, x + w, y + 1, COLOR_WELL_DARK);
        ctx.fill(x, y, x + 1, y + h, COLOR_WELL_DARK);
        ctx.fill(x, y + h - 1, x + w, y + h, COLOR_LIGHT);
        ctx.fill(x + w - 1, y, x + w, y + h, COLOR_LIGHT);
    }

    private static void drawCard(DrawContext ctx, int x, int y, int w, int h, boolean hovered, boolean selected) {
        int fill = selected ? COLOR_SELECTED : (hovered ? COLOR_CARD_HOVER : COLOR_CARD);
        ctx.fill(x, y, x + w, y + h, fill);
        ctx.fill(x, y, x + w, y + 1, hovered ? COLOR_LIGHT : 0xFFD8D8D8);
        ctx.fill(x, y, x + 1, y + h, hovered ? COLOR_LIGHT : 0xFFD8D8D8);
        ctx.fill(x, y + h - 1, x + w, y + h, COLOR_DARK);
        ctx.fill(x + w - 1, y, x + w, y + h, COLOR_DARK);
    }

    private static void drawScrollbar(DrawContext ctx, int x, int y, int w, int h, double scroll, double maxScroll) {
        drawRecessedWell(ctx, x, y, w, h);
        int thumbW = Math.min(12, w - 2);
        int thumbH = 15;
        int trackH = Math.max(1, h - 2 - thumbH);
        int thumbX = x + (w - thumbW) / 2;
        int thumbY = y + 1 + (maxScroll <= 0 ? 0 : (int) Math.round((scroll / maxScroll) * trackH));
        Identifier sprite = maxScroll > 0 ? SCROLLER_TEXTURE : SCROLLER_DISABLED_TEXTURE;
        ctx.drawGuiTexture(sprite, thumbX, thumbY, thumbW, thumbH);
    }
}
