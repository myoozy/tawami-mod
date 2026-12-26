package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.client.TawamiClient;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.font.TextRenderer;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.gui.screen.Screen;
import net.minecraft.client.sound.PositionedSoundInstance;
import net.minecraft.item.ItemStack;
import net.minecraft.sound.SoundEvents;
import net.minecraft.text.Text;

/**
 * Shared right-edge Tawami tab geometry, rendering and click handling used by
 * Creative Inventory, Survival Inventory and {@link VehiclePickerScreen}.
 */
public final class InventoryVehicleTabHelper {
    public static final int TAB_W = 26;
    public static final int TAB_H = 26;
    private static final ItemStack TAB_ICON = new ItemStack(Tawami.VEHICLE_SPAWNER_ITEM);

    private InventoryVehicleTabHelper() {
    }

    public static int tabX(int panelX, int panelW) {
        return panelX + panelW - 2;
    }

    public static int tabY(int panelY) {
        return panelY + 6;
    }

    public static boolean isOverTab(double mouseX, double mouseY, int panelX, int panelY, int panelW) {
        int tx = tabX(panelX, panelW);
        int ty = tabY(panelY);
        return mouseX >= tx && mouseX < tx + TAB_W && mouseY >= ty && mouseY < ty + TAB_H;
    }

    public static void drawRightSideTabBackground(DrawContext context, int tx, int ty, boolean hovered) {
        int bg = hovered ? 0xFFB6B6B6 : 0xFF9E9E9E;
        int topBevel = hovered ? 0xFFD8D8D8 : 0xFFB8B8B8;

        // Rounded vanilla-style right-edge tab (outer right corners rounded by 1px).
        context.fill(tx, ty - 1, tx + TAB_W, ty, 0xFF000000);
        context.fill(tx, ty + TAB_H, tx + TAB_W, ty + TAB_H + 1, 0xFF000000);
        context.fill(tx + TAB_W, ty, tx + TAB_W + 1, ty + TAB_H, 0xFF000000);
        context.fill(tx, ty, tx + TAB_W, ty + TAB_H, bg);
        context.fill(tx, ty, tx + TAB_W - 1, ty + 1, topBevel);
        context.fill(tx, ty, tx + 1, ty + TAB_H, 0xFF555555);
        context.fill(tx, ty + TAB_H - 1, tx + TAB_W - 1, ty + TAB_H, 0xFF555555);
        context.fill(tx + TAB_W - 1, ty + 1, tx + TAB_W, ty + TAB_H - 1, 0xFF555555);
    }

    public static void renderInventoryTab(DrawContext context, TextRenderer textRenderer,
                                          int mouseX, int mouseY, int panelX, int panelY, int panelW) {
        int tx = tabX(panelX, panelW);
        int ty = tabY(panelY);
        boolean hovered = isOverTab(mouseX, mouseY, panelX, panelY, panelW);
        drawRightSideTabBackground(context, tx, ty, hovered);
        context.drawItem(TAB_ICON, tx + 5, ty + 5);
        if (hovered) {
            context.drawTooltip(textRenderer, Text.translatable("gui.tawami.vehicles.tab"), mouseX, mouseY);
        }
    }

    public static boolean handleInventoryTabClick(double mouseX, double mouseY, int button,
                                                  int panelX, int panelY, int panelW, int panelH,
                                                  Screen parentScreen, boolean creativeParent) {
        if (button != 0 || !isOverTab(mouseX, mouseY, panelX, panelY, panelW)) {
            return false;
        }
        MinecraftClient client = MinecraftClient.getInstance();
        client.getSoundManager().play(PositionedSoundInstance.master(SoundEvents.UI_BUTTON_CLICK, 1.0f));
        client.setScreen(new VehiclePickerScreen(
                TawamiClient.vehicleCatalog(),
                TawamiClient.thumbnailCache(),
                parentScreen,
                panelW,
                panelH,
                creativeParent));
        return true;
    }
}
