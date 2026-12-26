package me.mzy.tawami.minecraft.client.mixin;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.client.TawamiClient;
import me.mzy.tawami.minecraft.client.ui.VehiclePickerScreen;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.gui.screen.ingame.AbstractInventoryScreen;
import net.minecraft.client.gui.screen.ingame.InventoryScreen;
import net.minecraft.client.sound.PositionedSoundInstance;
import net.minecraft.entity.player.PlayerInventory;
import net.minecraft.item.ItemStack;
import net.minecraft.screen.PlayerScreenHandler;
import net.minecraft.sound.SoundEvents;
import net.minecraft.text.Text;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

/**
 * Adds the same vanilla-styled Tawami Vehicles tab to the right edge of the
 * Survival Inventory screen, aligned to {@link InventoryScreen} dimensions.
 */
@Mixin(InventoryScreen.class)
public abstract class SurvivalVehicleTabMixin extends AbstractInventoryScreen<PlayerScreenHandler> {
    @Unique
    private static final int TAWAMI_TAB_W = 26;
    @Unique
    private static final int TAWAMI_TAB_H = 26;
    @Unique
    private static final ItemStack TAWAMI_TAB_ICON = new ItemStack(Tawami.VEHICLE_SPAWNER_ITEM);

    protected SurvivalVehicleTabMixin(PlayerScreenHandler screenHandler,
                                      PlayerInventory playerInventory, Text text) {
        super(screenHandler, playerInventory, text);
    }

    @Unique
    private int tawamiTabX() {
        return this.x + this.backgroundWidth - 2;
    }

    @Unique
    private int tawamiTabY() {
        return this.y + 6;
    }

    @Unique
    private boolean isOverTawamiTab(double mouseX, double mouseY) {
        int tx = tawamiTabX();
        int ty = tawamiTabY();
        return mouseX >= tx && mouseX < tx + TAWAMI_TAB_W && mouseY >= ty && mouseY < ty + TAWAMI_TAB_H;
    }

    @Inject(method = "render", at = @At("TAIL"))
    private void tawami$renderSurvivalVehicleTab(DrawContext context, int mouseX, int mouseY, float delta, CallbackInfo ci) {
        int tx = tawamiTabX();
        int ty = tawamiTabY();
        boolean hovered = isOverTawamiTab(mouseX, mouseY);
        int bg = hovered ? 0xFFB6B6B6 : 0xFF9E9E9E;
        int topBevel = hovered ? 0xFFD8D8D8 : 0xFFB8B8B8;

        context.fill(tx, ty - 1, tx + TAWAMI_TAB_W, ty, 0xFF000000);
        context.fill(tx, ty + TAWAMI_TAB_H, tx + TAWAMI_TAB_W, ty + TAWAMI_TAB_H + 1, 0xFF000000);
        context.fill(tx + TAWAMI_TAB_W, ty, tx + TAWAMI_TAB_W + 1, ty + TAWAMI_TAB_H, 0xFF000000);
        context.fill(tx, ty, tx + TAWAMI_TAB_W, ty + TAWAMI_TAB_H, bg);
        context.fill(tx, ty, tx + TAWAMI_TAB_W - 1, ty + 1, topBevel);
        context.fill(tx, ty, tx + 1, ty + TAWAMI_TAB_H, 0xFF555555);
        context.fill(tx, ty + TAWAMI_TAB_H - 1, tx + TAWAMI_TAB_W - 1, ty + TAWAMI_TAB_H, 0xFF555555);
        context.fill(tx + TAWAMI_TAB_W - 1, ty + 1, tx + TAWAMI_TAB_W, ty + TAWAMI_TAB_H - 1, 0xFF555555);
        context.drawItem(TAWAMI_TAB_ICON, tx + 5, ty + 5);

        if (hovered) {
            context.drawTooltip(this.textRenderer, Text.translatable("gui.tawami.vehicles.tab"), mouseX, mouseY);
        }
    }

    @Inject(method = "mouseClicked", at = @At("HEAD"), cancellable = true)
    private void tawami$clickSurvivalVehicleTab(double mouseX, double mouseY, int button, CallbackInfoReturnable<Boolean> cir) {
        if (button == 0 && isOverTawamiTab(mouseX, mouseY)) {
            MinecraftClient client = MinecraftClient.getInstance();
            client.getSoundManager().play(PositionedSoundInstance.master(SoundEvents.UI_BUTTON_CLICK, 1.0f));
            client.setScreen(new VehiclePickerScreen(
                    TawamiClient.vehicleCatalog(),
                    TawamiClient.thumbnailCache(),
                    (InventoryScreen) (Object) this,
                    this.backgroundWidth,
                    this.backgroundHeight,
                    false));
            cir.setReturnValue(true);
        }
    }
}
