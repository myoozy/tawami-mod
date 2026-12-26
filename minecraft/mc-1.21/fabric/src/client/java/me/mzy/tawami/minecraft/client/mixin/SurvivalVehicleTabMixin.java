package me.mzy.tawami.minecraft.client.mixin;

import me.mzy.tawami.minecraft.client.ui.InventoryVehicleTabHelper;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.gui.screen.ingame.AbstractInventoryScreen;
import net.minecraft.client.gui.screen.ingame.InventoryScreen;
import net.minecraft.entity.player.PlayerInventory;
import net.minecraft.screen.PlayerScreenHandler;
import net.minecraft.text.Text;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

/** Adds the Tawami Vehicles tab to the right edge of the Survival Inventory screen. */
@Mixin(InventoryScreen.class)
public abstract class SurvivalVehicleTabMixin extends AbstractInventoryScreen<PlayerScreenHandler> {
    protected SurvivalVehicleTabMixin(PlayerScreenHandler screenHandler,
                                      PlayerInventory playerInventory, Text text) {
        super(screenHandler, playerInventory, text);
    }

    @Inject(method = "render", at = @At("TAIL"))
    private void tawami$renderSurvivalVehicleTab(DrawContext context, int mouseX, int mouseY, float delta, CallbackInfo ci) {
        InventoryVehicleTabHelper.renderInventoryTab(
                context, this.textRenderer, mouseX, mouseY, this.x, this.y, this.backgroundWidth);
    }

    @Inject(method = "mouseClicked", at = @At("HEAD"), cancellable = true)
    private void tawami$clickSurvivalVehicleTab(double mouseX, double mouseY, int button, CallbackInfoReturnable<Boolean> cir) {
        if (InventoryVehicleTabHelper.handleInventoryTabClick(
                mouseX, mouseY, button, this.x, this.y, this.backgroundWidth, this.backgroundHeight,
                (InventoryScreen) (Object) this, false)) {
            cir.setReturnValue(true);
        }
    }
}
