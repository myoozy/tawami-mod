package me.mzy.tawami.minecraft.client.mixin;

import me.mzy.tawami.minecraft.client.hud.ClientVehicleHudRenderer;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.gui.hud.InGameHud;
import net.minecraft.client.render.RenderTickCounter;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/** Replaces the vanilla experience bar and level while riding a Tawami vehicle. */
@Mixin(InGameHud.class)
public abstract class VehicleExperienceHudMixin {
    @Inject(method = "renderExperienceBar", at = @At("HEAD"), cancellable = true)
    private void tawami$hideExperienceBar(DrawContext context, int x, CallbackInfo ci) {
        if (ClientVehicleHudRenderer.isRidingVehicle(MinecraftClient.getInstance())) {
            ci.cancel();
        }
    }

    @Inject(method = "renderExperienceLevel", at = @At("HEAD"), cancellable = true)
    private void tawami$hideExperienceLevel(DrawContext context, RenderTickCounter tickCounter, CallbackInfo ci) {
        if (ClientVehicleHudRenderer.isRidingVehicle(MinecraftClient.getInstance())) {
            ci.cancel();
        }
    }
}
