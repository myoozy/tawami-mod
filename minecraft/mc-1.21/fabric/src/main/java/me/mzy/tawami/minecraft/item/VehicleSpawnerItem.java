package me.mzy.tawami.minecraft.item;

import me.mzy.tawami.assets.material.VehiclePaintColor;
import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.entity.PhysicsVehicleEntity;
import net.minecraft.component.DataComponentTypes;
import net.minecraft.component.type.NbtComponent;
import net.minecraft.entity.player.PlayerEntity;
import net.minecraft.item.Item;
import net.minecraft.item.ItemStack;
import net.minecraft.item.ItemUsageContext;
import net.minecraft.item.tooltip.TooltipType;
import net.minecraft.nbt.NbtCompound;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.text.Text;
import net.minecraft.util.ActionResult;
import net.minecraft.util.Formatting;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.World;

import java.util.List;

/**
 * Generic vehicle spawner item whose target vehicle, optional {@code .pc}
 * configuration and optional paint color are stored in {@link DataComponentTypes#CUSTOM_DATA}.
 *
 * <p>Obtained from the client vehicle picker tab in Creative mode and placed
 * onto the ground via right-click, matching vanilla Minecraft item ergonomics
 * without polluting server-side item registries with client-local vehicle packs.
 */
public class VehicleSpawnerItem extends Item {
    private static final String KEY_VEHICLE = "VehicleName";
    private static final String KEY_PC = "PcFileName";
    private static final String KEY_PAINT = "PaintColor";

    public VehicleSpawnerItem(Settings settings) {
        super(settings);
    }

    public static ItemStack createStack(String vehicleName, String pcFileName, String paintColor) {
        ItemStack stack = new ItemStack(Tawami.VEHICLE_SPAWNER_ITEM);
        NbtCompound nbt = new NbtCompound();
        nbt.putString(KEY_VEHICLE, vehicleName == null ? "" : vehicleName.trim());
        nbt.putString(KEY_PC, pcFileName == null ? "" : pcFileName.trim());
        nbt.putString(KEY_PAINT, paintColor == null ? "" : paintColor.trim());
        stack.set(DataComponentTypes.CUSTOM_DATA, NbtComponent.of(nbt));
        return stack;
    }

    public static String getVehicleName(ItemStack stack) {
        NbtCompound nbt = readNbt(stack);
        return nbt == null ? "" : nbt.getString(KEY_VEHICLE);
    }

    public static String getPcFileName(ItemStack stack) {
        NbtCompound nbt = readNbt(stack);
        return nbt == null ? "" : nbt.getString(KEY_PC);
    }

    public static String getPaintColor(ItemStack stack) {
        NbtCompound nbt = readNbt(stack);
        return nbt == null ? "" : nbt.getString(KEY_PAINT);
    }

    private static NbtCompound readNbt(ItemStack stack) {
        if (stack == null || stack.isEmpty()) {
            return null;
        }
        NbtComponent component = stack.get(DataComponentTypes.CUSTOM_DATA);
        return component == null ? null : component.copyNbt();
    }

    @Override
    public Text getName(ItemStack stack) {
        String vehicle = getVehicleName(stack);
        if (vehicle.isEmpty()) {
            return super.getName(stack);
        }
        String pc = getPcFileName(stack);
        if (pc.isEmpty()) {
            return Text.literal(vehicle);
        }
        String label = pc.toLowerCase(java.util.Locale.ROOT).endsWith(".pc")
                ? pc.substring(0, pc.length() - 3)
                : pc;
        return Text.literal(vehicle + " (" + label + ")");
    }

    @Override
    public void appendTooltip(ItemStack stack, TooltipContext context, List<Text> tooltip, TooltipType type) {
        String vehicle = getVehicleName(stack);
        if (vehicle.isEmpty()) {
            tooltip.add(Text.translatable("item.tawami.vehicle_spawner.empty").formatted(Formatting.GRAY));
            return;
        }
        String pc = getPcFileName(stack);
        String paint = getPaintColor(stack);
        tooltip.add(Text.translatable("item.tawami.vehicle_spawner.config",
                pc.isEmpty() ? Text.translatable("gui.tawami.vehicles.default_config") : Text.literal(pc))
                .formatted(Formatting.GRAY));
        if (!paint.isEmpty()) {
            tooltip.add(Text.translatable("item.tawami.vehicle_spawner.paint", paint)
                    .formatted(Formatting.GRAY));
        }
        tooltip.add(Text.translatable("item.tawami.vehicle_spawner.use_hint").formatted(Formatting.DARK_GRAY));
    }

    @Override
    public ActionResult useOnBlock(ItemUsageContext context) {
        ItemStack stack = context.getStack();
        String rootName = getVehicleName(stack).trim();
        if (rootName.isEmpty()) {
            return ActionResult.PASS;
        }
        World world = context.getWorld();
        if (world.isClient) {
            return ActionResult.SUCCESS;
        }

        PlayerEntity player = context.getPlayer();
        String pcFile = getPcFileName(stack).trim();
        String paintRaw = getPaintColor(stack).trim();
        if (!Tawami.isSafeAssetName(rootName, 128) || (!pcFile.isEmpty() && !Tawami.isSafeAssetName(pcFile, 256))) {
            if (player != null) {
                player.sendMessage(Text.literal("Invalid vehicle or PC file name"), false);
            }
            return ActionResult.FAIL;
        }
        String canonicalColor = VehiclePaintColor.canonical(paintRaw);
        if (canonicalColor == null) {
            if (player != null) {
                player.sendMessage(Text.literal("Invalid paint color '" + paintRaw
                        + "'. Use a color name or #RRGGBB."), false);
            }
            return ActionResult.FAIL;
        }

        Vec3d hit = context.getHitPos();
        float yaw = player != null ? player.getYaw() : 0.0f;
        PhysicsVehicleEntity vehicle = new PhysicsVehicleEntity(Tawami.PHYSICS_VEHICLE_ENTITY, world);
        vehicle.setSetupConfig(rootName, pcFile, canonicalColor);
        vehicle.refreshPositionAndAngles(hit.x, hit.y + 0.5, hit.z, yaw, 0.0f);
        world.spawnEntity(vehicle);

        if (player instanceof ServerPlayerEntity serverPlayer) {
            String configMessage = pcFile.isEmpty() ? "default parts" : "Config: " + pcFile;
            String colorMessage = canonicalColor.isEmpty() ? "" : ", Paint: " + canonicalColor;
            serverPlayer.sendMessage(
                    Text.literal("🚗 Vehicle spawned: " + rootName + " (" + configMessage + colorMessage + ")"),
                    false);
        }
        if (player != null && !player.getAbilities().creativeMode) {
            stack.decrement(1);
        }
        return ActionResult.CONSUME;
    }
}
