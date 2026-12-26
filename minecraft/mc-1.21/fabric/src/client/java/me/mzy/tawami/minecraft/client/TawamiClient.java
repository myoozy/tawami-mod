package me.mzy.tawami.minecraft.client;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.assets.material.RgbaColor;
import me.mzy.tawami.assets.material.VehiclePaintColor;
import me.mzy.tawami.assets.vehicle.AssetScanner;
import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import me.mzy.tawami.minecraft.client.command.ClientVehicleCommands;
import me.mzy.tawami.minecraft.client.hud.ClientVehicleHudRenderer;
import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.minecraft.client.config.TawamiConfigManager;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.minecraft.client.debug.PhysicsTraceController;
import me.mzy.tawami.minecraft.client.physics.ClientPhysicsLoop;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.minecraft.client.render.LatchDebugRenderer;
import me.mzy.tawami.minecraft.client.render.PhysicsVehicleRenderer;
import me.mzy.tawami.minecraft.client.render.VehicleTextureUploader;
import me.mzy.tawami.minecraft.client.ui.VehicleThumbnailCache;
import me.mzy.tawami.minecraft.item.VehicleSpawnerItem;
import me.mzy.tawami.simulation.physics.AsyncPhysicsScheduler;
import me.mzy.tawami.simulation.physics.PhysicsWorld;

import net.fabricmc.api.ClientModInitializer;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientLifecycleEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.fabricmc.fabric.api.client.rendering.v1.ColorProviderRegistry;
import net.fabricmc.fabric.api.client.rendering.v1.EntityRendererRegistry;
import net.fabricmc.loader.api.FabricLoader;
import net.minecraft.client.MinecraftClient;
import net.minecraft.text.Text;

import java.io.File;

public class TawamiClient implements ClientModInitializer {
	public static final PhysicsWorld PHYSICS_WORLD = new PhysicsWorld(new me.mzy.tawami.minecraft.client.minecraft.MinecraftPhysicsHost());
	public static final AsyncPhysicsScheduler PHYSICS_SCHEDULER = new AsyncPhysicsScheduler(PHYSICS_WORLD);
	public static final File GAME_DIR = FabricLoader.getInstance().getGameDir().toFile();
	private static VehicleCatalog vehicleCatalog = VehicleCatalog.scan(java.util.List.of());
	private static final VehicleThumbnailCache THUMBNAIL_CACHE = new VehicleThumbnailCache();

	public static VehicleCatalog vehicleCatalog() {
		return vehicleCatalog;
	}

	public static VehicleThumbnailCache thumbnailCache() {
		return THUMBNAIL_CACHE;
	}

	@Override
	public void onInitializeClient() {

		if (PHYSICS_WORLD.delayedContactsEnabled()) {
			Tawami.LOGGER.warn("Rejected delayed soft-contact stage enabled; both the original implementation and "
					+ "geometry repairs failed in-game acceptance. Optimization stopped; use only for reproduction.");
		}

		// 加载配置文件，确定资产根列表并确保目录存在
		TawamiConfig config = TawamiConfigManager.initialize(
				FabricLoader.getInstance().getConfigDir(), GAME_DIR);
		PhysicsTraceController traceController = new PhysicsTraceController(
				PHYSICS_WORLD, config.diagnostics,
				FabricLoader.getInstance().getGameDir().resolve("tawami-traces"));
		VehicleInputHandler inputHandler = new VehicleInputHandler(config.input);
		AssetScanner.INSTANCE.configure(config.policy());
        me.mzy.tawami.assets.vehicle.ConflictReporter.INSTANCE.setChatSink(message -> {
            MinecraftClient client = MinecraftClient.getInstance();
            client.execute(() -> {
                if (client.player != null) client.player.sendMessage(Text.literal(message), false);
            });
        });
		for (File root : TawamiConfigManager.assetRoots()) {
			if (!root.exists()) root.mkdirs();
		}
		vehicleCatalog = VehicleCatalog.scan(TawamiConfigManager.assetRoots());
		ClientVehicleCommands.register(vehicleCatalog);

		ClientVehicleManager.initRenderHooks(); // 初始化渲染
		EntityRendererRegistry.register(Tawami.PHYSICS_VEHICLE_ENTITY, PhysicsVehicleRenderer::new);
		ColorProviderRegistry.ITEM.register((stack, tintIndex) -> {
			if (tintIndex != 0) {
				return 0xFFFFFFFF;
			}
			RgbaColor paint = VehiclePaintColor.parse(VehicleSpawnerItem.getPaintColor(stack));
			if (paint == null) {
				return 0xFFD63A34;
			}
			int r = Math.max(0, Math.min(255, Math.round(paint.r() * 255.0f)));
			int g = Math.max(0, Math.min(255, Math.round(paint.g() * 255.0f)));
			int b = Math.max(0, Math.min(255, Math.round(paint.b() * 255.0f)));
			return 0xFF000000 | (r << 16) | (g << 8) | b;
		}, Tawami.VEHICLE_SPAWNER_ITEM);

		// Stop CPU physics before closing render-thread-owned resources.
		ClientLifecycleEvents.CLIENT_STOPPING.register(client -> {
			PHYSICS_SCHEDULER.close();
			PHYSICS_WORLD.closeEventTrace();
			VehicleTextureUploader.INSTANCE.closeFromAnyThread();
			THUMBNAIL_CACHE.close();
		});

		ClientPhysicsLoop physicsLoop = new ClientPhysicsLoop(
				PHYSICS_WORLD, PHYSICS_SCHEDULER, inputHandler, traceController);
		ClientTickEvents.START_CLIENT_TICK.register(physicsLoop::tick);
		ClientVehicleHudRenderer.register();
		BeamDebugRenderer.register();
		LatchDebugRenderer.register();
	}
}
