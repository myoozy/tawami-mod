package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.assets.vehicle.ResolvedEntry;
import me.mzy.tawami.minecraft.Tawami;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.texture.NativeImage;
import net.minecraft.client.texture.NativeImageBackedTexture;
import net.minecraft.util.Identifier;

import javax.imageio.ImageIO;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.image.BufferedImage;
import java.io.ByteArrayInputStream;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Asynchronous client-side cache for vehicle/config preview thumbnails read
 * directly from configured asset folders and zip archives.
 */
public final class VehicleThumbnailCache {
    private static final int MAX_WIDTH = 256;
    private static final int MAX_HEIGHT = 160;

    public record Thumbnail(Identifier textureId, int width, int height) {
    }

    private final Map<String, Thumbnail> loaded = new ConcurrentHashMap<>();
    private final Set<String> pendingOrFailed = ConcurrentHashMap.newKeySet();
    private final AtomicInteger nextId = new AtomicInteger();
    private final ExecutorService loader = Executors.newSingleThreadExecutor(runnable -> {
        Thread thread = new Thread(runnable, "tawami-thumbnail-loader");
        thread.setDaemon(true);
        return thread;
    });
    private volatile boolean closed;

    /**
     * Returns the cached thumbnail texture if ready, or schedules an async load
     * and returns null for the current frame.
     */
    public Thumbnail getOrRequest(ResolvedEntry entry) {
        if (closed || entry == null) {
            return null;
        }
        String key = entry.sourceAddress();
        Thumbnail existing = loaded.get(key);
        if (existing != null) {
            return existing;
        }
        if (!pendingOrFailed.add(key)) {
            return null;
        }
        loader.submit(() -> decodeAndScheduleUpload(key, entry));
        return null;
    }

    private void decodeAndScheduleUpload(String key, ResolvedEntry entry) {
        if (closed) {
            return;
        }
        NativeImage image = null;
        try {
            byte[] bytes = entry.readBytes();
            image = decodeScaledNativeImage(bytes);
            if (image == null || closed) {
                if (image != null) {
                    image.close();
                }
                return;
            }
            NativeImage ready = image;
            int width = ready.getWidth();
            int height = ready.getHeight();
            MinecraftClient client = MinecraftClient.getInstance();
            client.execute(() -> {
                if (closed) {
                    ready.close();
                    return;
                }
                Identifier id = Identifier.of(Tawami.MOD_ID, "vehicle_thumb/" + nextId.incrementAndGet());
                NativeImageBackedTexture texture = new NativeImageBackedTexture(ready);
                client.getTextureManager().registerTexture(id, texture);
                loaded.put(key, new Thumbnail(id, width, height));
            });
        } catch (Exception e) {
            if (image != null) {
                image.close();
            }
            Tawami.LOGGER.debug("Failed to load vehicle thumbnail {}: {}", key, e.getMessage());
        }
    }

    static NativeImage decodeScaledNativeImage(byte[] bytes) throws Exception {
        if (bytes == null || bytes.length == 0) {
            return null;
        }
        BufferedImage source = ImageIO.read(new ByteArrayInputStream(bytes));
        if (source == null || source.getWidth() <= 0 || source.getHeight() <= 0) {
            return null;
        }
        int srcW = source.getWidth();
        int srcH = source.getHeight();
        double scale = Math.min(1.0, Math.min((double) MAX_WIDTH / srcW, (double) MAX_HEIGHT / srcH));
        int dstW = Math.max(1, (int) Math.round(srcW * scale));
        int dstH = Math.max(1, (int) Math.round(srcH * scale));

        BufferedImage scaled = new BufferedImage(dstW, dstH, BufferedImage.TYPE_INT_ARGB);
        Graphics2D g = scaled.createGraphics();
        try {
            g.setRenderingHint(RenderingHints.KEY_INTERPOLATION, RenderingHints.VALUE_INTERPOLATION_BILINEAR);
            g.setRenderingHint(RenderingHints.KEY_RENDERING, RenderingHints.VALUE_RENDER_QUALITY);
            g.drawImage(source, 0, 0, dstW, dstH, null);
        } finally {
            g.dispose();
        }

        NativeImage nativeImage = new NativeImage(dstW, dstH, false);
        for (int y = 0; y < dstH; y++) {
            for (int x = 0; x < dstW; x++) {
                int argb = scaled.getRGB(x, y);
                int a = (argb >>> 24) & 0xFF;
                int r = (argb >>> 16) & 0xFF;
                int gVal = (argb >>> 8) & 0xFF;
                int b = argb & 0xFF;
                // NativeImage uses ABGR byte order.
                int abgr = (a << 24) | (b << 16) | (gVal << 8) | r;
                nativeImage.setColor(x, y, abgr);
            }
        }
        return nativeImage;
    }

    public void close() {
        closed = true;
        loader.shutdownNow();
        MinecraftClient client = MinecraftClient.getInstance();
        if (client != null) {
            client.execute(() -> {
                for (Thumbnail thumb : loaded.values()) {
                    client.getTextureManager().destroyTexture(thumb.textureId());
                }
                loaded.clear();
            });
        }
    }
}
