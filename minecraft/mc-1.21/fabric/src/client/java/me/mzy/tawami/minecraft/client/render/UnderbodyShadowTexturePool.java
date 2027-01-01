package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.visuals.render.UnderbodyShadowRasterizer;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.texture.NativeImage;
import net.minecraft.client.texture.NativeImageBackedTexture;
import net.minecraft.util.Identifier;
import org.lwjgl.opengl.GL11;
import org.lwjgl.opengl.GL12;

/**
 * Fixed-capacity pool of dynamic {@link NativeImageBackedTexture} slots for
 * per-island underbody AO decals.
 *
 * <p>Each visible {@code (entityId, islandId)} pair owns a dedicated
 * {@link Identifier} for the duration of the frame so deferred
 * {@code VertexConsumerProvider} batching never overwrites one island's shadow
 * with another's. Slots persist across frames via LRU eviction, allowing static
 * or parked islands to skip both CPU rasterization and GPU uploads completely.</p>
 */
public final class UnderbodyShadowTexturePool {

    static final int MAX_SLOTS = 24;
    /** Minimum interval between rebakes of an already-baked island (50 ms = 20 Hz). */
    static final long REBAKE_INTERVAL_NANOS = 50_000_000L;

    public static final class Slot {
        public final Identifier textureId;
        private NativeImageBackedTexture texture;
        private long ownerKey = Long.MIN_VALUE;
        private long lastUsedFrame = -1L;
        private long lastBakeNanos = 0L;
        private final UnderbodyShadowRasterizer.ShapeSnapshot bakedSnapshot =
                new UnderbodyShadowRasterizer.ShapeSnapshot();
        private int bakedRepairRevision = -1;
        private boolean hasValidPixels = false;

        Slot(int index) {
            this.textureId = Identifier.of(Tawami.MOD_ID, "dynamic/underbody_shadow_" + index);
        }

        public boolean hasValidPixels() {
            return hasValidPixels;
        }

        public boolean needsBake(UnderbodyShadowRasterizer.IslandFrame frame, int repairRevision, long nowNanos) {
            if (!hasValidPixels || bakedRepairRevision != repairRevision) {
                return true;
            }
            if ((nowNanos - lastBakeNanos) < REBAKE_INTERVAL_NANOS) {
                return false;
            }
            return frame.exceedsTexelTolerance(bakedSnapshot);
        }

        public void uploadPixels(
                int[] abgrPixels,
                UnderbodyShadowRasterizer.IslandFrame frame,
                int repairRevision,
                long nowNanos
        ) {
            ensureTextureRegistered();
            NativeImage image = texture.getImage();
            if (image == null) {
                return;
            }
            int width = UnderbodyShadowRasterizer.TEX_WIDTH;
            int height = UnderbodyShadowRasterizer.TEX_HEIGHT;
            for (int y = 0; y < height; y++) {
                int row = y * width;
                for (int x = 0; x < width; x++) {
                    image.setColor(x, y, abgrPixels[row + x]);
                }
            }
            texture.upload();
            frame.copySnapshotTo(this.bakedSnapshot);
            this.bakedRepairRevision = repairRevision;
            this.lastBakeNanos = nowNanos;
            this.hasValidPixels = true;
        }

        void assignOwner(long key, long frameSequence) {
            if (this.ownerKey != key) {
                this.ownerKey = key;
                this.hasValidPixels = false;
                this.bakedRepairRevision = -1;
                this.bakedSnapshot.invalidate();
            }
            this.lastUsedFrame = frameSequence;
        }

        void resetOwner() {
            this.ownerKey = Long.MIN_VALUE;
            this.lastUsedFrame = -1L;
            this.hasValidPixels = false;
            this.bakedRepairRevision = -1;
            this.bakedSnapshot.invalidate();
        }

        private void ensureTextureRegistered() {
            if (texture != null) {
                return;
            }
            texture = new NativeImageBackedTexture(
                    UnderbodyShadowRasterizer.TEX_WIDTH,
                    UnderbodyShadowRasterizer.TEX_HEIGHT,
                    false
            );
            registerDecal(textureId, texture);
        }
    }

    static void registerDecal(Identifier id, NativeImageBackedTexture texture) {
        texture.setFilter(true, false);
        texture.bindTexture();
        // Outside the projection sample the transparent border instead of tiling.
        GL11.glTexParameteri(GL11.GL_TEXTURE_2D, GL11.GL_TEXTURE_WRAP_S, GL12.GL_CLAMP_TO_EDGE);
        GL11.glTexParameteri(GL11.GL_TEXTURE_2D, GL11.GL_TEXTURE_WRAP_T, GL12.GL_CLAMP_TO_EDGE);
        MinecraftClient.getInstance().getTextureManager().registerTexture(id, texture);
    }

    private final Slot[] slots = new Slot[MAX_SLOTS];

    public UnderbodyShadowTexturePool() {
        for (int i = 0; i < MAX_SLOTS; i++) {
            slots[i] = new Slot(i);
        }
    }

    /**
     * Acquires a persistent slot for {@code (entityId, islandId)} on the given
     * render frame. Returns {@code null} only if all {@link #MAX_SLOTS} slots
     * are already occupied by other islands in the exact same frame.
     */
    public Slot acquire(int entityId, int islandId, long frameSequence) {
        long key = (((long) entityId) << 32) ^ (islandId & 0xFFFFFFFFL);
        Slot lru = null;
        for (Slot slot : slots) {
            if (slot.ownerKey == key) {
                slot.lastUsedFrame = frameSequence;
                return slot;
            }
            // Never evict a slot already used during this frame, or batched draws would collide.
            if (slot.lastUsedFrame != frameSequence) {
                if (lru == null || slot.lastUsedFrame < lru.lastUsedFrame) {
                    lru = slot;
                }
            }
        }
        if (lru == null) {
            return null;
        }
        lru.assignOwner(key, frameSequence);
        return lru;
    }

    /** Clears slot ownership (e.g. on world unload) while keeping registered GL textures reusable. */
    public void resetOwners() {
        for (Slot slot : slots) {
            slot.resetOwner();
        }
    }
}
