package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.Tawami;
import net.minecraft.client.texture.NativeImage;
import net.minecraft.client.texture.NativeImageBackedTexture;
import net.minecraft.util.Identifier;

/**
 * Fixed-capacity LRU pool of dynamic {@code 128x128} composite headlight cookie
 * textures, reusing {@link UnderbodyShadowTexturePool#registerDecal}.
 *
 * <p>Textures are only rebaked when a cluster's active lamp signature changes
 * (toggle, high/low switch, fog, or crash deformation), so steady-state driving
 * pays zero texture bake or GPU upload cost.</p>
 */
final class VehicleLightCookiePool {
    static final int TEX_SIZE = VehicleLightParams.COOKIE_TEX_SIZE;
    static final int MAX_SLOTS = VehicleLightParams.COOKIE_POOL_SLOTS;

    static final class Slot {
        final Identifier eyesId;
        final Identifier shadowId;
        private NativeImageBackedTexture eyesTex;
        private NativeImageBackedTexture shadowTex;
        long ownerKey = Long.MIN_VALUE;
        long lastUsedFrame = -1L;
        long bakedSignature = Long.MIN_VALUE;
        boolean valid;

        Slot(int index) {
            this.eyesId = Identifier.of(Tawami.MOD_ID, "dynamic/light_cluster_eyes_" + index);
            this.shadowId = Identifier.of(Tawami.MOD_ID, "dynamic/light_cluster_shadow_" + index);
        }

        void ensureUploaded(VehicleLightClusterer.Cluster cluster, int[] eyesScratch, int[] shadowScratch) {
            if (valid && bakedSignature == cluster.signature) {
                return;
            }
            if (eyesTex == null) {
                eyesTex = new NativeImageBackedTexture(TEX_SIZE, TEX_SIZE, false);
                UnderbodyShadowTexturePool.registerDecal(eyesId, eyesTex);
                shadowTex = new NativeImageBackedTexture(TEX_SIZE, TEX_SIZE, false);
                UnderbodyShadowTexturePool.registerDecal(shadowId, shadowTex);
            }
            VehicleLightClusterer.bakeClusterCookie(cluster, TEX_SIZE, eyesScratch, shadowScratch);
            upload(eyesTex, eyesScratch);
            upload(shadowTex, shadowScratch);
            bakedSignature = cluster.signature;
            valid = true;
        }

        private static void upload(NativeImageBackedTexture tex, int[] pixels) {
            NativeImage image = tex.getImage();
            if (image == null) return;
            for (int y = 0; y < TEX_SIZE; y++) {
                int row = y * TEX_SIZE;
                for (int x = 0; x < TEX_SIZE; x++) {
                    image.setColor(x, y, pixels[row + x]);
                }
            }
            tex.upload();
        }

        void assignOwner(long key, long frameSequence) {
            if (ownerKey != key) {
                ownerKey = key;
                valid = false;
                bakedSignature = Long.MIN_VALUE;
            }
            lastUsedFrame = frameSequence;
        }

        void reset() {
            ownerKey = Long.MIN_VALUE;
            lastUsedFrame = -1L;
            bakedSignature = Long.MIN_VALUE;
            valid = false;
        }
    }

    private final Slot[] slots = new Slot[MAX_SLOTS];
    private final int[] eyesScratch = new int[TEX_SIZE * TEX_SIZE];
    private final int[] shadowScratch = new int[TEX_SIZE * TEX_SIZE];

    VehicleLightCookiePool() {
        for (int i = 0; i < MAX_SLOTS; i++) {
            slots[i] = new Slot(i);
        }
    }

    Slot acquire(int entityId, int clusterIndex, long frameSequence, VehicleLightClusterer.Cluster cluster) {
        long key = (((long) entityId) << 32) ^ (clusterIndex & 0xFFFFFFFFL);
        Slot lru = null;
        for (Slot slot : slots) {
            if (slot.ownerKey == key) {
                slot.lastUsedFrame = frameSequence;
                slot.ensureUploaded(cluster, eyesScratch, shadowScratch);
                return slot;
            }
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
        lru.ensureUploaded(cluster, eyesScratch, shadowScratch);
        return lru;
    }

    void resetOwners() {
        for (Slot slot : slots) {
            slot.reset();
        }
    }
}
