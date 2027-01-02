package me.mzy.tawami.simulation.physics;

// 引入 Minecraft 内置的 Fastutil 库
import it.unimi.dsi.fastutil.longs.Long2ObjectMap;
import it.unimi.dsi.fastutil.longs.Long2ObjectOpenHashMap;
import java.util.Arrays;

public class VoxelSnapshot {
    public static final byte TYPE_AIR = 0;
    public static final byte TYPE_FULL = 1;
    public static final byte TYPE_COMPLEX = 2;
    public static final byte SURFACE_NONE = -1;

    public static class VoxelCell {
        public final byte type;
        public final byte surfaceId;
        public final float[] aabbs;
        public VoxelCell(byte type, float[] aabbs) {
            this(type, GroundSurface.DEFAULT, aabbs);
        }
        public VoxelCell(byte type, byte surfaceId, float[] aabbs) {
            this.type = type;
            this.surfaceId = surfaceId;
            this.aabbs = aabbs;
        }
    }

    // 使用无装箱的基本类型 Map
    private final Long2ObjectMap<VoxelCell> cache = new Long2ObjectOpenHashMap<>();
    // 16x16x16 modulo bitset (512 bytes in L1) for O(1) air rejection without hash lookup.
    private final long[] solidBits = new long[64];
    private int solidMinY = Integer.MAX_VALUE;
    private int solidMaxY = Integer.MIN_VALUE;

    private static final VoxelCell CELL_AIR = new VoxelCell(TYPE_AIR, SURFACE_NONE, null);
    private static final VoxelCell[] CELL_FULL_BY_SURFACE = new VoxelCell[GroundSurface.COUNT];
    static {
        for (int i = 0; i < GroundSurface.COUNT; i++) {
            CELL_FULL_BY_SURFACE[i] = new VoxelCell(TYPE_FULL, (byte) i, null);
        }
    }

    public void clear() {
        cache.clear();
        Arrays.fill(solidBits, 0L);
        solidMinY = Integer.MAX_VALUE;
        solidMaxY = Integer.MIN_VALUE;
    }

    public boolean hasCache(long posLong) {
        return cache.containsKey(posLong); // 这里的 posLong 不会触发自动装箱
    }

    public void cacheBlock(long posLong, byte type, float[] complexAabbs) {
        cacheBlock(posLong, type, complexAabbs, GroundSurface.DEFAULT);
    }

    public void cacheBlock(long posLong, byte type, float[] complexAabbs, byte surfaceId) {
        if (type == TYPE_AIR) {
            cache.put(posLong, CELL_AIR);
        } else {
            markSolid(posLong);
            byte surface = GroundSurface.sanitize(surfaceId);
            if (type == TYPE_FULL) {
                cache.put(posLong, CELL_FULL_BY_SURFACE[surface]);
            } else {
                cache.put(posLong, new VoxelCell(TYPE_COMPLEX, surface, complexAabbs));
            }
        }
    }

    private void markSolid(long posLong) {
        int bx = (int) (posLong >> 38);
        int bz = (int) ((posLong << 26) >> 38);
        int by = (int) ((posLong << 52) >> 52);
        int idx = (bx & 15) | ((by & 15) << 4) | ((bz & 15) << 8);
        solidBits[idx >>> 6] |= 1L << idx;
        if (by < solidMinY) solidMinY = by;
        if (by > solidMaxY) solidMaxY = by;
    }

    boolean mayBeSolid(int bx, int by, int bz) {
        int idx = (bx & 15) | ((by & 15) << 4) | ((bz & 15) << 8);
        return (solidBits[idx >>> 6] & (1L << idx)) != 0L;
    }

    public int solidMinY() {
        return solidMinY;
    }

    public int solidMaxY() {
        return solidMaxY;
    }

    public VoxelCell cellAt(int bx, int by, int bz) {
        if (!mayBeSolid(bx, by, bz)) return null;
        return cache.get(asLong(bx, by, bz));
    }

    public boolean isFullBlock(int bx, int by, int bz) {
        if (!mayBeSolid(bx, by, bz)) return false;
        VoxelCell cell = cache.get(asLong(bx, by, bz));
        return cell != null && cell.type == TYPE_FULL;
    }

    public boolean isSolid(double worldX, double worldY, double worldZ) {
        return surfaceAt(worldX, worldY, worldZ) != SURFACE_NONE;
    }

    /**
     * Returns the {@link GroundSurface} ID of the solid block occupying the given world point,
     * or {@link #SURFACE_NONE} if the point is in air.
     */
    public byte surfaceAt(double worldX, double worldY, double worldZ) {
        int bx = (int) Math.floor(worldX);
        int by = (int) Math.floor(worldY);
        int bz = (int) Math.floor(worldZ);
        if (!mayBeSolid(bx, by, bz)) return SURFACE_NONE;

        long posLong = asLong(bx, by, bz);

        // Fastutil 的 get 为 O(1)
        VoxelCell cell = cache.get(posLong);

        if (cell == null || cell.type == TYPE_AIR) return SURFACE_NONE;
        if (cell.type == TYPE_FULL) return cell.surfaceId;

        double fracX = worldX - bx;
        double fracY = worldY - by;
        double fracZ = worldZ - bz;

        float[] aabbs = cell.aabbs;
        for (int i = 0; i < aabbs.length; i += 6) {
            if (fracX >= aabbs[i] && fracX <= aabbs[i+3] &&
                    fracY >= aabbs[i+1] && fracY <= aabbs[i+4] &&
                    fracZ >= aabbs[i+2] && fracZ <= aabbs[i+5]) {
                return cell.surfaceId;
            }
        }
        return SURFACE_NONE;
    }

    public static long asLong(int x, int y, int z) {
        long l = 0L;
        l |= ((long) x & 0x3FFFFFFL) << 38;
        l |= ((long) y & 0xFFFL);
        l |= ((long) z & 0x3FFFFFFL) << 12;
        return l;
    }
}