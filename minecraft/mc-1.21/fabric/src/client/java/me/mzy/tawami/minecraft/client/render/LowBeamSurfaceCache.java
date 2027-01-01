package me.mzy.tawami.minecraft.client.render;

import net.minecraft.block.Block;
import net.minecraft.block.BlockRenderType;
import net.minecraft.block.BlockState;
import net.minecraft.block.FenceBlock;
import net.minecraft.block.FenceGateBlock;
import net.minecraft.block.WallBlock;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Direction;
import net.minecraft.util.math.MathHelper;
import net.minecraft.util.math.Vec3d;
import net.minecraft.util.shape.VoxelShape;
import net.minecraft.world.World;
import net.minecraft.world.chunk.ChunkSection;
import net.minecraft.world.chunk.WorldChunk;
import org.joml.Vector3f;

import java.util.Arrays;

/**
 * Per-vehicle flat-array cache of exposed receiving block faces inside an
 * expanded headlight cone. Projection still runs every render frame using the
 * live 6DOF {@link LowBeamFrame}; only world block extraction is cached.
 */
final class LowBeamSurfaceCache {
    static final float MOVE_THRESHOLD = VehicleLightParams.CACHE_MOVE_THRESHOLD;
    static final float MOVE_THRESHOLD_SQ = VehicleLightParams.CACHE_MOVE_THRESHOLD_SQ;
    static final float ANGLE_COS_THRESHOLD = VehicleLightParams.CACHE_ANGLE_COS_THRESHOLD;
    static final long REFRESH_TICKS = VehicleLightParams.CACHE_REFRESH_TICKS;

    static final float EXPANDED_LAT_MARGIN = MOVE_THRESHOLD + 1.0f;
    static final float EXPANDED_VERT_MARGIN = MOVE_THRESHOLD + 1.0f;

    static final int FACE_MASK = 0x7;
    static final int FULL_CUBE_FLAG = 0x8;

    static final Direction[] FACES = Direction.values();
    static final int[] FACE_AXIS = new int[6];
    static final int[] FACE_SIGN = new int[6];
    static final int[] FACE_A = new int[6];
    static final int[] FACE_B = new int[6];

    static {
        for (int i = 0; i < 6; i++) {
            Direction f = FACES[i];
            int axis = f.getAxis().ordinal();
            int sign = f.getDirection().offset();
            int a = (axis + (sign > 0 ? 1 : 2)) % 3;
            FACE_AXIS[i] = axis;
            FACE_SIGN[i] = sign;
            FACE_A[i] = a;
            FACE_B[i] = 3 - axis - a;
        }
    }

    private static final int INITIAL_CAPACITY = 256;

    World cachedWorld;
    long cachedWorldTime = Long.MIN_VALUE;
    int baseX, baseY, baseZ;
    double cachedLampX, cachedLampY, cachedLampZ;
    float cachedRange, cachedWidth, cachedHeight;
    final Vector3f cachedForward = new Vector3f();
    final Vector3f cachedUp = new Vector3f();

    byte[] faceBits = new byte[INITIAL_CAPACITY];
    float[] plane = new float[INITIAL_CAPACITY];
    float[] a0 = new float[INITIAL_CAPACITY];
    float[] a1 = new float[INITIAL_CAPACITY];
    float[] b0 = new float[INITIAL_CAPACITY];
    float[] b1 = new float[INITIAL_CAPACITY];
    int count;
    private int emittedSubBoxes;

    boolean isValid(World world, long worldTime, double lampWorldX, double lampWorldY, double lampWorldZ,
                    LowBeamFrame frame) {
        if (cachedWorld != world || cachedWorldTime == Long.MIN_VALUE) {
            return false;
        }
        long age = worldTime - cachedWorldTime;
        if (age < 0L || age >= REFRESH_TICKS) {
            return false;
        }
        double dx = lampWorldX - cachedLampX;
        double dy = lampWorldY - cachedLampY;
        double dz = lampWorldZ - cachedLampZ;
        if (dx * dx + dy * dy + dz * dz > MOVE_THRESHOLD_SQ) {
            return false;
        }
        if (frame.range > cachedRange + VehicleLightParams.CACHE_RANGE_SLACK
                || frame.width > cachedWidth + VehicleLightParams.CACHE_ANGLE_SLACK
                || frame.height > cachedHeight + VehicleLightParams.CACHE_ANGLE_SLACK) {
            return false;
        }
        return frame.forward.dot(cachedForward) >= ANGLE_COS_THRESHOLD
                && frame.up.dot(cachedUp) >= ANGLE_COS_THRESHOLD;
    }

    void reset(World world, long worldTime, double lampWorldX, double lampWorldY, double lampWorldZ,
               LowBeamFrame frame) {
        this.cachedWorld = world;
        this.cachedWorldTime = worldTime;
        this.baseX = MathHelper.floor(lampWorldX);
        this.baseY = MathHelper.floor(lampWorldY);
        this.baseZ = MathHelper.floor(lampWorldZ);
        this.cachedLampX = lampWorldX;
        this.cachedLampY = lampWorldY;
        this.cachedLampZ = lampWorldZ;
        this.cachedRange = frame.range;
        this.cachedWidth = frame.width;
        this.cachedHeight = frame.height;
        this.cachedForward.set(frame.forward);
        this.cachedUp.set(frame.up);
        this.count = 0;
    }

    void addFace(int faceOrdinal, boolean fullCube, float planeVal,
                 float a0Val, float a1Val, float b0Val, float b1Val) {
        int i = count;
        if (i == faceBits.length) {
            grow(i << 1);
        }
        faceBits[i] = (byte) (faceOrdinal | (fullCube ? FULL_CUBE_FLAG : 0));
        plane[i] = planeVal;
        a0[i] = a0Val;
        a1[i] = a1Val;
        b0[i] = b0Val;
        b1[i] = b1Val;
        count = i + 1;
    }

    private void grow(int newCap) {
        faceBits = Arrays.copyOf(faceBits, newCap);
        plane = Arrays.copyOf(plane, newCap);
        a0 = Arrays.copyOf(a0, newCap);
        a1 = Arrays.copyOf(a1, newCap);
        b0 = Arrays.copyOf(b0, newCap);
        b1 = Arrays.copyOf(b1, newCap);
    }

    /**
     * Extracts exposed faces inside the expanded cone directly from loaded
     * {@link WorldChunk} sections, skipping empty air sections in O(1) and
     * avoiding {@code VoxelShape#getBoundingBox()} allocations.
     */
    int rebuild(World world, long worldTime, Vec3d origin, LowBeamFrame f,
                BlockPos.Mutable pos, BlockPos.Mutable neighbor, Vector3f tmp) {
        double lampWorldX = origin.x + f.lamp.x;
        double lampWorldY = origin.y + f.lamp.y;
        double lampWorldZ = origin.z + f.lamp.z;
        reset(world, worldTime, lampWorldX, lampWorldY, lampWorldZ, f);

        float lampRelX = (float) (lampWorldX - baseX);
        float lampRelY = (float) (lampWorldY - baseY);
        float lampRelZ = (float) (lampWorldZ - baseZ);

        float expandedRange = f.range + MOVE_THRESHOLD + VehicleLightParams.CACHE_EXPAND_RANGE;
        float expandedWidth = f.width + VehicleLightParams.CACHE_EXPAND_WIDTH;
        float expandedHeight = f.height + VehicleLightParams.CACHE_EXPAND_HEIGHT;

        float loX = lampRelX - MOVE_THRESHOLD, hiX = lampRelX + MOVE_THRESHOLD;
        float loY = lampRelY - MOVE_THRESHOLD, hiY = lampRelY + MOVE_THRESHOLD;
        float loZ = lampRelZ - MOVE_THRESHOLD, hiZ = lampRelZ + MOVE_THRESHOLD;
        for (int i = 0; i < 4; i++) {
            tmp.set(lampRelX, lampRelY, lampRelZ)
                    .fma(expandedRange, f.forward)
                    .fma((i % 2 == 0 ? expandedWidth : -expandedWidth) * expandedRange, f.side)
                    .fma((i < 2 ? expandedHeight : -expandedHeight) * expandedRange, f.up);
            if (tmp.x - 1f < loX) loX = tmp.x - 1f;
            if (tmp.y - 1f < loY) loY = tmp.y - 1f;
            if (tmp.z - 1f < loZ) loZ = tmp.z - 1f;
            if (tmp.x + 1f > hiX) hiX = tmp.x + 1f;
            if (tmp.y + 1f > hiY) hiY = tmp.y + 1f;
            if (tmp.z + 1f > hiZ) hiZ = tmp.z + 1f;
        }

        int x0 = baseX + MathHelper.floor(loX), x1 = baseX + MathHelper.floor(hiX);
        int y0 = Math.max(world.getBottomY(), baseY + MathHelper.floor(loY));
        int y1 = Math.min(world.getTopY() - 1, baseY + MathHelper.floor(hiY));
        int z0 = baseZ + MathHelper.floor(loZ), z1 = baseZ + MathHelper.floor(hiZ);
        if (y0 > y1) {
            return 0;
        }

        int minChunkX = x0 >> 4, maxChunkX = x1 >> 4;
        int minChunkZ = z0 >> 4, maxChunkZ = z1 >> 4;
        int minSec = world.getSectionIndex(y0);
        int maxSec = world.getSectionIndex(y1);

        float fx = f.forward.x, fy = f.forward.y, fz = f.forward.z;
        float sx = f.side.x, sy = f.side.y, sz = f.side.z;
        float ux = f.up.x, uy = f.up.y, uz = f.up.z;

        int scannedBlocks = 0;
        for (int cx = minChunkX; cx <= maxChunkX; cx++) {
            int chunkMinX = cx << 4;
            int bx0 = Math.max(x0, chunkMinX);
            int bx1 = Math.min(x1, chunkMinX + 15);
            for (int cz = minChunkZ; cz <= maxChunkZ; cz++) {
                WorldChunk chunk = world.getChunkManager().getWorldChunk(cx, cz);
                if (chunk == null) {
                    continue;
                }
                ChunkSection[] sections = chunk.getSectionArray();
                int chunkMinZ = cz << 4;
                int bz0 = Math.max(z0, chunkMinZ);
                int bz1 = Math.min(z1, chunkMinZ + 15);

                for (int secIdx = minSec; secIdx <= maxSec; secIdx++) {
                    if (secIdx < 0 || secIdx >= sections.length) {
                        continue;
                    }
                    ChunkSection section = sections[secIdx];
                    if (section == null || section.isEmpty()) {
                        continue;
                    }
                    int secMinY = world.sectionIndexToCoord(secIdx) << 4;
                    int by0 = Math.max(y0, secMinY);
                    int by1 = Math.min(y1, secMinY + 15);

                    for (int by = by0; by <= by1; by++) {
                        int ly = by & 15;
                        float dy = (by - baseY) + 0.5f - lampRelY;
                        for (int bz = bz0; bz <= bz1; bz++) {
                            int lz = bz & 15;
                            float dz = (bz - baseZ) + 0.5f - lampRelZ;
                            for (int bx = bx0; bx <= bx1; bx++) {
                                float dx = (bx - baseX) + 0.5f - lampRelX;
                                float d = dx * fx + dy * fy + dz * fz;
                                if (d < -(MOVE_THRESHOLD + VehicleLightParams.BLOCK_HALF_DIAG)
                                        || d > expandedRange + VehicleLightParams.BLOCK_HALF_DIAG) {
                                    continue;
                                }
                                float dPos = d > 0f ? d : 0f;
                                if (Math.abs(dx * sx + dy * sy + dz * sz) > expandedWidth * dPos + EXPANDED_LAT_MARGIN) {
                                    continue;
                                }
                                if (Math.abs(dx * ux + dy * uy + dz * uz) > expandedHeight * dPos + EXPANDED_VERT_MARGIN) {
                                    continue;
                                }

                                BlockState state = section.getBlockState(bx & 15, ly, lz);
                                if (state.isAir() || state.getRenderType() == BlockRenderType.INVISIBLE) {
                                    continue;
                                }
                                scannedBlocks++;

                                pos.set(bx, by, bz);
                                boolean fullCube = state.isOpaqueFullCube(world, pos);
                                if (fullCube) {
                                    emitBoxFaces(world, chunk, sections, cx, cz, bx, by, bz,
                                            lampRelX, lampRelY, lampRelZ, true,
                                            0f, 0f, 0f, 1f, 1f, 1f, neighbor);
                                } else {
                                    if (!shouldReceiveDecalNonFull(state)) {
                                        continue;
                                    }
                                    VoxelShape shape = state.getCollisionShape(world, pos);
                                    if (shape.isEmpty()) {
                                        continue;
                                    }
                                    final int fcx = cx, fcz = cz, fbx = bx, fby = by, fbz = bz;
                                    emittedSubBoxes = 0;
                                    shape.forEachBox((minX, minY, minZ, maxX, maxY, maxZ) -> {
                                        if (emittedSubBoxes >= VehicleLightParams.MAX_SUB_BOXES_PER_BLOCK) {
                                            return;
                                        }
                                        emittedSubBoxes++;
                                        emitBoxFaces(world, chunk, sections, fcx, fcz, fbx, fby, fbz,
                                                lampRelX, lampRelY, lampRelZ, false,
                                                (float) minX, (float) minY, (float) minZ,
                                                (float) maxX, (float) maxY, (float) maxZ, neighbor);
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }
        return scannedBlocks;
    }

    /**
     * Skips transparent blocks (leaves, glass, ice, panes, doors, trapdoors) and
     * thin/multi-arm fences & walls while keeping opaque stairs, slabs, paths, and snow.
     */
    static boolean shouldReceiveDecalNonFull(BlockState state) {
        if (!state.isOpaque()) {
            return false;
        }
        Block block = state.getBlock();
        return !(block instanceof FenceBlock
                || block instanceof FenceGateBlock
                || block instanceof WallBlock);
    }

    void addShapeBoxes(VoxelShape shape, int bx, int by, int bz,
                       float lampRelX, float lampRelY, float lampRelZ) {
        emittedSubBoxes = 0;
        shape.forEachBox((minX, minY, minZ, maxX, maxY, maxZ) -> {
            if (emittedSubBoxes >= VehicleLightParams.MAX_SUB_BOXES_PER_BLOCK) {
                return;
            }
            emittedSubBoxes++;
            emitBoxFaces(null, null, null, 0, 0, bx, by, bz,
                    lampRelX, lampRelY, lampRelZ, false,
                    (float) minX, (float) minY, (float) minZ,
                    (float) maxX, (float) maxY, (float) maxZ, null);
        });
    }

    private void emitBoxFaces(World world, WorldChunk chunk, ChunkSection[] sections,
                              int cx, int cz, int bx, int by, int bz,
                              float lampRelX, float lampRelY, float lampRelZ,
                              boolean fullCube,
                              float bMinX, float bMinY, float bMinZ,
                              float bMaxX, float bMaxY, float bMaxZ,
                              BlockPos.Mutable neighbor) {
        float rMinX = (bx - baseX) + bMinX, rMaxX = (bx - baseX) + bMaxX;
        float rMinY = (by - baseY) + bMinY, rMaxY = (by - baseY) + bMaxY;
        float rMinZ = (bz - baseZ) + bMinZ, rMaxZ = (bz - baseZ) + bMaxZ;

        for (int fi = 0; fi < 6; fi++) {
            int axis = FACE_AXIS[fi];
            int sign = FACE_SIGN[fi];
            float planeVal = sign > 0
                    ? (axis == 0 ? rMaxX : (axis == 1 ? rMaxY : rMaxZ))
                    : (axis == 0 ? rMinX : (axis == 1 ? rMinY : rMinZ));
            float lampCoord = axis == 0 ? lampRelX : (axis == 1 ? lampRelY : lampRelZ);
            if (sign * (lampCoord - planeVal) <= -MOVE_THRESHOLD) {
                continue;
            }
            boolean boundary = fullCube || (sign > 0
                    ? (axis == 0 ? bMaxX == 1f : (axis == 1 ? bMaxY == 1f : bMaxZ == 1f))
                    : (axis == 0 ? bMinX == 0f : (axis == 1 ? bMinY == 0f : bMinZ == 0f)));
            if (world != null && boundary && isNeighborOpaqueFullCube(world, chunk, sections, cx, cz,
                    bx, by, bz, FACES[fi], neighbor)) {
                continue;
            }
            int a = FACE_A[fi];
            int b = FACE_B[fi];
            float a0v = a == 0 ? rMinX : (a == 1 ? rMinY : rMinZ);
            float a1v = a == 0 ? rMaxX : (a == 1 ? rMaxY : rMaxZ);
            float b0v = b == 0 ? rMinX : (b == 1 ? rMinY : rMinZ);
            float b1v = b == 0 ? rMaxX : (b == 1 ? rMaxY : rMaxZ);
            addFace(fi, fullCube, planeVal, a0v, a1v, b0v, b1v);
        }
    }

    private static boolean isNeighborOpaqueFullCube(World world, WorldChunk chunk, ChunkSection[] sections,
                                                    int cx, int cz, int bx, int by, int bz,
                                                    Direction face, BlockPos.Mutable neighbor) {
        int nx = bx + face.getOffsetX();
        int ny = by + face.getOffsetY();
        int nz = bz + face.getOffsetZ();
        if (ny < world.getBottomY() || ny >= world.getTopY()) {
            return false;
        }
        BlockState nState;
        if ((nx >> 4) == cx && (nz >> 4) == cz) {
            int nSecIdx = world.getSectionIndex(ny);
            if (nSecIdx < 0 || nSecIdx >= sections.length) {
                return false;
            }
            ChunkSection nSec = sections[nSecIdx];
            if (nSec == null || nSec.isEmpty()) {
                return false;
            }
            nState = nSec.getBlockState(nx & 15, ny & 15, nz & 15);
            if (nState.isAir()) {
                return false;
            }
            neighbor.set(nx, ny, nz);
            return nState.isOpaqueFullCube(world, neighbor);
        }
        neighbor.set(nx, ny, nz);
        nState = world.getBlockState(neighbor);
        return !nState.isAir() && nState.isOpaqueFullCube(world, neighbor);
    }
}
