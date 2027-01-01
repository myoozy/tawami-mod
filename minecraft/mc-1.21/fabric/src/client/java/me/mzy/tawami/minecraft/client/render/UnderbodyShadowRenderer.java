package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.entity.PhysicsVehicleEntity;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.util.Utility;
import me.mzy.tawami.visuals.render.UnderbodyShadowRasterizer;
import me.mzy.tawami.visuals.render.UnderbodyShadowRasterizer.IslandFrame;
import net.minecraft.block.BlockRenderType;
import net.minecraft.block.BlockState;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.render.LightmapTextureManager;
import net.minecraft.client.render.OverlayTexture;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import net.minecraft.client.render.VertexConsumerProvider;
import net.minecraft.client.util.math.MatrixStack;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Direction;
import net.minecraft.util.math.MathHelper;
import net.minecraft.util.math.Vec3d;
import net.minecraft.util.shape.VoxelShape;
import net.minecraft.world.World;
import org.joml.Matrix4f;

/**
 * Renders dynamic per-island underbody AO/GI decals draped onto Minecraft's
 * terrain using vanilla's {@link RenderLayer#getEntityShadow} pipeline for full
 * Vanilla, Sodium, and Iris compatibility.
 */
public final class UnderbodyShadowRenderer {

    private static final double MAX_RENDER_DISTANCE = 48.0;
    private static final double MAX_RENDER_DISTANCE_SQ = MAX_RENDER_DISTANCE * MAX_RENDER_DISTANCE;
    private static final double FADE_START_DISTANCE = 32.0;

    /** Maximum vertical distance below an island's bottom where the decal still appears. */
    private static final float MAX_FADE_HEIGHT = 2.75f;
    /** Vertical search depth in blocks below each island's bottom. */
    private static final int MAX_DROP_BLOCKS = 3;
    /** Hard cap on block columns per axis for a single island (covers long trucks/buses). */
    private static final int MAX_BLOCK_SPAN = 20;
    /** Matches vanilla EntityRenderDispatcher shadow Y-bias to prevent Z-fighting. */
    private static final float SURFACE_Y_OFFSET = 0.015625f;

    /** Maximum incremental island rebakes per render frame (initial bakes always proceed). */
    private static final int MAX_REBAKES_PER_FRAME = 2;

    public static final UnderbodyShadowRenderer INSTANCE = new UnderbodyShadowRenderer();

    private final UnderbodyShadowRasterizer rasterizer = new UnderbodyShadowRasterizer();
    private final UnderbodyShadowTexturePool texturePool = new UnderbodyShadowTexturePool();
    private final int[] pixelScratch = new int[UnderbodyShadowRasterizer.PIXEL_COUNT];
    private final BlockPos.Mutable searchPos = new BlockPos.Mutable();
    private final BlockPos.Mutable abovePos = new BlockPos.Mutable();

    private float[] interpX = new float[NodeContainer.INIT_NODE_CAP];
    private float[] interpY = new float[NodeContainer.INIT_NODE_CAP];
    private float[] interpZ = new float[NodeContainer.INIT_NODE_CAP];
    private long currentFrameSequence = 0L;
    private int rebakesThisFrame = 0;
    private int priorityEntityId = Integer.MIN_VALUE;
    private int nextDeferredEntityId = Integer.MIN_VALUE;

    private UnderbodyShadowRenderer() {
    }

    /** Called once per world render frame before entities draw. */
    public void beginFrame(long frameSequence) {
        this.currentFrameSequence = frameSequence;
        this.rebakesThisFrame = 0;
        this.priorityEntityId = this.nextDeferredEntityId;
        this.nextDeferredEntityId = Integer.MIN_VALUE;
    }

    /** Releases logical slot ownership when leaving a world. */
    public void clear() {
        texturePool.resetOwners();
        this.priorityEntityId = Integer.MIN_VALUE;
        this.nextDeferredEntityId = Integer.MIN_VALUE;
    }

    public void render(
            PhysicsVehicleEntity entity,
            SoftBodyVehicle vehicle,
            float partialTicks,
            MatrixStack matrixStack,
            VertexConsumerProvider vertexConsumers
    ) {
        // Never draw ground decals into Iris's shadow-map pass.
        if (IrisCompat.isRenderingShadowPass()) {
            return;
        }
        World world = entity.getWorld();
        if (world == null) {
            return;
        }
        NodeContainer nodes = vehicle.nodes;
        if (nodes.count < UnderbodyShadowRasterizer.MIN_ISLAND_NODES) {
            return;
        }

        MinecraftClient client = MinecraftClient.getInstance();
        Vec3d cameraPos = client.gameRenderer.getCamera().getPos();
        Vec3d entityOrigin = ClientVehicleManager.getRenderedEntityOrigin(entity, partialTicks);
        double distSq = entityOrigin.squaredDistanceTo(cameraPos);
        if (distSq > MAX_RENDER_DISTANCE_SQ) {
            return;
        }
        float distanceFade = computeDistanceFade(distSq);
        if (distanceFade <= 0.005f) {
            return;
        }

        sampleInterpolatedNodes(entity, vehicle, entityOrigin, partialTicks);
        int islandCount = rasterizer.extractIslands(vehicle, interpX, interpY, interpZ, nodes.count);
        if (islandCount == 0) {
            return;
        }

        int repairRevision = vehicle.flexbodies.repairRevision();
        long nowNanos = System.nanoTime();
        Matrix4f entityMatrix = matrixStack.peek().getPositionMatrix();

        boolean vehicleRebakedThisFrame = false;
        int entityId = entity.getId();
        boolean isPriorityVehicle = (entityId == priorityEntityId);

        for (int i = 0; i < islandCount; i++) {
            IslandFrame frame = rasterizer.island(i);
            UnderbodyShadowTexturePool.Slot slot = texturePool.acquire(
                    entityId, frame.islandId, currentFrameSequence);
            if (slot == null) {
                continue;
            }
            boolean mustBakeInitial = !slot.hasValidPixels();
            if (slot.needsBake(frame, repairRevision, nowNanos)) {
                // Reserve one budget slot for a deferred vehicle from the previous frame so
                // multiple crashing vehicles take turns fairly instead of starving later ones.
                int allowedBudget = (priorityEntityId != Integer.MIN_VALUE && !isPriorityVehicle)
                        ? MAX_REBAKES_PER_FRAME - 1
                        : MAX_REBAKES_PER_FRAME;
                if (mustBakeInitial || (!vehicleRebakedThisFrame && rebakesThisFrame < allowedBudget)) {
                    rasterizer.rasterizeIsland(i, vehicle, interpX, interpY, interpZ, nodes.count, pixelScratch);
                    slot.uploadPixels(pixelScratch, frame, repairRevision, nowNanos);
                    if (!mustBakeInitial) {
                        rebakesThisFrame++;
                        vehicleRebakedThisFrame = true;
                        if (isPriorityVehicle) {
                            priorityEntityId = Integer.MIN_VALUE;
                        }
                    }
                } else if (nextDeferredEntityId == Integer.MIN_VALUE) {
                    nextDeferredEntityId = entityId;
                }
            }
            drapeIslandOntoTerrain(world, entityOrigin, entityMatrix, frame, slot, distanceFade, vertexConsumers);
        }
    }

    private void drapeIslandOntoTerrain(
            World world,
            Vec3d entityOrigin,
            Matrix4f entityMatrix,
            IslandFrame frame,
            UnderbodyShadowTexturePool.Slot slot,
            float baseOpacity,
            VertexConsumerProvider vertexConsumers
    ) {
        double worldCenterX = entityOrigin.x + frame.centerX;
        double worldCenterZ = entityOrigin.z + frame.centerZ;
        double worldMinY = entityOrigin.y + frame.minY;

        double extentX = Math.abs(frame.rightX) * frame.halfWidth + Math.abs(frame.fwdX) * frame.halfLength;
        double extentZ = Math.abs(frame.rightZ) * frame.halfWidth + Math.abs(frame.fwdZ) * frame.halfLength;

        int minBx = MathHelper.floor(worldCenterX - extentX);
        int maxBx = MathHelper.floor(worldCenterX + extentX);
        int minBz = MathHelper.floor(worldCenterZ - extentZ);
        int maxBz = MathHelper.floor(worldCenterZ + extentZ);

        if (maxBx - minBx > MAX_BLOCK_SPAN) {
            int mid = (minBx + maxBx) >> 1;
            minBx = mid - (MAX_BLOCK_SPAN >> 1);
            maxBx = mid + (MAX_BLOCK_SPAN >> 1);
        }
        if (maxBz - minBz > MAX_BLOCK_SPAN) {
            int mid = (minBz + maxBz) >> 1;
            minBz = mid - (MAX_BLOCK_SPAN >> 1);
            maxBz = mid + (MAX_BLOCK_SPAN >> 1);
        }

        int startY = MathHelper.floor(worldMinY + 0.35);
        int minSearchY = Math.max(world.getBottomY(), startY - MAX_DROP_BLOCKS);
        float invSpanU = 1.0f / Math.max(2.0f * frame.halfWidth, 1e-4f);
        float invSpanV = 1.0f / Math.max(2.0f * frame.halfLength, 1e-4f);

        VertexConsumer buffer = null;

        for (int bx = minBx; bx <= maxBx; bx++) {
            for (int bz = minBz; bz <= maxBz; bz++) {
                double topY = Double.NaN;
                VoxelShape hitShape = null;

                for (int by = startY; by >= minSearchY; by--) {
                    searchPos.set(bx, by, bz);
                    BlockState state = world.getBlockState(searchPos);
                    if (state.getRenderType() == BlockRenderType.INVISIBLE) {
                        continue;
                    }
                    VoxelShape shape = state.getCollisionShape(world, searchPos);
                    if (shape.isEmpty()) {
                        continue;
                    }
                    abovePos.set(bx, by + 1, bz);
                    if (world.getBlockState(abovePos).isOpaqueFullCube(world, abovePos)) {
                        continue;
                    }
                    double candidateY = by + shape.getMax(Direction.Axis.Y);
                    if (candidateY - worldMinY > 0.45) {
                        // Surface is significantly higher than the underside (e.g., an adjacent wall).
                        continue;
                    }
                    topY = candidateY;
                    hitShape = shape;
                    break;
                }

                if (hitShape == null) {
                    continue;
                }

                float clearance = (float) (worldMinY - topY);
                if (clearance > MAX_FADE_HEIGHT) {
                    continue;
                }
                float heightFade = MathHelper.clamp(1.0f - Math.max(0.0f, clearance) / MAX_FADE_HEIGHT, 0.0f, 1.0f);
                // Mild falloff keeps high-clearance chassis grounded while still fading cleanly on jumps.
                heightFade = heightFade * (0.55f + 0.45f * heightFade);

                float lightFactor = MathHelper.clamp(world.getLightLevel(abovePos) / 15.0f, 0.22f, 1.0f);
                float alpha = baseOpacity * heightFade * lightFactor;
                if (alpha <= 0.01f) {
                    continue;
                }

                double wx0 = bx + hitShape.getMin(Direction.Axis.X);
                double wx1 = bx + hitShape.getMax(Direction.Axis.X);
                double wz0 = bz + hitShape.getMin(Direction.Axis.Z);
                double wz1 = bz + hitShape.getMax(Direction.Axis.Z);

                float u00 = localU(wx0 - worldCenterX, wz0 - worldCenterZ, frame, invSpanU);
                float v00 = localV(wx0 - worldCenterX, wz0 - worldCenterZ, frame, invSpanV);
                float u01 = localU(wx0 - worldCenterX, wz1 - worldCenterZ, frame, invSpanU);
                float v01 = localV(wx0 - worldCenterX, wz1 - worldCenterZ, frame, invSpanV);
                float u11 = localU(wx1 - worldCenterX, wz1 - worldCenterZ, frame, invSpanU);
                float v11 = localV(wx1 - worldCenterX, wz1 - worldCenterZ, frame, invSpanV);
                float u10 = localU(wx1 - worldCenterX, wz0 - worldCenterZ, frame, invSpanU);
                float v10 = localV(wx1 - worldCenterX, wz0 - worldCenterZ, frame, invSpanV);

                if (outsideUnitSquare(u00, u01, u11, u10) || outsideUnitSquare(v00, v01, v11, v10)) {
                    continue;
                }

                if (buffer == null) {
                    buffer = vertexConsumers.getBuffer(RenderLayer.getEntityShadow(slot.textureId));
                }

                float lx0 = (float) (wx0 - entityOrigin.x);
                float lx1 = (float) (wx1 - entityOrigin.x);
                float lz0 = (float) (wz0 - entityOrigin.z);
                float lz1 = (float) (wz1 - entityOrigin.z);
                float ly = (float) (topY - entityOrigin.y) + SURFACE_Y_OFFSET;

                emitVertex(buffer, entityMatrix, lx0, ly, lz0, u00, v00, alpha);
                emitVertex(buffer, entityMatrix, lx0, ly, lz1, u01, v01, alpha);
                emitVertex(buffer, entityMatrix, lx1, ly, lz1, u11, v11, alpha);
                emitVertex(buffer, entityMatrix, lx1, ly, lz0, u10, v10, alpha);
            }
        }
    }

    private static void emitVertex(
            VertexConsumer buffer,
            Matrix4f matrix,
            float x,
            float y,
            float z,
            float u,
            float v,
            float alpha
    ) {
        emitDecalVertex(buffer, matrix, x, y, z, u, v, alpha, Direction.UP);
    }

    static void emitDecalVertex(VertexConsumer buffer, Matrix4f matrix, float x, float y, float z,
                                float u, float v, float alpha, Direction face) {
        emitDecalVertex(buffer, matrix, x, y, z, u, v, 1.0f, 1.0f, 1.0f, alpha, face);
    }

    static void emitDecalVertex(VertexConsumer buffer, Matrix4f matrix, float x, float y, float z,
                                float u, float v, float r, float g, float b, float alpha, Direction face) {
        buffer.vertex(matrix, x, y, z)
                .color(r, g, b, alpha)
                .texture(u, v)
                .overlay(OverlayTexture.DEFAULT_UV)
                .light(LightmapTextureManager.MAX_LIGHT_COORDINATE)
                .normal(face.getOffsetX(), face.getOffsetY(), face.getOffsetZ());
    }

    private static float localU(double dx, double dz, IslandFrame frame, float invSpanU) {
        return (float) (dx * frame.rightX + dz * frame.rightZ) * invSpanU + 0.5f;
    }

    private static float localV(double dx, double dz, IslandFrame frame, float invSpanV) {
        return (float) (dx * frame.fwdX + dz * frame.fwdZ) * invSpanV + 0.5f;
    }

    private static boolean outsideUnitSquare(float a, float b, float c, float d) {
        return (a < 0.0f && b < 0.0f && c < 0.0f && d < 0.0f)
                || (a > 1.0f && b > 1.0f && c > 1.0f && d > 1.0f);
    }

    private static float computeDistanceFade(double distSq) {
        double dist = Math.sqrt(distSq);
        if (dist <= FADE_START_DISTANCE) {
            return 1.0f;
        }
        return MathHelper.clamp(
                (float) ((MAX_RENDER_DISTANCE - dist) / (MAX_RENDER_DISTANCE - FADE_START_DISTANCE)),
                0.0f,
                1.0f
        );
    }

    private void sampleInterpolatedNodes(
            PhysicsVehicleEntity entity,
            SoftBodyVehicle vehicle,
            Vec3d renderedEntityOrigin,
            float partialTicks
    ) {
        NodeContainer nodes = vehicle.nodes;
        int count = nodes.count;
        if (interpX.length < count) {
            int cap = Math.max(count, interpX.length * 2);
            interpX = Utility.expand(interpX, cap);
            interpY = Utility.expand(interpY, cap);
            interpZ = Utility.expand(interpZ, cap);
        }
        boolean sampled = vehicle.renderTimeline.sampleAtTickDeltaRelativeTo(
                partialTicks,
                renderedEntityOrigin.x,
                renderedEntityOrigin.y,
                renderedEntityOrigin.z,
                interpX,
                interpY,
                interpZ,
                count
        );
        if (!sampled) {
            float offsetX = (float) (entity.getX() - renderedEntityOrigin.x);
            float offsetY = (float) (entity.getY() - renderedEntityOrigin.y);
            float offsetZ = (float) (entity.getZ() - renderedEntityOrigin.z);
            for (int i = 0; i < count; i++) {
                interpX[i] = lerp(nodes.renderSnapPrevX[i], nodes.renderSnapCurrX[i], partialTicks) + offsetX;
                interpY[i] = lerp(nodes.renderSnapPrevY[i], nodes.renderSnapCurrY[i], partialTicks) + offsetY;
                interpZ[i] = lerp(nodes.renderSnapPrevZ[i], nodes.renderSnapCurrZ[i], partialTicks) + offsetZ;
            }
        }
    }

    private static float lerp(float prev, float curr, float t) {
        return prev + (curr - prev) * t;
    }
}
