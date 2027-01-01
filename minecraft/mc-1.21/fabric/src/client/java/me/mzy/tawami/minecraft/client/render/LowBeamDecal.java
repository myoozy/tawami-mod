package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.TawamiClient;
import me.mzy.tawami.minecraft.entity.PhysicsVehicleEntity;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.VehicleCameraData.RefNodes;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderContext;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderEvents;
import net.minecraft.block.BlockRenderType;
import net.minecraft.client.render.Frustum;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import net.minecraft.client.render.VertexConsumerProvider;
import net.minecraft.client.texture.NativeImageBackedTexture;
import net.minecraft.client.util.math.MatrixStack;
import net.minecraft.util.Identifier;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Box;
import net.minecraft.util.math.Direction;
import net.minecraft.util.math.MathHelper;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.World;
import org.joml.Matrix4f;
import org.joml.Vector3f;

import java.util.WeakHashMap;

import static me.mzy.tawami.minecraft.client.render.LowBeamFrame.*;

/**
 * Experimental single low beam decoupled from vehicle entity rendering via
 * {@link WorldRenderEvents#AFTER_ENTITIES}, using independent light-cone frustum culling
 * while sharing AO's decal vertex emission and Iris shadow-pass guard.
 */
public final class LowBeamDecal {
    public static final LowBeamDecal INSTANCE = new LowBeamDecal();

    private static final double MAX_RENDER_DISTANCE = 48.0;
    private static final double MAX_RENDER_DISTANCE_SQ = MAX_RENDER_DISTANCE * MAX_RENDER_DISTANCE;
    private static final double FADE_START_DISTANCE = 32.0;

    private static final Identifier COOKIE = Identifier.of(Tawami.MOD_ID, "dynamic/low_beam");
    private static final Direction[] FACES = Direction.values();

    private final WeakHashMap<SoftBodyVehicle, LowBeamFrame> frames = new WeakHashMap<>();
    private final BlockPos.Mutable pos = new BlockPos.Mutable(), neighbor = new BlockPos.Mutable();
    private final Vector3f p = new Vector3f(), lo = new Vector3f(), hi = new Vector3f();
    private final Vector3f min = new Vector3f(), max = new Vector3f();
    private final float[] refSample = new float[3], backSample = new float[3], leftSample = new float[3];
    private boolean ready;
    private int samples, blocks, quads;
    private long nanos;

    private LowBeamDecal() {
    }

    public static void register() {
        WorldRenderEvents.AFTER_ENTITIES.register(INSTANCE::renderWorld);
    }

    public void clear() {
        frames.clear();
    }

    private void renderWorld(WorldRenderContext context) {
        if (IrisCompat.isRenderingShadowPass()) {
            return;
        }
        World world = context.world();
        VertexConsumerProvider consumers = context.consumers();
        MatrixStack stack = context.matrixStack();
        if (world == null || consumers == null || stack == null) {
            return;
        }
        Vec3d cameraPos = context.camera().getPos();
        Frustum frustum = context.frustum();
        float tickDelta = context.tickCounter().getTickDelta(true);

        for (SoftBodyVehicle vehicle : TawamiClient.PHYSICS_WORLD.vehicles) {
            PhysicsVehicleEntity entity = ClientVehicleManager.entityFor(vehicle);
            if (entity == null || entity.isRemoved() || entity.getWorld() != world) {
                continue;
            }
            RefNodes refs = vehicle.cameras.refNodes();
            NodeContainer nodes = vehicle.nodes;
            if (refs == null || nodes.count == 0) {
                continue;
            }
            Vec3d origin = ClientVehicleManager.getRenderedEntityOrigin(entity, tickDelta);
            if (!sampleRefNodes(entity, vehicle, refs, origin, tickDelta)) {
                continue;
            }
            LowBeamFrame f = frames.computeIfAbsent(vehicle, ignored -> new LowBeamFrame());
            if (!f.update(nodes, refs,
                    refSample[0], refSample[1], refSample[2],
                    backSample[0], backSample[1], backSample[2],
                    leftSample[0], leftSample[1], leftSample[2])) {
                continue;
            }
            f.computeBounds(lo, hi);
            double minX = origin.x + lo.x, minY = origin.y + lo.y, minZ = origin.z + lo.z;
            double maxX = origin.x + hi.x, maxY = origin.y + hi.y, maxZ = origin.z + hi.z;

            double distSq = squaredDistanceToBox(cameraPos.x, cameraPos.y, cameraPos.z,
                    minX, minY, minZ, maxX, maxY, maxZ);
            if (distSq > MAX_RENDER_DISTANCE_SQ) {
                continue;
            }
            float fade = computeDistanceFade(distSq);
            if (fade <= 0.005f) {
                continue;
            }
            if (frustum != null && !frustum.isVisible(new Box(minX, minY, minZ, maxX, maxY, maxZ))) {
                continue;
            }

            stack.push();
            stack.translate(origin.x - cameraPos.x, origin.y - cameraPos.y, origin.z - cameraPos.z);
            renderCone(world, f, origin, stack.peek().getPositionMatrix(), consumers, fade);
            stack.pop();
        }
    }

    private boolean sampleRefNodes(PhysicsVehicleEntity entity, SoftBodyVehicle vehicle, RefNodes refs,
                                   Vec3d origin, float tickDelta) {
        NodeContainer nodes = vehicle.nodes;
        return sampleNode(entity, vehicle, nodes, refs.ref(), origin, tickDelta, refSample)
                && sampleNode(entity, vehicle, nodes, refs.back(), origin, tickDelta, backSample)
                && sampleNode(entity, vehicle, nodes, refs.left(), origin, tickDelta, leftSample);
    }

    private static boolean sampleNode(PhysicsVehicleEntity entity, SoftBodyVehicle vehicle, NodeContainer nodes,
                                      int index, Vec3d origin, float tickDelta, float[] out) {
        if (index < 0 || index >= nodes.count) {
            return false;
        }
        if (vehicle.renderTimeline.sampleNodeAtTickDeltaRelativeTo(
                tickDelta, index, origin.x, origin.y, origin.z, out)) {
            return true;
        }
        float ox = (float) (entity.getX() - origin.x);
        float oy = (float) (entity.getY() - origin.y);
        float oz = (float) (entity.getZ() - origin.z);
        out[0] = (float) (nodes.renderSnapPrevX[index] + (nodes.renderSnapCurrX[index] - nodes.renderSnapPrevX[index]) * tickDelta) + ox;
        out[1] = (float) (nodes.renderSnapPrevY[index] + (nodes.renderSnapCurrY[index] - nodes.renderSnapPrevY[index]) * tickDelta) + oy;
        out[2] = (float) (nodes.renderSnapPrevZ[index] + (nodes.renderSnapCurrZ[index] - nodes.renderSnapPrevZ[index]) * tickDelta) + oz;
        return true;
    }

    private void renderCone(World world, LowBeamFrame f, Vec3d origin, Matrix4f matrix,
                            VertexConsumerProvider consumers, float fade) {
        long start = System.nanoTime();
        if (!ready) createCookie();
        VertexConsumer buffer = null;
        int x0 = MathHelper.floor(origin.x + lo.x), x1 = MathHelper.floor(origin.x + hi.x);
        int y0 = MathHelper.floor(origin.y + lo.y), y1 = MathHelper.floor(origin.y + hi.y);
        int z0 = MathHelper.floor(origin.z + lo.z), z1 = MathHelper.floor(origin.z + hi.z);
        for (int bx = x0; bx <= x1; bx++) {
            for (int bz = z0; bz <= z1; bz++) {
                for (int by = y0; by <= y1; by++) {
                    p.set((float)(bx - origin.x), (float)(by - origin.y), (float)(bz - origin.z));
                    p.add(.5f, .5f, .5f).sub(f.lamp);
                    // Conservative unit-cube sphere against the four unnormalised cone planes.
                    float d = p.dot(f.forward);
                    if (d < -.87f || d > RANGE + .87f || Math.abs(p.dot(f.side)) > WIDTH*d + 1.01f
                            || Math.abs(p.dot(f.up)) > HEIGHT*d + .9f) continue;
                    blocks++;
                    pos.set(bx, by, bz);
                    var state = world.getBlockState(pos);
                    if (state.getRenderType() == BlockRenderType.INVISIBLE) continue;
                    var shape = state.getCollisionShape(world, pos);
                    if (shape.isEmpty()) continue;
                    Box box = shape.getBoundingBox();
                    min.set((float)(bx-origin.x+box.minX), (float)(by-origin.y+box.minY), (float)(bz-origin.z+box.minZ));
                    max.set((float)(bx-origin.x+box.maxX), (float)(by-origin.y+box.maxY), (float)(bz-origin.z+box.maxZ));
                    for (Direction face : FACES) {
                        int axis = face.getAxis().ordinal();
                        int sign = face.getDirection().offset();
                        float plane = (sign > 0 ? max : min).get(axis);
                        float separation = sign * (f.lamp.get(axis) - plane);
                        if (separation <= 0) continue;
                        neighbor.set(pos, face);
                        boolean boundary = sign > 0 ? box.getMax(face.getAxis()) == 1 : box.getMin(face.getAxis()) == 0;
                        if (boundary && world.getBlockState(neighbor).isOpaqueFullCube(world, neighbor)) continue;
                        int a = (axis + (sign > 0 ? 1 : 2)) % 3, b = 3 - axis - a;
                        if (buffer == null) buffer = consumers.getBuffer(RenderLayer.getEntityShadow(COOKIE));
                        for (int i = 0; i < 4; i++) {
                            p.setComponent(axis, plane).setComponent(a, (i == 1 || i == 2 ? max : min).get(a))
                                    .setComponent(b, (i >= 2 ? max : min).get(b)).sub(f.lamp);
                            float depth = p.dot(f.forward);
                            float inv = .5f / Math.max(.25f, depth);
                            float u = .5f + inv * p.dot(f.side) / WIDTH;
                            float v = .5f - inv * p.dot(f.up) / HEIGHT;
                            float alpha = fade * MathHelper.clamp((RANGE-depth)/7, 0f, 1f)
                                    * MathHelper.clamp(depth-.35f, 0f, 1f)
                                    * (.35f + .17f * Math.min(1, separation / Math.max(1, depth)));
                            p.add(f.lamp).setComponent(axis, plane + sign * .006f);
                            UnderbodyShadowRenderer.emitDecalVertex(buffer, matrix, p.x, p.y, p.z, u, v, alpha, face);
                        }
                        quads++;
                    }
                }
            }
        }
        nanos += System.nanoTime() - start;
        if (++samples == 600) {
            Tawami.LOGGER.info("Low beam CPU per vehicle (600 draws): {} us, {} candidate blocks, {} quads",
                    nanos / 600000, blocks / samples, quads / samples);
            samples = blocks = quads = 0;
            nanos = 0;
        }
    }

    static double squaredDistanceToBox(double px, double py, double pz,
                                       double minX, double minY, double minZ,
                                       double maxX, double maxY, double maxZ) {
        double dx = px < minX ? minX - px : (px > maxX ? px - maxX : 0.0);
        double dy = py < minY ? minY - py : (py > maxY ? py - maxY : 0.0);
        double dz = pz < minZ ? minZ - pz : (pz > maxZ ? pz - maxZ : 0.0);
        return dx * dx + dy * dy + dz * dz;
    }

    static float computeDistanceFade(double distSq) {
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

    private void createCookie() {
        int size = 128;
        var texture = new NativeImageBackedTexture(size, size, false);
        var image = texture.getImage();
        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {
                double h = 2.0*x/(size-1)-1, v = 2.0*y/(size-1)-1;
                // Soft horizontal cutoff just below the horizon, broad foreground spill.
                double cutoff = MathHelper.clamp((v+.16)*12, 0, 1);
                double lobe = (1-h*h) * (1-v*v);
                int alpha = (int)(255 * cutoff * lobe * (1-h*h));
                image.setColor(x, y, alpha << 24 | 0x00cceeff);
            }
        }
        UnderbodyShadowTexturePool.registerDecal(COOKIE, texture);
        texture.upload();
        ready = true;
    }
}
