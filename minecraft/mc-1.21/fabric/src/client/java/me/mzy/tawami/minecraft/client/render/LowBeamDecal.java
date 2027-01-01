package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import net.minecraft.block.BlockRenderType;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import net.minecraft.client.render.VertexConsumerProvider;
import net.minecraft.client.texture.NativeImageBackedTexture;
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

/** Experimental single low beam. Shares AO's interpolated snapshot, lightmap and shadow-pass guard. */
final class LowBeamDecal {
    static final LowBeamDecal INSTANCE = new LowBeamDecal();
    private static final Identifier COOKIE = Identifier.of(Tawami.MOD_ID, "dynamic/low_beam");
    private static final Direction[] FACES = Direction.values();
    private final WeakHashMap<SoftBodyVehicle, LowBeamFrame> frames = new WeakHashMap<>();
    private final BlockPos.Mutable pos = new BlockPos.Mutable(), neighbor = new BlockPos.Mutable();
    private final Vector3f p = new Vector3f(), lo = new Vector3f(), hi = new Vector3f();
    private final Vector3f min = new Vector3f(), max = new Vector3f();
    private boolean ready;
    private int samples, blocks, quads;
    private long nanos;

    void render(World world, SoftBodyVehicle vehicle, Vec3d origin, Matrix4f matrix,
                VertexConsumerProvider consumers, float fade, float[] x, float[] y, float[] z) {
        long start = System.nanoTime();
        LowBeamFrame f = frames.computeIfAbsent(vehicle, ignored -> new LowBeamFrame());
        if (!f.update(vehicle.nodes, vehicle.cameras.refNodes(), x, y, z)) return;
        if (!ready) createCookie();
        VertexConsumer buffer = null;
        lo.set(f.lamp);
        hi.set(f.lamp);
        for (int i = 0; i < 4; i++) {
            p.set(f.lamp).fma(RANGE, f.forward)
                    .fma((i % 2 == 0 ? WIDTH : -WIDTH) * RANGE, f.side)
                    .fma((i < 2 ? HEIGHT : -HEIGHT) * RANGE, f.up);
            lo.min(p);
            hi.max(p);
        }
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
