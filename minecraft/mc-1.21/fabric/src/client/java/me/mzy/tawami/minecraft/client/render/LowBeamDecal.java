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

import java.util.Arrays;
import java.util.WeakHashMap;
import java.util.function.Supplier;

import static me.mzy.tawami.minecraft.client.render.LowBeamFrame.HEIGHT;
import static me.mzy.tawami.minecraft.client.render.LowBeamFrame.RANGE;
import static me.mzy.tawami.minecraft.client.render.LowBeamFrame.WIDTH;
import static me.mzy.tawami.minecraft.client.render.LowBeamSurfaceCache.FACES;
import static me.mzy.tawami.minecraft.client.render.LowBeamSurfaceCache.FACE_A;
import static me.mzy.tawami.minecraft.client.render.LowBeamSurfaceCache.FACE_AXIS;
import static me.mzy.tawami.minecraft.client.render.LowBeamSurfaceCache.FACE_B;
import static me.mzy.tawami.minecraft.client.render.LowBeamSurfaceCache.FACE_MASK;
import static me.mzy.tawami.minecraft.client.render.LowBeamSurfaceCache.FACE_SIGN;
import static me.mzy.tawami.minecraft.client.render.LowBeamSurfaceCache.FULL_CUBE_FLAG;

/**
 * Experimental single low beam decoupled from vehicle entity rendering via
 * {@link WorldRenderEvents#AFTER_ENTITIES}, using independent light-cone frustum culling
 * and per-vehicle receiving-surface caching with every-frame 6DOF projection.
 */
public final class LowBeamDecal {
    public static final LowBeamDecal INSTANCE = new LowBeamDecal();

    public enum BlendMode {
        /** Additive fullbright via {@link RenderLayer#getEyes}: RGB carries beam + falloff, border is black. */
        EYES,
        /** Legacy alpha-blended shadow layer via {@link RenderLayer#getEntityShadow} for A/B comparison. */
        SHADOW
    }

    private static final double MAX_RENDER_DISTANCE = 48.0;
    private static final double MAX_RENDER_DISTANCE_SQ = MAX_RENDER_DISTANCE * MAX_RENDER_DISTANCE;
    private static final double FADE_START_DISTANCE = 32.0;
    private static final float SHADOW_SURFACE_BIAS = 0.006f;
    /** Eyes layer lacks VIEW_OFFSET_Z_LAYERING, so use a slightly wider normal bias to prevent Z-fighting. */
    private static final float EYES_SURFACE_BIAS = 0.01f;

    /** Low-resolution projection-space depth buffer (48x24 = 4.5 KiB, fits in L1 cache). */
    private static final int OCC_W = 48;
    private static final int OCC_H = 24;
    /** Depth bias (blocks) beyond an occluder's far corner to avoid self-occlusion. */
    private static final float OCC_BIAS = 0.65f;
    private static final float OCC_FADE_SPAN = 0.75f;
    /** Only faces steeper than ~22 deg to the beam (walls/barriers, not grazing road) write occluders. */
    private static final float OCC_MIN_INCIDENCE = 0.38f;

    private static final Identifier COOKIE_EYES = Identifier.of(Tawami.MOD_ID, "dynamic/low_beam_eyes");
    private static final Identifier COOKIE_SHADOW = Identifier.of(Tawami.MOD_ID, "dynamic/low_beam");
    private static volatile BlendMode blendMode = BlendMode.EYES;
    private static volatile boolean occlusionEnabled = true;

    private static final class VehicleBeamState {
        final LowBeamFrame frame = new LowBeamFrame();
        final LowBeamSurfaceCache cache = new LowBeamSurfaceCache();
    }

    private final WeakHashMap<SoftBodyVehicle, VehicleBeamState> states = new WeakHashMap<>();
    private final BlockPos.Mutable pos = new BlockPos.Mutable(), neighbor = new BlockPos.Mutable();
    private final Vector3f p = new Vector3f(), lo = new Vector3f(), hi = new Vector3f();
    private final float[] refSample = new float[3], backSample = new float[3], leftSample = new float[3];
    private final float[] occDepth = new float[OCC_W * OCC_H];
    private byte[] visFace = new byte[256];
    private float[] visX = new float[256 * 4], visY = new float[256 * 4], visZ = new float[256 * 4];
    private float[] visU = new float[256 * 4], visV = new float[256 * 4];
    private float[] visDepth = new float[256 * 4], visIntensity = new float[256 * 4];
    private boolean ready;
    private int samples, cacheHits, scannedBlocks, quads;
    private long nanos;

    private LowBeamDecal() {
    }

    public static void setBlendMode(BlendMode mode) {
        blendMode = mode != null ? mode : BlendMode.EYES;
    }

    public static BlendMode getBlendMode() {
        return blendMode;
    }

    public static void setOcclusionEnabled(boolean enabled) {
        occlusionEnabled = enabled;
    }

    public static boolean isOcclusionEnabled() {
        return occlusionEnabled;
    }

    public static void register() {
        WorldRenderEvents.AFTER_ENTITIES.register(INSTANCE::renderWorld);
    }

    public void clear() {
        states.clear();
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
        long worldTime = world.getTime();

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
            VehicleBeamState state = states.computeIfAbsent(vehicle, ignored -> new VehicleBeamState());
            LowBeamFrame f = state.frame;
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
            renderCone(world, worldTime, state, origin, stack.peek().getPositionMatrix(), consumers, fade);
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

    private void renderCone(World world, long worldTime, VehicleBeamState state, Vec3d origin,
                            Matrix4f matrix, VertexConsumerProvider consumers, float fade) {
        long start = System.nanoTime();
        if (!ready) createCookie();
        LowBeamFrame f = state.frame;
        LowBeamSurfaceCache cache = state.cache;

        double lampWorldX = origin.x + f.lamp.x;
        double lampWorldY = origin.y + f.lamp.y;
        double lampWorldZ = origin.z + f.lamp.z;
        if (cache.isValid(world, worldTime, lampWorldX, lampWorldY, lampWorldZ, f)) {
            cacheHits++;
        } else {
            scannedBlocks += cache.rebuild(world, worldTime, origin, f, pos, neighbor, p);
        }

        float originOffX = (float) (origin.x - cache.baseX);
        float originOffY = (float) (origin.y - cache.baseY);
        float originOffZ = (float) (origin.z - cache.baseZ);
        BlendMode mode = blendMode;
        boolean occ = occlusionEnabled;
        quads += projectCachedFaces(cache, f, originOffX, originOffY, originOffZ, matrix,
                () -> consumers.getBuffer(mode == BlendMode.EYES
                        ? RenderLayer.getEyes(COOKIE_EYES)
                        : RenderLayer.getEntityShadow(COOKIE_SHADOW)),
                fade, mode, occ);

        nanos += System.nanoTime() - start;
        if (++samples == 600) {
            Tawami.LOGGER.info("Low beam CPU per vehicle (600 draws, {}, occ={}): {} us, cache hit {}%, {} scanned blocks/frame, {} quads",
                    mode, occ, nanos / 600000, (cacheHits * 100) / samples, scannedBlocks / samples, quads / samples);
            samples = cacheHits = scannedBlocks = quads = 0;
            nanos = 0;
        }
    }

    int projectCachedFaces(LowBeamSurfaceCache cache, LowBeamFrame f,
                           float originOffX, float originOffY, float originOffZ,
                           Matrix4f matrix, Supplier<VertexConsumer> bufferSupplier, float fade) {
        return projectCachedFaces(cache, f, originOffX, originOffY, originOffZ, matrix, bufferSupplier,
                fade, blendMode, occlusionEnabled);
    }

    int projectCachedFaces(LowBeamSurfaceCache cache, LowBeamFrame f,
                           float originOffX, float originOffY, float originOffZ,
                           Matrix4f matrix, Supplier<VertexConsumer> bufferSupplier, float fade,
                           BlendMode mode) {
        return projectCachedFaces(cache, f, originOffX, originOffY, originOffZ, matrix, bufferSupplier,
                fade, mode, occlusionEnabled);
    }

    int projectCachedFaces(LowBeamSurfaceCache cache, LowBeamFrame f,
                           float originOffX, float originOffY, float originOffZ,
                           Matrix4f matrix, Supplier<VertexConsumer> bufferSupplier, float fade,
                           BlendMode mode, boolean useOcclusion) {
        int faceCount = cache.count;
        if (faceCount == 0) {
            return 0;
        }
        float lampX = originOffX + f.lamp.x;
        float lampY = originOffY + f.lamp.y;
        float lampZ = originOffZ + f.lamp.z;
        float fx = f.forward.x, fy = f.forward.y, fz = f.forward.z;
        float sx = f.side.x, sy = f.side.y, sz = f.side.z;
        float ux = f.up.x, uy = f.up.y, uz = f.up.z;
        float invWidth = 0.5f / WIDTH;
        float invHeight = 0.5f / HEIGHT;

        byte[] faceBits = cache.faceBits;
        float[] planes = cache.plane;
        float[] a0Arr = cache.a0, a1Arr = cache.a1;
        float[] b0Arr = cache.b0, b1Arr = cache.b1;

        boolean additive = mode == BlendMode.EYES;
        float surfaceBias = additive ? EYES_SURFACE_BIAS : SHADOW_SURFACE_BIAS;

        if (useOcclusion) {
            Arrays.fill(occDepth, RANGE + 2f);
        }

        int visCount = 0;

        // Pass 1: project visible faces once and populate the 32x16 occluder depth grid.
        for (int idx = 0; idx < faceCount; idx++) {
            int bits = faceBits[idx];
            int fi = bits & FACE_MASK;
            int axis = FACE_AXIS[fi];
            int sign = FACE_SIGN[fi];
            float planeVal = planes[idx];
            float lampAxis = axis == 0 ? lampX : (axis == 1 ? lampY : lampZ);
            float separation = sign * (lampAxis - planeVal);
            if (separation <= 0f) {
                continue;
            }

            int a = FACE_A[fi];
            int b = FACE_B[fi];
            float a0 = a0Arr[idx], a1 = a1Arr[idx];
            float b0 = b0Arr[idx], b1 = b1Arr[idx];
            float ca = 0.5f * (a0 + a1);
            float cb = 0.5f * (b0 + b1);
            p.setComponent(axis, planeVal).setComponent(a, ca).setComponent(b, cb);
            float rcx = p.x - lampX, rcy = p.y - lampY, rcz = p.z - lampZ;
            float d = rcx * fx + rcy * fy + rcz * fz;
            if (d < -0.87f || d > RANGE + 0.87f
                    || Math.abs(rcx * sx + rcy * sy + rcz * sz) > WIDTH * d + 1.01f
                    || Math.abs(rcx * ux + rcy * uy + rcz * uz) > HEIGHT * d + 0.9f) {
                continue;
            }

            if (visCount == visFace.length) {
                growVisibleScratch(visCount << 1);
            }
            int base = visCount << 2;
            float biasedPlane = planeVal + sign * surfaceBias;
            boolean anyUIn0 = false, anyUIn1 = false;
            boolean anyVIn0 = false, anyVIn1 = false;
            boolean anyLit = false;
            boolean allInFront = true;
            float uMin = Float.POSITIVE_INFINITY, uMax = Float.NEGATIVE_INFINITY;
            float vMin = Float.POSITIVE_INFINITY, vMax = Float.NEGATIVE_INFINITY;
            float dMax = Float.NEGATIVE_INFINITY;

            for (int i = 0; i < 4; i++) {
                float va = (i == 1 || i == 2) ? a1 : a0;
                float vb = (i >= 2) ? b1 : b0;
                p.setComponent(axis, planeVal).setComponent(a, va).setComponent(b, vb);
                float rx = p.x - lampX, ry = p.y - lampY, rz = p.z - lampZ;
                float depth = rx * fx + ry * fy + rz * fz;
                float invDepth = 1f / Math.max(0.25f, depth);
                float u = 0.5f + (rx * sx + ry * sy + rz * sz) * invDepth * invWidth;
                float v = 0.5f - (rx * ux + ry * uy + rz * uz) * invDepth * invHeight;
                if (u >= 0f) anyUIn0 = true;
                if (u <= 1f) anyUIn1 = true;
                if (v >= 0f) anyVIn0 = true;
                if (v <= 1f) anyVIn1 = true;
                if (depth <= 0.35f) allInFront = false;
                if (u < uMin) uMin = u;
                if (u > uMax) uMax = u;
                if (v < vMin) vMin = v;
                if (v > vMax) vMax = v;
                if (depth > dMax) dMax = depth;

                float intensity = fade * MathHelper.clamp((RANGE - depth) / 7f, 0f, 1f)
                        * MathHelper.clamp(depth - 0.35f, 0f, 1f)
                        * (0.35f + 0.17f * Math.min(1f, separation / Math.max(1f, depth)));
                if (intensity > 0.002f) anyLit = true;
                p.setComponent(axis, biasedPlane);
                int vi = base + i;
                visX[vi] = p.x - originOffX;
                visY[vi] = p.y - originOffY;
                visZ[vi] = p.z - originOffZ;
                visU[vi] = u;
                visV[vi] = v;
                visDepth[vi] = depth;
                visIntensity[vi] = intensity;
            }

            if (!anyLit || !anyUIn0 || !anyUIn1 || !anyVIn0 || !anyVIn1) {
                continue;
            }
            visFace[visCount++] = (byte) fi;

            if (useOcclusion && allInFront && (bits & FULL_CUBE_FLAG) != 0
                    && separation > OCC_MIN_INCIDENCE * d) {
                int gx0 = Math.max(0, MathHelper.ceil(uMin * OCC_W - 0.5f));
                int gx1 = Math.min(OCC_W - 1, MathHelper.floor(uMax * OCC_W - 0.5f));
                int gy0 = Math.max(0, MathHelper.ceil(vMin * OCC_H - 0.5f));
                int gy1 = Math.min(OCC_H - 1, MathHelper.floor(vMax * OCC_H - 0.5f));
                if (gx0 <= gx1 && gy0 <= gy1) {
                    float occVal = dMax + OCC_BIAS;
                    for (int gy = gy0; gy <= gy1; gy++) {
                        int row = gy * OCC_W;
                        for (int gx = gx0; gx <= gx1; gx++) {
                            int cell = row + gx;
                            if (occVal < occDepth[cell]) {
                                occDepth[cell] = occVal;
                            }
                        }
                    }
                }
            }
        }

        if (visCount == 0) {
            return 0;
        }

        // Pass 2: bilinear PCF lookup on the occlusion mask (when enabled) and emit surviving quads.
        VertexConsumer buffer = null;
        int emitted = 0;
        float invFadeSpan = 1f / OCC_FADE_SPAN;
        for (int q = 0; q < visCount; q++) {
            int base = q << 2;
            if (useOcclusion) {
                boolean anyLit = false;
                for (int i = 0; i < 4; i++) {
                    int vi = base + i;
                    float intensity = visIntensity[vi];
                    if (intensity <= 0.002f) {
                        continue;
                    }
                    float vis = sampleOcclusionPcf(visU[vi], visV[vi], visDepth[vi], invFadeSpan);
                    intensity *= vis;
                    visIntensity[vi] = intensity;
                    if (intensity > 0.002f) {
                        anyLit = true;
                    }
                }
                if (!anyLit) {
                    continue;
                }
            }

            if (buffer == null) {
                buffer = bufferSupplier.get();
            }
            Direction face = FACES[visFace[q]];
            if (additive) {
                for (int i = 0; i < 4; i++) {
                    int vi = base + i;
                    float c = visIntensity[vi];
                    UnderbodyShadowRenderer.emitDecalVertex(buffer, matrix, visX[vi], visY[vi], visZ[vi],
                            visU[vi], visV[vi], c, c, c, c, face);
                }
            } else {
                for (int i = 0; i < 4; i++) {
                    int vi = base + i;
                    UnderbodyShadowRenderer.emitDecalVertex(buffer, matrix, visX[vi], visY[vi], visZ[vi],
                            visU[vi], visV[vi], visIntensity[vi], face);
                }
            }
            emitted++;
        }
        return emitted;
    }

    /** 2x2 bilinear PCF visibility in [0, 1] to soften shadow edges across cell boundaries. */
    private float sampleOcclusionPcf(float u, float v, float depth, float invFadeSpan) {
        float fx = u * OCC_W - 0.5f;
        float fy = v * OCC_H - 0.5f;
        int x0 = MathHelper.floor(fx);
        int y0 = MathHelper.floor(fy);
        float tx = fx - x0;
        float ty = fy - y0;
        int cx0 = MathHelper.clamp(x0, 0, OCC_W - 1);
        int cx1 = MathHelper.clamp(x0 + 1, 0, OCC_W - 1);
        int cy0 = MathHelper.clamp(y0, 0, OCC_H - 1);
        int cy1 = MathHelper.clamp(y0 + 1, 0, OCC_H - 1);
        int row0 = cy0 * OCC_W;
        int row1 = cy1 * OCC_W;
        float v00 = cellVisibility(depth, occDepth[row0 + cx0], invFadeSpan);
        float v10 = cellVisibility(depth, occDepth[row0 + cx1], invFadeSpan);
        float v01 = cellVisibility(depth, occDepth[row1 + cx0], invFadeSpan);
        float v11 = cellVisibility(depth, occDepth[row1 + cx1], invFadeSpan);
        float top = v00 + (v10 - v00) * tx;
        float bot = v01 + (v11 - v01) * tx;
        return top + (bot - top) * ty;
    }

    private static float cellVisibility(float depth, float occ, float invFadeSpan) {
        float over = depth - occ;
        if (over <= 0f) {
            return 1f;
        }
        if (over >= OCC_FADE_SPAN) {
            return 0f;
        }
        return 1f - over * invFadeSpan;
    }

    private void growVisibleScratch(int newCap) {
        visFace = Arrays.copyOf(visFace, newCap);
        int verts = newCap << 2;
        visX = Arrays.copyOf(visX, verts);
        visY = Arrays.copyOf(visY, verts);
        visZ = Arrays.copyOf(visZ, verts);
        visU = Arrays.copyOf(visU, verts);
        visV = Arrays.copyOf(visV, verts);
        visDepth = Arrays.copyOf(visDepth, verts);
        visIntensity = Arrays.copyOf(visIntensity, verts);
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

    static double cookiePattern(int x, int y, int size) {
        if (x <= 0 || x >= size - 1 || y <= 0 || y >= size - 1) {
            return 0.0;
        }
        double h = 2.0 * x / (size - 1) - 1.0;
        double v = 2.0 * y / (size - 1) - 1.0;
        // Soft horizontal cutoff just below the horizon, broad foreground spill.
        double cutoff = MathHelper.clamp((v + 0.16) * 12.0, 0.0, 1.0);
        double lobe = (1.0 - h * h) * (1.0 - v * v);
        return MathHelper.clamp(cutoff * lobe * (1.0 - h * h), 0.0, 1.0);
    }

    /** Additive cookie texel (ABGR): premultiplied warm-white RGB with guaranteed black border. */
    static int eyesCookieAbgr(int x, int y, int size) {
        double intensity = cookiePattern(x, y, size);
        if (intensity <= 0.0) {
            return 0;
        }
        // Warm halogen tint (R=0xff, G=0xee, B=0xcc) scaled into RGB for GL_ONE, GL_ONE blending.
        int r = (int) (255.0 * intensity);
        int g = (int) (238.0 * intensity);
        int b = (int) (204.0 * intensity);
        int a = (int) (255.0 * intensity);
        return (a << 24) | (b << 16) | (g << 8) | r;
    }

    /** Legacy entity-shadow cookie texel (ABGR): unpremultiplied RGB + pattern in alpha. */
    static int shadowCookieAbgr(int x, int y, int size) {
        int alpha = (int) (255.0 * cookiePattern(x, y, size));
        return (alpha << 24) | 0x00cceeff;
    }

    private void createCookie() {
        int size = 128;
        var eyesTex = new NativeImageBackedTexture(size, size, false);
        var shadowTex = new NativeImageBackedTexture(size, size, false);
        var eyesImg = eyesTex.getImage();
        var shadowImg = shadowTex.getImage();
        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {
                eyesImg.setColor(x, y, eyesCookieAbgr(x, y, size));
                shadowImg.setColor(x, y, shadowCookieAbgr(x, y, size));
            }
        }
        UnderbodyShadowTexturePool.registerDecal(COOKIE_EYES, eyesTex);
        eyesTex.upload();
        UnderbodyShadowTexturePool.registerDecal(COOKIE_SHADOW, shadowTex);
        shadowTex.upload();
        ready = true;
    }
}
