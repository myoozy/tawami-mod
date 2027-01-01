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
    /** Beyond 24 blocks, skip occlusion and subdivision to keep multi-vehicle cost low. */
    private static final double OCCLUSION_LOD_DISTANCE_SQ = 24.0 * 24.0;
    private static final float SHADOW_SURFACE_BIAS = 0.006f;
    /** Eyes layer lacks VIEW_OFFSET_Z_LAYERING, so use a slightly wider normal bias to prevent Z-fighting. */
    private static final float EYES_SURFACE_BIAS = 0.01f;

    /** Low-resolution projection-space depth buffer (32x16 = 2 KiB, fits in L1 cache). */
    private static final int OCC_W = 32;
    private static final int OCC_H = 16;
    /** Small depth bias beyond an occluder's far corner to prevent wall self-occlusion without detaching shadows. */
    private static final float OCC_BIAS = 0.08f;
    private static final float OCC_FADE_SPAN = 0.35f;
    /** Visibility spread across a quad that triggers 2x2 boundary subdivision to avoid 1-block triangle creases. */
    private static final float OCC_SUBDIV_THRESHOLD = 0.20f;
    /** Only faces steeper than ~22 deg to the beam (walls/barriers, not grazing road) write occluders. */
    private static final float OCC_MIN_INCIDENCE = 0.38f;

    private static final Identifier COOKIE_EYES = Identifier.of(Tawami.MOD_ID, "dynamic/low_beam_eyes");
    private static final Identifier COOKIE_SHADOW = Identifier.of(Tawami.MOD_ID, "dynamic/low_beam");
    private static volatile BlendMode blendMode = BlendMode.EYES;
    private static volatile boolean occlusionEnabled = true;
    /** Max adaptive boundary subdivision depth: 0 = off, 1 = 2x2, 2 = adaptive 4x4. */
    private static final int MAX_SUBDIV_DEPTH = 2;
    private static volatile int boundarySubdivDepth = 2;

    private static final class VehicleBeamState {
        final LowBeamFrame fallbackFrame = new LowBeamFrame();
        final LowBeamSurfaceCache fallbackCache = new LowBeamSurfaceCache();
        final LowBeamSurfaceCache[] clusterCaches = new LowBeamSurfaceCache[VehicleLightClusterer.MAX_CLUSTERS];

        LowBeamSurfaceCache clusterCache(int index) {
            LowBeamSurfaceCache c = clusterCaches[index];
            if (c == null) {
                c = new LowBeamSurfaceCache();
                clusterCaches[index] = c;
            }
            return c;
        }
    }

    private final WeakHashMap<SoftBodyVehicle, VehicleBeamState> states = new WeakHashMap<>();
    private final VehicleLightClusterer clusterer = new VehicleLightClusterer();
    private final VehicleLightCookiePool cookiePool = new VehicleLightCookiePool();
    private long renderFrameSeq;
    private final BlockPos.Mutable pos = new BlockPos.Mutable(), neighbor = new BlockPos.Mutable();
    private final Vector3f p = new Vector3f(), lo = new Vector3f(), hi = new Vector3f();
    private final float[] refSample = new float[3], backSample = new float[3], leftSample = new float[3];
    private final float[] occDepth = new float[OCC_W * OCC_H];
    private static final int SUB_SLOTS = (MAX_SUBDIV_DEPTH + 1) * 9;
    private final float[] subX = new float[SUB_SLOTS], subY = new float[SUB_SLOTS], subZ = new float[SUB_SLOTS];
    private final float[] subU = new float[SUB_SLOTS], subV = new float[SUB_SLOTS];
    private final float[] subD = new float[SUB_SLOTS], subBase = new float[SUB_SLOTS], subVis = new float[SUB_SLOTS];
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

    public static void setBoundarySubdivDepth(int depth) {
        boundarySubdivDepth = MathHelper.clamp(depth, 0, MAX_SUBDIV_DEPTH);
    }

    public static int getBoundarySubdivDepth() {
        return boundarySubdivDepth;
    }

    public static void register() {
        WorldRenderEvents.AFTER_ENTITIES.register(INSTANCE::renderWorld);
    }

    public void clear() {
        states.clear();
        cookiePool.resetOwners();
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
        long frameSeq = ++renderFrameSeq;

        for (SoftBodyVehicle vehicle : TawamiClient.PHYSICS_WORLD.vehicles) {
            PhysicsVehicleEntity entity = ClientVehicleManager.entityFor(vehicle);
            if (entity == null || entity.isRemoved() || entity.getWorld() != world) {
                continue;
            }
            NodeContainer nodes = vehicle.nodes;
            if (nodes.count == 0) {
                continue;
            }
            Vec3d origin = ClientVehicleManager.getRenderedEntityOrigin(entity, tickDelta);
            VehicleBeamState state = states.computeIfAbsent(vehicle, ignored -> new VehicleBeamState());

            if (vehicle.lights.count > 0) {
                renderAuthoredLights(world, worldTime, frameSeq, entity, vehicle, state, origin,
                        cameraPos, frustum, tickDelta, stack, consumers);
                continue;
            }

            // Fallback single low beam for vehicles without authored JBeam SPOTLIGHT props.
            if (vehicle.lamps.hasChannels() && vehicle.lamps.signalValue("lowhighbeam") <= 0.01) {
                continue;
            }
            RefNodes refs = vehicle.cameras.refNodes();
            if (refs == null || !sampleRefNodes(entity, vehicle, refs, origin, tickDelta)) {
                continue;
            }
            LowBeamFrame f = state.fallbackFrame;
            if (!f.update(nodes, refs,
                    refSample[0], refSample[1], refSample[2],
                    backSample[0], backSample[1], backSample[2],
                    leftSample[0], leftSample[1], leftSample[2])) {
                continue;
            }
            renderSingleCone(world, worldTime, f, state.fallbackCache, origin, cameraPos, frustum,
                    stack, consumers, COOKIE_EYES, COOKIE_SHADOW, true);
        }
    }

    private void renderAuthoredLights(World world, long worldTime, long frameSeq,
                                      PhysicsVehicleEntity entity, SoftBodyVehicle vehicle,
                                      VehicleBeamState state, Vec3d origin, Vec3d cameraPos,
                                      Frustum frustum, float tickDelta, MatrixStack stack,
                                      VertexConsumerProvider consumers) {
        NodeContainer nodes = vehicle.nodes;
        int clusterCount = clusterer.evaluateAndCluster(vehicle,
                (nodeIdx, out) -> sampleNode(entity, vehicle, nodes, nodeIdx, origin, tickDelta, out));
        if (clusterCount == 0) {
            return;
        }
        int entityId = entity.getId();
        for (int c = 0; c < clusterCount; c++) {
            VehicleLightClusterer.Cluster cluster = clusterer.cluster(c);
            LowBeamFrame f = cluster.frame;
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

            VehicleLightCookiePool.Slot slot = cookiePool.acquire(entityId, c, frameSeq, cluster);
            if (slot == null) {
                continue;
            }
            boolean allowOcc = cluster.castShadows && distSq <= OCCLUSION_LOD_DISTANCE_SQ;
            stack.push();
            stack.translate(origin.x - cameraPos.x, origin.y - cameraPos.y, origin.z - cameraPos.z);
            renderCone(world, worldTime, f, state.clusterCache(c), origin,
                    stack.peek().getPositionMatrix(), consumers, fade,
                    slot.eyesId, slot.shadowId, allowOcc);
            stack.pop();
        }
    }

    private void renderSingleCone(World world, long worldTime, LowBeamFrame f, LowBeamSurfaceCache cache,
                                  Vec3d origin, Vec3d cameraPos, Frustum frustum,
                                  MatrixStack stack, VertexConsumerProvider consumers,
                                  Identifier eyesTex, Identifier shadowTex, boolean castShadows) {
        f.computeBounds(lo, hi);
        double minX = origin.x + lo.x, minY = origin.y + lo.y, minZ = origin.z + lo.z;
        double maxX = origin.x + hi.x, maxY = origin.y + hi.y, maxZ = origin.z + hi.z;

        double distSq = squaredDistanceToBox(cameraPos.x, cameraPos.y, cameraPos.z,
                minX, minY, minZ, maxX, maxY, maxZ);
        if (distSq > MAX_RENDER_DISTANCE_SQ) {
            return;
        }
        float fade = computeDistanceFade(distSq);
        if (fade <= 0.005f) {
            return;
        }
        if (frustum != null && !frustum.isVisible(new Box(minX, minY, minZ, maxX, maxY, maxZ))) {
            return;
        }

        if (!ready) createCookie();
        boolean allowOcc = castShadows && distSq <= OCCLUSION_LOD_DISTANCE_SQ;
        stack.push();
        stack.translate(origin.x - cameraPos.x, origin.y - cameraPos.y, origin.z - cameraPos.z);
        renderCone(world, worldTime, f, cache, origin, stack.peek().getPositionMatrix(), consumers,
                fade, eyesTex, shadowTex, allowOcc);
        stack.pop();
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

    private void renderCone(World world, long worldTime, LowBeamFrame f, LowBeamSurfaceCache cache,
                            Vec3d origin, Matrix4f matrix, VertexConsumerProvider consumers, float fade,
                            Identifier eyesTex, Identifier shadowTex, boolean allowOcclusion) {
        long start = System.nanoTime();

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
        boolean occ = occlusionEnabled && allowOcclusion;
        int subdiv = allowOcclusion ? boundarySubdivDepth : 0;
        quads += projectCachedFaces(cache, f, originOffX, originOffY, originOffZ, matrix,
                () -> consumers.getBuffer(mode == BlendMode.EYES
                        ? RenderLayer.getEyes(eyesTex)
                        : RenderLayer.getEntityShadow(shadowTex)),
                fade, mode, occ, subdiv);

        nanos += System.nanoTime() - start;
        if (++samples == 600) {
            Tawami.LOGGER.info("Low beam CPU per cluster (600 draws, {}, occ={}, subdiv={}): {} us, cache hit {}%, {} scanned blocks/frame, {} quads",
                    mode, occ, subdiv, nanos / 600000, (cacheHits * 100) / samples, scannedBlocks / samples, quads / samples);
            samples = cacheHits = scannedBlocks = quads = 0;
            nanos = 0;
        }
    }

    int projectCachedFaces(LowBeamSurfaceCache cache, LowBeamFrame f,
                           float originOffX, float originOffY, float originOffZ,
                           Matrix4f matrix, Supplier<VertexConsumer> bufferSupplier, float fade) {
        return projectCachedFaces(cache, f, originOffX, originOffY, originOffZ, matrix, bufferSupplier,
                fade, blendMode, occlusionEnabled, boundarySubdivDepth);
    }

    int projectCachedFaces(LowBeamSurfaceCache cache, LowBeamFrame f,
                           float originOffX, float originOffY, float originOffZ,
                           Matrix4f matrix, Supplier<VertexConsumer> bufferSupplier, float fade,
                           BlendMode mode) {
        return projectCachedFaces(cache, f, originOffX, originOffY, originOffZ, matrix, bufferSupplier,
                fade, mode, occlusionEnabled, boundarySubdivDepth);
    }

    int projectCachedFaces(LowBeamSurfaceCache cache, LowBeamFrame f,
                           float originOffX, float originOffY, float originOffZ,
                           Matrix4f matrix, Supplier<VertexConsumer> bufferSupplier, float fade,
                           BlendMode mode, boolean useOcclusion) {
        return projectCachedFaces(cache, f, originOffX, originOffY, originOffZ, matrix, bufferSupplier,
                fade, mode, useOcclusion, boundarySubdivDepth);
    }

    int projectCachedFaces(LowBeamSurfaceCache cache, LowBeamFrame f,
                           float originOffX, float originOffY, float originOffZ,
                           Matrix4f matrix, Supplier<VertexConsumer> bufferSupplier, float fade,
                           BlendMode mode, boolean useOcclusion, int subdivDepth) {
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
        float coneRange = f.range;
        float coneWidth = f.width;
        float coneHeight = f.height;
        float invRange = 1f / Math.max(1f, coneRange);
        float invWidth = 0.5f / coneWidth;
        float invHeight = 0.5f / coneHeight;

        byte[] faceBits = cache.faceBits;
        float[] planes = cache.plane;
        float[] a0Arr = cache.a0, a1Arr = cache.a1;
        float[] b0Arr = cache.b0, b1Arr = cache.b1;

        boolean additive = mode == BlendMode.EYES;
        float surfaceBias = additive ? EYES_SURFACE_BIAS : SHADOW_SURFACE_BIAS;

        if (useOcclusion) {
            Arrays.fill(occDepth, coneRange + 2f);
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
            if (d < -0.87f || d > coneRange + 0.87f
                    || Math.abs(rcx * sx + rcy * sy + rcz * sz) > coneWidth * d + 1.01f
                    || Math.abs(rcx * ux + rcy * uy + rcz * uz) > coneHeight * d + 0.9f) {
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

                // Radial Euclidean distance gives a smooth round arc at the beam end instead of a flat line.
                float dist = (float) Math.sqrt(rx * rx + ry * ry + rz * rz);
                float radial = MathHelper.clamp(1f - dist * invRange, 0f, 1f);
                float intensity = fade * (radial * radial)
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

        // Pass 2: C1 3x3 B-spline occlusion lookup with adaptive 2x2 boundary subdivision.
        VertexConsumer buffer = null;
        int emitted = 0;
        float invFadeSpan = 1f / OCC_FADE_SPAN;
        for (int q = 0; q < visCount; q++) {
            int base = q << 2;
            Direction face = FACES[visFace[q]];
            if (useOcclusion) {
                float c0 = visIntensity[base];
                float c1 = visIntensity[base + 1];
                float c2 = visIntensity[base + 2];
                float c3 = visIntensity[base + 3];
                float v0 = sampleOcclusionBSpline(visU[base], visV[base], visDepth[base], invFadeSpan);
                float v1 = sampleOcclusionBSpline(visU[base + 1], visV[base + 1], visDepth[base + 1], invFadeSpan);
                float v2 = sampleOcclusionBSpline(visU[base + 2], visV[base + 2], visDepth[base + 2], invFadeSpan);
                float v3 = sampleOcclusionBSpline(visU[base + 3], visV[base + 3], visDepth[base + 3], invFadeSpan);
                float minVis = Math.min(Math.min(v0, v1), Math.min(v2, v3));
                float maxVis = Math.max(Math.max(v0, v1), Math.max(v2, v3));

                if (subdivDepth > 0 && maxVis - minVis >= OCC_SUBDIV_THRESHOLD) {
                    if (buffer == null) {
                        buffer = bufferSupplier.get();
                    }
                    int level = Math.min(subdivDepth, MAX_SUBDIV_DEPTH);
                    int off = level * 9;
                    setSubFromVis(off, base, v0);
                    setSubFromVis(off + 2, base + 1, v1);
                    setSubFromVis(off + 8, base + 2, v2);
                    setSubFromVis(off + 6, base + 3, v3);
                    emitted += subdivideGrid(buffer, matrix, face, additive, invFadeSpan, level);
                    continue;
                }

                c0 *= v0; c1 *= v1; c2 *= v2; c3 *= v3;
                visIntensity[base] = c0;
                visIntensity[base + 1] = c1;
                visIntensity[base + 2] = c2;
                visIntensity[base + 3] = c3;
                if (c0 <= 0.002f && c1 <= 0.002f && c2 <= 0.002f && c3 <= 0.002f) {
                    continue;
                }
            }

            if (buffer == null) {
                buffer = bufferSupplier.get();
            }
            emitQuad(buffer, matrix, base, face, additive);
            emitted++;
        }
        return emitted;
    }

    private void emitQuad(VertexConsumer buffer, Matrix4f matrix, int base, Direction face, boolean additive) {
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
    }

    /**
     * Recursively splits a shadow-boundary quad into 2x2 sub-quads (3x3 grid at
     * {@code sub*[level*9 .. level*9+8]}), only recursing further on sub-cells
     * that still straddle the shadow contour.
     */
    private int subdivideGrid(VertexConsumer buffer, Matrix4f matrix, Direction face,
                              boolean additive, float invFadeSpan, int level) {
        int off = level * 9;
        int c0 = off, c2 = off + 2, c6 = off + 6, c8 = off + 8;
        setSubMid(off + 1, c0, c2, invFadeSpan);
        setSubMid(off + 5, c2, c8, invFadeSpan);
        setSubMid(off + 7, c6, c8, invFadeSpan);
        setSubMid(off + 3, c0, c6, invFadeSpan);
        setSubCenter(off + 4, c0, c2, c8, c6, invFadeSpan);

        int emitted = 0;
        emitted += emitOrRecurseCell(buffer, matrix, face, additive, invFadeSpan, level, off, off + 1, off + 4, off + 3);
        emitted += emitOrRecurseCell(buffer, matrix, face, additive, invFadeSpan, level, off + 1, off + 2, off + 5, off + 4);
        emitted += emitOrRecurseCell(buffer, matrix, face, additive, invFadeSpan, level, off + 3, off + 4, off + 7, off + 6);
        emitted += emitOrRecurseCell(buffer, matrix, face, additive, invFadeSpan, level, off + 4, off + 5, off + 8, off + 7);
        return emitted;
    }

    private int emitOrRecurseCell(VertexConsumer buffer, Matrix4f matrix, Direction face,
                                  boolean additive, float invFadeSpan, int level,
                                  int a, int b, int c, int d) {
        float va = subVis[a], vb = subVis[b], vc = subVis[c], vd = subVis[d];
        if (level > 1) {
            float minV = Math.min(Math.min(va, vb), Math.min(vc, vd));
            float maxV = Math.max(Math.max(va, vb), Math.max(vc, vd));
            if (maxV - minV >= OCC_SUBDIV_THRESHOLD) {
                int nextLevel = level - 1;
                int nextOff = nextLevel * 9;
                copySub(nextOff, a);
                copySub(nextOff + 2, b);
                copySub(nextOff + 8, c);
                copySub(nextOff + 6, d);
                return subdivideGrid(buffer, matrix, face, additive, invFadeSpan, nextLevel);
            }
        }
        float ca = subBase[a] * va, cb = subBase[b] * vb, cc = subBase[c] * vc, cd = subBase[d] * vd;
        if (ca <= 0.002f && cb <= 0.002f && cc <= 0.002f && cd <= 0.002f) {
            return 0;
        }
        emitSubVertex(buffer, matrix, face, additive, a, ca);
        emitSubVertex(buffer, matrix, face, additive, b, cb);
        emitSubVertex(buffer, matrix, face, additive, c, cc);
        emitSubVertex(buffer, matrix, face, additive, d, cd);
        return 1;
    }

    private void setSubFromVis(int dst, int src, float vis) {
        subX[dst] = visX[src];
        subY[dst] = visY[src];
        subZ[dst] = visZ[src];
        subU[dst] = visU[src];
        subV[dst] = visV[src];
        subD[dst] = visDepth[src];
        subBase[dst] = visIntensity[src];
        subVis[dst] = vis;
    }

    private void copySub(int dst, int src) {
        subX[dst] = subX[src];
        subY[dst] = subY[src];
        subZ[dst] = subZ[src];
        subU[dst] = subU[src];
        subV[dst] = subV[src];
        subD[dst] = subD[src];
        subBase[dst] = subBase[src];
        subVis[dst] = subVis[src];
    }

    private void setSubMid(int dst, int a, int b, float invFadeSpan) {
        subX[dst] = 0.5f * (subX[a] + subX[b]);
        subY[dst] = 0.5f * (subY[a] + subY[b]);
        subZ[dst] = 0.5f * (subZ[a] + subZ[b]);
        float u = 0.5f * (subU[a] + subU[b]);
        float v = 0.5f * (subV[a] + subV[b]);
        float d = 0.5f * (subD[a] + subD[b]);
        subU[dst] = u;
        subV[dst] = v;
        subD[dst] = d;
        subBase[dst] = 0.5f * (subBase[a] + subBase[b]);
        subVis[dst] = sampleOcclusionBSpline(u, v, d, invFadeSpan);
    }

    private void setSubCenter(int dst, int i0, int i1, int i2, int i3, float invFadeSpan) {
        subX[dst] = 0.25f * (subX[i0] + subX[i1] + subX[i2] + subX[i3]);
        subY[dst] = 0.25f * (subY[i0] + subY[i1] + subY[i2] + subY[i3]);
        subZ[dst] = 0.25f * (subZ[i0] + subZ[i1] + subZ[i2] + subZ[i3]);
        float u = 0.25f * (subU[i0] + subU[i1] + subU[i2] + subU[i3]);
        float v = 0.25f * (subV[i0] + subV[i1] + subV[i2] + subV[i3]);
        float d = 0.25f * (subD[i0] + subD[i1] + subD[i2] + subD[i3]);
        subU[dst] = u;
        subV[dst] = v;
        subD[dst] = d;
        subBase[dst] = 0.25f * (subBase[i0] + subBase[i1] + subBase[i2] + subBase[i3]);
        subVis[dst] = sampleOcclusionBSpline(u, v, d, invFadeSpan);
    }

    private void emitSubVertex(VertexConsumer buffer, Matrix4f matrix, Direction face, boolean additive,
                               int idx, float c) {
        if (additive) {
            UnderbodyShadowRenderer.emitDecalVertex(buffer, matrix, subX[idx], subY[idx], subZ[idx],
                    subU[idx], subV[idx], c, c, c, c, face);
        } else {
            UnderbodyShadowRenderer.emitDecalVertex(buffer, matrix, subX[idx], subY[idx], subZ[idx],
                    subU[idx], subV[idx], c, face);
        }
    }

    /**
     * C1-continuous 3x3 quadratic B-spline PCF over the 32x16 occlusion grid.
     * The three weights per axis sum identically to 1.0 with zero divisions.
     */
    private float sampleOcclusionBSpline(float u, float v, float depth, float invFadeSpan) {
        float fx = u * OCC_W - 0.5f;
        float fy = v * OCC_H - 0.5f;
        int cx = Math.round(fx);
        int cy = Math.round(fy);
        float sx = fx - cx;
        float sy = fy - cy;

        float wx0 = 0.5f * (0.5f - sx) * (0.5f - sx);
        float wx1 = 0.75f - sx * sx;
        float wx2 = 0.5f * (0.5f + sx) * (0.5f + sx);

        float wy0 = 0.5f * (0.5f - sy) * (0.5f - sy);
        float wy1 = 0.75f - sy * sy;
        float wy2 = 0.5f * (0.5f + sy) * (0.5f + sy);

        int x0 = MathHelper.clamp(cx - 1, 0, OCC_W - 1);
        int x1 = MathHelper.clamp(cx, 0, OCC_W - 1);
        int x2 = MathHelper.clamp(cx + 1, 0, OCC_W - 1);
        int r0 = MathHelper.clamp(cy - 1, 0, OCC_H - 1) * OCC_W;
        int r1 = MathHelper.clamp(cy, 0, OCC_H - 1) * OCC_W;
        int r2 = MathHelper.clamp(cy + 1, 0, OCC_H - 1) * OCC_W;

        float row0 = wx0 * cellVisibility(depth, occDepth[r0 + x0], invFadeSpan)
                + wx1 * cellVisibility(depth, occDepth[r0 + x1], invFadeSpan)
                + wx2 * cellVisibility(depth, occDepth[r0 + x2], invFadeSpan);
        float row1 = wx0 * cellVisibility(depth, occDepth[r1 + x0], invFadeSpan)
                + wx1 * cellVisibility(depth, occDepth[r1 + x1], invFadeSpan)
                + wx2 * cellVisibility(depth, occDepth[r1 + x2], invFadeSpan);
        float row2 = wx0 * cellVisibility(depth, occDepth[r2 + x0], invFadeSpan)
                + wx1 * cellVisibility(depth, occDepth[r2 + x1], invFadeSpan)
                + wx2 * cellVisibility(depth, occDepth[r2 + x2], invFadeSpan);
        return wy0 * row0 + wy1 * row1 + wy2 * row2;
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
