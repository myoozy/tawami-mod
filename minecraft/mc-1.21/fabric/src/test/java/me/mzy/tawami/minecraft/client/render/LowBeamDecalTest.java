package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.VehicleCameraData.RefNodes;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import net.minecraft.client.render.VertexConsumerProvider;
import net.minecraft.util.math.Direction;
import net.minecraft.util.shape.VoxelShape;
import net.minecraft.util.shape.VoxelShapes;
import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3f;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class LowBeamDecalTest {

    private static LowBeamFrame createDefaultFrame() {
        var n = new NodeContainer();
        n.count = 5;
        n.baseZ[1] = -1;
        n.baseX[2] = 1;
        n.baseY[3] = 1;
        n.baseX[4] = -1;
        n.baseZ[4] = 2;
        var refs = new RefNodes(0, 1, 2, 3);
        var f = new LowBeamFrame();
        assertTrue(f.update(n, refs, n.baseX, n.baseY, n.baseZ));
        return f;
    }

    private static LowBeamSurfaceCache buildFlatRoadAndWallCache(LowBeamFrame f, boolean includeWall) {
        var cache = new LowBeamSurfaceCache();
        cache.reset(null, 100L, f.lamp.x, f.lamp.y, f.lamp.z, f);
        int upOrd = Direction.UP.ordinal();
        int northOrd = Direction.NORTH.ordinal();
        // 24x24 flat road surface at y = 0 relative to lamp base.
        for (int bx = -12; bx <= 12; bx++) {
            for (int bz = -2; bz <= 20; bz++) {
                float x0 = bx - cache.baseX;
                float z0 = bz - cache.baseZ;
                float yTop = 0f - cache.baseY;
                // Direction.UP: axis=1, sign=+1, a=2(Z), b=0(X)
                cache.addFace(upOrd, true, yTop, z0, z0 + 1f, x0, x0 + 1f);
            }
        }
        if (includeWall) {
            // 10-wide, 3-tall wall across the road at z = 8 (facing -Z = NORTH).
            for (int bx = -5; bx <= 4; bx++) {
                for (int by = 0; by < 3; by++) {
                    float x0 = bx - cache.baseX;
                    float y0 = by - cache.baseY;
                    float zPlane = 8f - cache.baseZ;
                    // Direction.NORTH: axis=2, sign=-1, a=1(Y), b=0(X)
                    cache.addFace(northOrd, true, zPlane, y0, y0 + 1f, x0, x0 + 1f);
                }
            }
        }
        return cache;
    }

    private static final class CountingConsumer implements VertexConsumer, VertexConsumerProvider {
        int vertices;
        int minRed = 255, maxRed = 0;

        @Override
        public VertexConsumer getBuffer(RenderLayer layer) {
            return this;
        }

        @Override
        public VertexConsumer vertex(float x, float y, float z) {
            vertices++;
            return this;
        }

        @Override
        public VertexConsumer vertex(Matrix4f matrix, float x, float y, float z) {
            vertices++;
            return this;
        }

        @Override
        public VertexConsumer color(int red, int green, int blue, int alpha) {
            if (red < minRed) minRed = red;
            if (red > maxRed) maxRed = red;
            return this;
        }

        @Override
        public VertexConsumer texture(float u, float v) {
            return this;
        }

        @Override
        public VertexConsumer overlay(int u, int v) {
            return this;
        }

        @Override
        public VertexConsumer light(int u, int v) {
            return this;
        }

        @Override
        public VertexConsumer normal(float x, float y, float z) {
            return this;
        }
    }

    @Test
    void cacheInvalidatesOnTranslationRotationRollAndAge() {
        var f = createDefaultFrame();
        var cache = new LowBeamSurfaceCache();
        cache.reset(null, 100L, 10.0, 64.0, 20.0, f);

        assertTrue(cache.isValid(null, 105L, 10.5, 64.0, 20.5, f));
        // Exceeds age threshold (10 ticks)
        assertFalse(cache.isValid(null, 110L, 10.0, 64.0, 20.0, f));
        // Exceeds movement threshold (1.5 blocks)
        assertFalse(cache.isValid(null, 101L, 11.6, 64.0, 20.0, f));

        // 5 deg yaw stays valid
        var smallYaw = new LowBeamFrame();
        smallYaw.forward.set(f.forward).rotateY((float) Math.toRadians(5.0));
        smallYaw.up.set(f.up).rotateY((float) Math.toRadians(5.0));
        assertTrue(cache.isValid(null, 101L, 10.0, 64.0, 20.0, smallYaw));

        // 15 deg yaw invalidates
        var bigYaw = new LowBeamFrame();
        bigYaw.forward.set(f.forward).rotateY((float) Math.toRadians(15.0));
        bigYaw.up.set(f.up).rotateY((float) Math.toRadians(15.0));
        assertFalse(cache.isValid(null, 101L, 10.0, 64.0, 20.0, bigYaw));

        // 15 deg roll around forward axis invalidates (6DOF check)
        var rollFrame = new LowBeamFrame();
        var rollQ = new Quaternionf().rotateAxis((float) Math.toRadians(15.0), f.forward);
        rollFrame.forward.set(f.forward);
        rollFrame.up.set(f.up).rotate(rollQ);
        assertFalse(cache.isValid(null, 101L, 10.0, 64.0, 20.0, rollFrame));
    }

    @Test
    void cachedProjectionEmitsQuadsAndMeetsCpuBudget() {
        var f = createDefaultFrame();
        var cache = buildFlatRoadAndWallCache(f, true);
        var matrix = new Matrix4f();
        var consumer = new CountingConsumer();

        float offX = -cache.baseX;
        float offY = -cache.baseY;
        float offZ = -cache.baseZ;

        // Warmup JIT
        int lastQuads = 0;
        for (int i = 0; i < 2000; i++) {
            lastQuads = LowBeamDecal.INSTANCE.projectCachedFaces(
                    cache, f, offX, offY, offZ, matrix, () -> consumer, 1.0f);
        }
        assertTrue(lastQuads > 50, "Expected visible ground/wall quads, got " + lastQuads);

        // Measure 5000 frames of cached projection
        consumer.vertices = 0;
        int iterations = 5000;
        long start = System.nanoTime();
        int totalQuads = 0;
        for (int i = 0; i < iterations; i++) {
            totalQuads += LowBeamDecal.INSTANCE.projectCachedFaces(
                    cache, f, offX, offY, offZ, matrix, () -> consumer, 1.0f);
        }
        long elapsedNanos = System.nanoTime() - start;
        double avgUs = (elapsedNanos / (double) iterations) / 1000.0;
        System.out.printf("LowBeamDecal Stage 2 cached projection: %.2f us/frame (%d cached faces -> %d quads)%n",
                avgUs, cache.count, totalQuads / iterations);
        assertEquals(totalQuads * 4, consumer.vertices);
        // Enforce the strict wall-clock budget only when opted in via -Dtawami.assertPerf=true.
        if (Boolean.getBoolean("tawami.assertPerf")) {
            assertTrue(avgUs < 100.0, "Expected < 100 us/frame, measured " + avgUs + " us/frame");
        }
    }

    @Test
    void eyesCookieHasBlackBorderAndRgbFalloff() {
        int size = 128;
        for (int i = 0; i < size; i++) {
            assertEquals(0, LowBeamDecal.eyesCookieAbgr(i, 0, size), "Top border must be black");
            assertEquals(0, LowBeamDecal.eyesCookieAbgr(i, size - 1, size), "Bottom border must be black");
            assertEquals(0, LowBeamDecal.eyesCookieAbgr(0, i, size), "Left border must be black");
            assertEquals(0, LowBeamDecal.eyesCookieAbgr(size - 1, i, size), "Right border must be black");
        }
        // Above the horizontal cutoff (v < -0.16) must be black in RGB as well.
        assertEquals(0, LowBeamDecal.eyesCookieAbgr(size / 2, size / 4, size));

        // Center of beam lobe below horizon must carry warm-white RGB.
        int peak = LowBeamDecal.eyesCookieAbgr(size / 2, (int) (size * 0.6), size);
        int r = peak & 0xFF;
        int g = (peak >>> 8) & 0xFF;
        int b = (peak >>> 16) & 0xFF;
        int a = (peak >>> 24) & 0xFF;
        assertTrue(r > 180 && g > 160 && b > 140 && a > 180,
                "Expected bright warm-white lobe, got RGBA=(" + r + "," + g + "," + b + "," + a + ")");
        assertTrue(r >= g && g >= b, "Expected warm tint R >= G >= B");
    }

    @Test
    void eyesModeAttenuatesRgbWhileShadowModeKeepsWhiteRgb() {
        var f = createDefaultFrame();
        var cache = buildFlatRoadAndWallCache(f, false);
        var matrix = new Matrix4f();

        var eyesConsumer = new CountingConsumer();
        LowBeamDecal.INSTANCE.projectCachedFaces(
                cache, f, -cache.baseX, -cache.baseY, -cache.baseZ,
                matrix, () -> eyesConsumer, 0.5f, LowBeamDecal.BlendMode.EYES);
        assertTrue(eyesConsumer.vertices > 0);
        assertTrue(eyesConsumer.maxRed < 200,
                "EYES mode must encode attenuation in RGB, maxRed=" + eyesConsumer.maxRed);

        var shadowConsumer = new CountingConsumer();
        LowBeamDecal.INSTANCE.projectCachedFaces(
                cache, f, -cache.baseX, -cache.baseY, -cache.baseZ,
                matrix, () -> shadowConsumer, 0.5f, LowBeamDecal.BlendMode.SHADOW);
        assertTrue(shadowConsumer.vertices > 0);
        assertEquals(255, shadowConsumer.minRed, "SHADOW mode keeps white RGB");
        assertEquals(255, shadowConsumer.maxRed, "SHADOW mode keeps white RGB");
    }

    @Test
    void occlusionBlocksBehindWallWithoutFlatGroundSelfOcclusion() {
        var f = createDefaultFrame();
        var matrix = new Matrix4f();
        var consumer = new CountingConsumer();

        // 1. Flat open road: occlusion must NOT falsely self-occlude flat ground.
        var openRoad = buildFlatRoadAndWallCache(f, false);
        int openNoOcc = LowBeamDecal.INSTANCE.projectCachedFaces(
                openRoad, f, -openRoad.baseX, -openRoad.baseY, -openRoad.baseZ,
                matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, false);
        int openWithOcc = LowBeamDecal.INSTANCE.projectCachedFaces(
                openRoad, f, -openRoad.baseX, -openRoad.baseY, -openRoad.baseZ,
                matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true);
        assertEquals(openNoOcc, openWithOcc,
                "Flat road should not self-occlude: noOcc=" + openNoOcc + " withOcc=" + openWithOcc);

        // 2. Road with wall at z=8: road quads behind the wall must be culled (without subdivision inflation).
        var walledRoad = buildFlatRoadAndWallCache(f, true);
        int walledNoOcc = LowBeamDecal.INSTANCE.projectCachedFaces(
                walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, false, 0);
        int walledWithOcc0 = LowBeamDecal.INSTANCE.projectCachedFaces(
                walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 0);
        int walledWithOcc1 = LowBeamDecal.INSTANCE.projectCachedFaces(
                walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 1);
        int walledWithOcc2 = LowBeamDecal.INSTANCE.projectCachedFaces(
                walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 2);
        assertTrue(walledWithOcc0 < walledNoOcc - 40,
                "Expected wall to occlude >40 behind-wall road quads: noOcc=" + walledNoOcc
                        + " withOcc0=" + walledWithOcc0);

        // 3. Benchmark CPU overhead of occlusion & adaptive subdivision depths 0, 1, 2.
        int iterations = 5000;
        for (int i = 0; i < 1000; i++) {
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    openRoad, f, -openRoad.baseX, -openRoad.baseY, -openRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 2);
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 0);
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 1);
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 2);
        }

        long t0 = System.nanoTime();
        for (int i = 0; i < iterations; i++) {
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    openRoad, f, -openRoad.baseX, -openRoad.baseY, -openRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, false, 0);
        }
        double openNoOccUs = (System.nanoTime() - t0) / (iterations * 1000.0);

        long t1 = System.nanoTime();
        for (int i = 0; i < iterations; i++) {
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    openRoad, f, -openRoad.baseX, -openRoad.baseY, -openRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 2);
        }
        double openWithOccUs = (System.nanoTime() - t1) / (iterations * 1000.0);

        long t2 = System.nanoTime();
        for (int i = 0; i < iterations; i++) {
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, false, 0);
        }
        double walledNoOccUs = (System.nanoTime() - t2) / (iterations * 1000.0);

        long t3 = System.nanoTime();
        for (int i = 0; i < iterations; i++) {
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 0);
        }
        double walledOcc0Us = (System.nanoTime() - t3) / (iterations * 1000.0);

        long t4 = System.nanoTime();
        for (int i = 0; i < iterations; i++) {
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 1);
        }
        double walledOcc1Us = (System.nanoTime() - t4) / (iterations * 1000.0);

        long t5 = System.nanoTime();
        for (int i = 0; i < iterations; i++) {
            LowBeamDecal.INSTANCE.projectCachedFaces(
                    walledRoad, f, -walledRoad.baseX, -walledRoad.baseY, -walledRoad.baseZ,
                    matrix, () -> consumer, 1.0f, LowBeamDecal.BlendMode.EYES, true, 2);
        }
        double walledOcc2Us = (System.nanoTime() - t5) / (iterations * 1000.0);

        System.out.printf("LowBeamDecal Stage 4 open road:   noOcc=%.2f us (%d quads), withOcc=%.2f us (%d quads)%n",
                openNoOccUs, openNoOcc, openWithOccUs, openWithOcc);
        System.out.printf("LowBeamDecal Stage 4 walled road: noOcc=%.2f us (%d q), d0=%.2f us (%d q), d1=%.2f us (%d q), d2=%.2f us (%d q)%n",
                walledNoOccUs, walledNoOcc, walledOcc0Us, walledWithOcc0,
                walledOcc1Us, walledWithOcc1, walledOcc2Us, walledWithOcc2);
        // Enforce the strict wall-clock budget only when opted in via -Dtawami.assertPerf=true.
        if (Boolean.getBoolean("tawami.assertPerf")) {
            assertTrue(openWithOccUs < 100.0, "Open road with occlusion exceeded 100 us: " + openWithOccUs);
            assertTrue(walledOcc2Us < 100.0, "Walled road with depth-2 subdivision exceeded 100 us: " + walledOcc2Us);
        }
    }

    @Test
    void multiBoxStairEmitsSeparateStepFacesInsteadOfFullCube() {
        var f = createDefaultFrame();
        var cache = new LowBeamSurfaceCache();
        cache.reset(null, 100L, 0.0, 2.0, 0.0, f);

        // Synthetic stair: bottom slab [0..1, 0..0.5, 0..1] + upper back step [0..1, 0.5..1, 0.5..1]
        VoxelShape stair = VoxelShapes.union(
                VoxelShapes.cuboid(0.0, 0.0, 0.0, 1.0, 0.5, 1.0),
                VoxelShapes.cuboid(0.0, 0.5, 0.5, 1.0, 1.0, 1.0)
        );
        cache.addShapeBoxes(stair, 0, 0, 4, 0f, 2f, 0f);

        int upOrd = Direction.UP.ordinal();
        boolean foundLowerTread = false;
        boolean foundUpperTread = false;
        for (int i = 0; i < cache.count; i++) {
            int fi = cache.faceBits[i] & LowBeamSurfaceCache.FACE_MASK;
            assertEquals(0, cache.faceBits[i] & LowBeamSurfaceCache.FULL_CUBE_FLAG,
                    "Non-full stair sub-box must not set FULL_CUBE_FLAG");
            if (fi == upOrd) {
                float worldY = cache.plane[i] + cache.baseY;
                if (Math.abs(worldY - 0.5f) < 1e-4f) foundLowerTread = true;
                if (Math.abs(worldY - 1.0f) < 1e-4f) foundUpperTread = true;
            }
        }
        assertTrue(foundLowerTread, "Expected lower stair tread face at y=0.5");
        assertTrue(foundUpperTread, "Expected upper stair tread face at y=1.0");
    }
}
