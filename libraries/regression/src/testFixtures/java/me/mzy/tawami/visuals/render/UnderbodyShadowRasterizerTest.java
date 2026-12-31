package me.mzy.tawami.visuals.render;

import me.mzy.tawami.simulation.physics.BeamContainer;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.TriangleContainer;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class UnderbodyShadowRasterizerTest {

    private static SoftBodyVehicle syntheticBoxVehicle() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("synthetic_chassis");
        NodeContainer nodes = vehicle.nodes;

        // 8-node synthetic rectangular hull: width 2.0m (X: -1..1), length 4.0m (Z: -2..2), height 1.2m (Y: 0..1.2)
        float[][] coords = {
                {-1.0f, 0.0f, -2.0f}, {1.0f, 0.0f, -2.0f},
                {-1.0f, 0.0f,  2.0f}, {1.0f, 0.0f,  2.0f},
                {-1.0f, 1.2f, -2.0f}, {1.0f, 1.2f, -2.0f},
                {-1.0f, 1.2f,  2.0f}, {1.0f, 1.2f,  2.0f}
        };
        nodes.count = coords.length;
        for (int i = 0; i < coords.length; i++) {
            nodes.baseX[i] = nodes.posX[i] = coords[i][0];
            nodes.baseY[i] = nodes.posY[i] = coords[i][1];
            nodes.baseZ[i] = nodes.posZ[i] = coords[i][2];
        }

        // Bottom floorpan triangles (0-1-3 and 0-3-2)
        TriangleContainer tris = vehicle.triangles;
        tris.count = 2;
        tris.node1[0] = 0; tris.node2[0] = 1; tris.node3[0] = 3; tris.broken[0] = false;
        tris.node1[1] = 0; tris.node2[1] = 3; tris.node3[1] = 2; tris.broken[1] = false;

        // Perimeter bottom beams
        BeamContainer beams = vehicle.normalBeams;
        int[][] edges = {{0, 1}, {1, 3}, {3, 2}, {2, 0}};
        beams.count = edges.length;
        for (int i = 0; i < edges.length; i++) {
            beams.node1[i] = edges[i][0];
            beams.node2[i] = edges[i][1];
            beams.broken[i] = false;
        }
        return vehicle;
    }

    @Test
    void intactVehicleProducesStrongCenterAndTransparentBorder() {
        SoftBodyVehicle vehicle = syntheticBoxVehicle();
        UnderbodyShadowRasterizer rasterizer = new UnderbodyShadowRasterizer();
        int n = vehicle.nodes.count;

        int islands = rasterizer.extractIslands(vehicle, null, vehicle.nodes.posX, vehicle.nodes.posY, vehicle.nodes.posZ, n);
        assertEquals(1, islands);

        // Symmetric rectangular hull must align dead-straight along +Z with zero diagonal skew.
        assertEquals(0.0f, rasterizer.island(0).fwdX, 1e-4f, "Expected zero horizontal skew");
        assertEquals(1.0f, Math.abs(rasterizer.island(0).fwdZ), 1e-4f);

        int[] pixels = new int[UnderbodyShadowRasterizer.PIXEL_COUNT];
        rasterizer.rasterizeIsland(0, vehicle, vehicle.nodes.posX, vehicle.nodes.posY, vehicle.nodes.posZ, n, pixels);

        int w = UnderbodyShadowRasterizer.TEX_WIDTH;
        int h = UnderbodyShadowRasterizer.TEX_HEIGHT;
        for (int x = 0; x < w; x++) {
            assertEquals(0, pixels[x], "top border");
            assertEquals(0, pixels[(h - 1) * w + x], "bottom border");
        }
        for (int y = 0; y < h; y++) {
            assertEquals(0, pixels[y * w], "left border");
            assertEquals(0, pixels[y * w + (w - 1)], "right border");
        }

        int centerPixel = pixels[(h / 2) * w + (w / 2)];
        int centerAlpha = (centerPixel >>> 24) & 0xFF;
        assertEquals(0, centerPixel & 0x00FFFFFF, "RGB should stay black like vanilla shadow.png");
        assertTrue(centerAlpha > 140, "Expected smooth underbody AO at center, got alpha=" + centerAlpha);
    }

    @Test
    void connectedComponentsMergeIntactMultiPartVehicleAndSplitOnBrokenBeams() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("synthetic_truck");
        NodeContainer nodes = vehicle.nodes;
        // Part A (cab): nodes 0..3 at Z=-3..-1
        // Part B (rear frame): nodes 4..7 at Z=+1..+5
        float[][] coords = {
                {-1.0f, 0.0f, -3.0f}, {1.0f, 0.0f, -3.0f}, {-1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, -1.0f},
                {-1.0f, 0.0f,  1.0f}, {1.0f, 0.0f,  1.0f}, {-1.0f, 0.0f,  5.0f}, {1.0f, 0.0f,  5.0f}
        };
        nodes.count = coords.length;
        for (int i = 0; i < coords.length; i++) {
            nodes.baseX[i] = nodes.posX[i] = coords[i][0];
            nodes.baseY[i] = nodes.posY[i] = coords[i][1];
            nodes.baseZ[i] = nodes.posZ[i] = coords[i][2];
        }
        BeamContainer beams = vehicle.normalBeams;
        int[][] edges = {
                {0, 1}, {1, 3}, {3, 2}, {2, 0},
                {4, 5}, {5, 7}, {7, 6}, {6, 4},
                {2, 4}, {3, 5} // connecting bridge beams between cab and rear frame
        };
        beams.count = edges.length;
        for (int i = 0; i < edges.length; i++) {
            beams.node1[i] = edges[i][0];
            beams.node2[i] = edges[i][1];
            beams.broken[i] = false;
        }

        UnderbodyShadowRasterizer rasterizer = new UnderbodyShadowRasterizer();
        int intactIslands = rasterizer.extractIslands(vehicle, nodes.posX, nodes.posY, nodes.posZ, nodes.count);
        assertEquals(1, intactIslands, "Intact multi-part truck must merge into 1 unified island");
        assertTrue(rasterizer.island(0).halfLength >= 4.0f, "Unified truck island must span cab + rear frame");

        // Break both connecting beams -> cab and rear frame separate into 2 islands,
        // even if an unbroken one-way supportBeam still spans between them.
        beams.broken[8] = true;
        beams.broken[9] = true;
        vehicle.supportBeams.count = 1;
        vehicle.supportBeams.node1[0] = 2;
        vehicle.supportBeams.node2[0] = 4;
        vehicle.supportBeams.broken[0] = false;
        // Move detached rear frame 12m away to confirm AO does not stretch across the gap.
        float[] movedZ = nodes.posZ.clone();
        for (int i = 4; i < 8; i++) {
            movedZ[i] += 12.0f;
        }
        int brokenIslands = rasterizer.extractIslands(vehicle, nodes.posX, nodes.posY, movedZ, nodes.count);
        assertEquals(2, brokenIslands, "Breaking structural beams must split into 2 islands despite unbroken supportBeams");
        assertTrue(rasterizer.island(0).halfLength < 4.0f, "Main island must not stretch across detached part");
        assertTrue(rasterizer.island(1).halfLength < 4.0f, "Detached island must stay tightly bounded");
    }

    @Test
    void texelHysteresisIgnoresMotionAndJitterButDetectsRealDeformation() {
        SoftBodyVehicle vehicle = syntheticBoxVehicle();
        UnderbodyShadowRasterizer rasterizer = new UnderbodyShadowRasterizer();
        UnderbodyShadowRasterizer.ShapeSnapshot baked = new UnderbodyShadowRasterizer.ShapeSnapshot();
        int n = vehicle.nodes.count;

        assertEquals(1, rasterizer.extractIslands(vehicle, null, vehicle.nodes.posX, vehicle.nodes.posY, vehicle.nodes.posZ, n));
        rasterizer.island(0).copySnapshotTo(baked);

        // Rotate by 37 degrees in XZ, translate, and add 5mm jitter -> must stay within texel tolerance.
        double rad = Math.toRadians(37.0);
        float cos = (float) Math.cos(rad);
        float sin = (float) Math.sin(rad);
        float[] tx = new float[n];
        float[] ty = new float[n];
        float[] tz = new float[n];
        for (int i = 0; i < n; i++) {
            float x = vehicle.nodes.posX[i] + ((i & 1) == 0 ? 0.005f : -0.005f);
            float z = vehicle.nodes.posZ[i];
            tx[i] = x * cos - z * sin + 12.5f;
            ty[i] = vehicle.nodes.posY[i] + 3.0f;
            tz[i] = x * sin + z * cos - 7.25f;
        }
        assertEquals(1, rasterizer.extractIslands(vehicle, null, tx, ty, tz, n));
        assertFalse(rasterizer.island(0).exceedsTexelTolerance(baked),
                "Horizontal motion, yaw, and sub-texel jitter must not trigger a rebake");

        // Crush the front end inward by 0.6m -> must exceed texel tolerance.
        tx[2] -= 0.6f * sin;
        tz[2] -= 0.6f * cos;
        tx[3] -= 0.6f * sin;
        tz[3] -= 0.6f * cos;
        assertEquals(1, rasterizer.extractIslands(vehicle, null, tx, ty, tz, n));
        assertTrue(rasterizer.island(0).exceedsTexelTolerance(baked),
                "Real deformation must trigger a rebake");
    }

    @Test
    void splitsDetachedCrashIslandsAndFiltersTinyDebris() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("synthetic_crash");
        NodeContainer nodes = vehicle.nodes;
        float[][] coords = {
                {-1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, -1.0f}, {-1.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 1.0f},
                { 5.2f, 0.0f, -0.3f}, {6.8f, 0.0f, -0.3f}, { 5.2f, 0.0f, 0.3f}, {6.8f, 0.0f, 0.3f},
                {10.0f, 0.0f,  0.0f}, {10.2f, 0.0f, 0.0f}
        };
        int[] partition = {10, 10, 10, 10, 20, 20, 20, 20, 30, 30};
        nodes.count = coords.length;
        for (int i = 0; i < coords.length; i++) {
            nodes.baseX[i] = nodes.posX[i] = coords[i][0];
            nodes.baseY[i] = nodes.posY[i] = coords[i][1];
            nodes.baseZ[i] = nodes.posZ[i] = coords[i][2];
        }

        UnderbodyShadowRasterizer rasterizer = new UnderbodyShadowRasterizer();
        int count = rasterizer.extractIslands(vehicle, partition, nodes.posX, nodes.posY, nodes.posZ, nodes.count);
        assertEquals(2, count, "Should keep 2 major islands and filter out 2-node debris");
        assertEquals(10, rasterizer.island(0).islandId);
        assertEquals(20, rasterizer.island(1).islandId);
        assertEquals(0.0f, rasterizer.island(0).centerX, 0.05f);
        assertEquals(6.0f, rasterizer.island(1).centerX, 0.05f);
    }

    @Test
    void paddingIsDerivedFromBlurSupportAndScalesProportionallyWithVehicleSize() {
        SoftBodyVehicle small = syntheticBoxVehicle();
        UnderbodyShadowRasterizer rasterizer = new UnderbodyShadowRasterizer();
        int n = small.nodes.count;
        assertEquals(1, rasterizer.extractIslands(small, null, small.nodes.posX, small.nodes.posY, small.nodes.posZ, n));
        float smallHalfW = rasterizer.island(0).halfWidth;
        float smallHalfL = rasterizer.island(0).halfLength;

        float[] sx = new float[n];
        float[] sy = new float[n];
        float[] sz = new float[n];
        for (int i = 0; i < n; i++) {
            sx[i] = small.nodes.posX[i] * 2.0f;
            sy[i] = small.nodes.posY[i];
            sz[i] = small.nodes.posZ[i] * 2.0f;
        }
        assertEquals(1, rasterizer.extractIslands(small, null, sx, sy, sz, n));
        assertEquals(smallHalfW * 2.0f, rasterizer.island(0).halfWidth, 1e-4f);
        assertEquals(smallHalfL * 2.0f, rasterizer.island(0).halfLength, 1e-4f);
    }
}
