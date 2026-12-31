package me.mzy.tawami.visuals.render;

import me.mzy.tawami.simulation.physics.BeamContainer;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.TriangleContainer;

import java.util.Arrays;

/**
 * Pure-Java CPU rasterizer that produces per-connected-component (island) underbody
 * ambient-occlusion and contact-shadow textures for soft-body vehicles.
 *
 * <p>Uses a power-of-two {@code 32x64} layout whose longer V axis always aligns
 * with each island's longer horizontal axis, giving roughly square world-space
 * texels on cars while keeping memory and CPU cost minimal (2048 pixels = 8 KB).</p>
 */
public final class UnderbodyShadowRasterizer {

    /** Power-of-two width (shorter local axis, U) of each island shadow texture. */
    public static final int TEX_WIDTH = 32;

    /** Power-of-two height (longer local axis, V) of each island shadow texture. */
    public static final int TEX_HEIGHT = 64;

    /** Total pixels per island texture ({@code 32 * 64 = 2048}). */
    public static final int PIXEL_COUNT = TEX_WIDTH * TEX_HEIGHT;

    /** Padding in metres around each island's local XZ bounds for soft Sky-AO falloff. */
    public static final float BOUNDS_PADDING = 0.70f;

    /** Minimum nodes required for an island to cast a decal (filters tiny debris). */
    public static final int MIN_ISLAND_NODES = 4;

    /** Minimum unpadded horizontal footprint area (m^2) for an island to cast a decal. */
    public static final float MIN_ISLAND_FOOTPRINT_AREA = 0.18f;

    /** Maximum number of distinct islands processed per vehicle in one frame. */
    public static final int MAX_ISLANDS_PER_VEHICLE = 8;

    /** Hard cap on a single island's padded half-extent (metres) to guard against exploded physics. */
    public static final float MAX_HALF_EXTENT = 12.0f;

    private static final float CONTACT_DECAY = 2.0f;
    private static final float AMBIENT_DECAY = 0.38f;
    private static final int CONTACT_BLUR_RADIUS_X = 1;
    private static final int CONTACT_BLUR_RADIUS_Y = 1;
    private static final int AMBIENT_BLUR_RADIUS_X = 2;
    private static final int AMBIENT_BLUR_RADIUS_Y = 3;
    private static final int AMBIENT_BLUR_PASSES = 2;
    private static final float END_SLICE_FRACTION = 0.22f;
    private static final float MIN_ANCHOR_SPAN_SQ = 0.04f;
    private static final float NO_HIT = Float.POSITIVE_INFINITY;

    /**
     * Per-island geometric frame in entity-relative coordinates (matching the
     * interpolated node coordinates supplied to {@link #extractIslands}).
     */
    public static final class IslandFrame {
        public int islandId;
        public int nodeCount;
        /** Entity-relative horizontal center of the padded decal rectangle. */
        public float centerX;
        public float centerZ;
        /** Entity-relative lowest Y of any node in this island. */
        public float minY;
        /** Entity-relative highest Y of any node in this island. */
        public float maxY;
        /** Unit horizontal forward vector (local +V axis, aligned with longer rest-pose axis). */
        public float fwdX;
        public float fwdZ;
        /** Unit horizontal right vector (local +U axis), equal to (-fwdZ, fwdX). */
        public float rightX;
        public float rightZ;
        /** Padded half-width along right axis (metres). */
        public float halfWidth;
        /** Padded half-length along forward axis (metres). */
        public float halfLength;
        /** Quantized shape fingerprint used to skip redundant texture rebakes. */
        public long shapeHash;

        void reset(int id) {
            this.islandId = id;
            this.nodeCount = 0;
            this.centerX = 0.0f;
            this.centerZ = 0.0f;
            this.minY = Float.POSITIVE_INFINITY;
            this.maxY = Float.NEGATIVE_INFINITY;
            this.fwdX = 0.0f;
            this.fwdZ = 1.0f;
            this.rightX = -1.0f;
            this.rightZ = 0.0f;
            this.halfWidth = 0.0f;
            this.halfLength = 0.0f;
            this.shapeHash = 0L;
        }
    }

    // Reusable island extraction scratch buffers (single-threaded render use).
    private final IslandFrame[] islands = new IslandFrame[MAX_ISLANDS_PER_VEHICLE];
    private final int[] islandIds = new int[MAX_ISLANDS_PER_VEHICLE];
    private final float[] minBaseX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] maxBaseX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] minBaseZ = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] maxBaseZ = new float[MAX_ISLANDS_PER_VEHICLE];

    // Symmetric end-slice centroids for skew-free heading estimation.
    private final boolean[] primaryIsZ = new boolean[MAX_ISLANDS_PER_VEHICLE];
    private final float[] lowSumX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] lowSumZ = new float[MAX_ISLANDS_PER_VEHICLE];
    private final int[] lowCount = new int[MAX_ISLANDS_PER_VEHICLE];
    private final float[] highSumX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] highSumZ = new float[MAX_ISLANDS_PER_VEHICLE];
    private final int[] highCount = new int[MAX_ISLANDS_PER_VEHICLE];
    private final float[] altLowSumX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] altLowSumZ = new float[MAX_ISLANDS_PER_VEHICLE];
    private final int[] altLowCount = new int[MAX_ISLANDS_PER_VEHICLE];
    private final float[] altHighSumX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] altHighSumZ = new float[MAX_ISLANDS_PER_VEHICLE];
    private final int[] altHighCount = new int[MAX_ISLANDS_PER_VEHICLE];

    private final float[] minLocalU = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] maxLocalU = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] minLocalV = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] maxLocalV = new float[MAX_ISLANDS_PER_VEHICLE];
    private int[] nodeToSlot = new int[NodeContainer.INIT_NODE_CAP];

    // Reusable rasterizer & blur scratch buffers (32x64 = 2048 floats each).
    private final float[] minHeight = new float[PIXEL_COUNT];
    private final float[] contactField = new float[PIXEL_COUNT];
    private final float[] ambientField = new float[PIXEL_COUNT];
    private final float[] blurTemp = new float[PIXEL_COUNT];

    public UnderbodyShadowRasterizer() {
        for (int i = 0; i < islands.length; i++) {
            islands[i] = new IslandFrame();
        }
    }

    /** Returns the reusable {@link IslandFrame} populated by the latest {@link #extractIslands} call. */
    public IslandFrame island(int index) {
        return islands[index];
    }

    /**
     * Groups the vehicle's interpolated nodes into shadow-casting connected components
     * and computes each island's full-FPS horizontal decal frame.
     */
    public int extractIslands(
            SoftBodyVehicle vehicle,
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int nodeCount
    ) {
        return extractIslands(vehicle, vehicle.flexbodies.renderIslands(), interpX, interpY, interpZ, nodeCount);
    }

    /**
     * Variant accepting an explicit node-to-island partition (or {@code null} for a
     * single island), useful both for snapshot injection and deterministic unit tests.
     */
    public int extractIslands(
            SoftBodyVehicle vehicle,
            int[] rawIslands,
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int nodeCount
    ) {
        if (nodeCount < MIN_ISLAND_NODES) {
            return 0;
        }
        ensureNodeSlotCapacity(nodeCount);

        NodeContainer nodes = vehicle.nodes;
        boolean hasPartition = rawIslands != null && rawIslands.length >= nodeCount;

        int slotCount = 0;
        for (int i = 0; i < nodeCount; i++) {
            float x = interpX[i];
            float y = interpY[i];
            float z = interpZ[i];
            if (!Float.isFinite(x) || !Float.isFinite(y) || !Float.isFinite(z)) {
                nodeToSlot[i] = -1;
                continue;
            }
            int id = hasPartition ? rawIslands[i] : 0;
            int slot = findOrAddSlot(id, slotCount);
            if (slot < 0) {
                nodeToSlot[i] = -1;
                continue;
            }
            if (slot == slotCount) {
                slotCount++;
                islands[slot].reset(id);
                islandIds[slot] = id;
                minBaseX[slot] = nodes.baseX[i];
                maxBaseX[slot] = nodes.baseX[i];
                minBaseZ[slot] = nodes.baseZ[i];
                maxBaseZ[slot] = nodes.baseZ[i];
                lowSumX[slot] = 0.0f; lowSumZ[slot] = 0.0f; lowCount[slot] = 0;
                highSumX[slot] = 0.0f; highSumZ[slot] = 0.0f; highCount[slot] = 0;
                altLowSumX[slot] = 0.0f; altLowSumZ[slot] = 0.0f; altLowCount[slot] = 0;
                altHighSumX[slot] = 0.0f; altHighSumZ[slot] = 0.0f; altHighCount[slot] = 0;
            }
            nodeToSlot[i] = slot;

            IslandFrame frame = islands[slot];
            frame.nodeCount++;
            if (y < frame.minY) frame.minY = y;
            if (y > frame.maxY) frame.maxY = y;

            float bx = nodes.baseX[i];
            float bz = nodes.baseZ[i];
            if (bx < minBaseX[slot]) minBaseX[slot] = bx;
            if (bx > maxBaseX[slot]) maxBaseX[slot] = bx;
            if (bz < minBaseZ[slot]) minBaseZ[slot] = bz;
            if (bz > maxBaseZ[slot]) maxBaseZ[slot] = bz;
        }

        // Decide each island's longer rest-pose axis so V (64 texels) maps along vehicle length.
        for (int s = 0; s < slotCount; s++) {
            primaryIsZ[s] = (maxBaseZ[s] - minBaseZ[s]) >= (maxBaseX[s] - minBaseX[s]);
        }

        // Average interpolated positions of the front/rear end slices along rest-pose axes.
        // Using slice centroids instead of single extreme nodes eliminates diagonal corner skew.
        for (int i = 0; i < nodeCount; i++) {
            int s = nodeToSlot[i];
            if (s < 0) continue;
            float x = interpX[i];
            float z = interpZ[i];
            float bx = nodes.baseX[i];
            float bz = nodes.baseZ[i];

            float spanX = maxBaseX[s] - minBaseX[s];
            float spanZ = maxBaseZ[s] - minBaseZ[s];
            float pCoord = primaryIsZ[s] ? bz : bx;
            float pMin = primaryIsZ[s] ? minBaseZ[s] : minBaseX[s];
            float pMax = primaryIsZ[s] ? maxBaseZ[s] : maxBaseX[s];
            float pSpan = primaryIsZ[s] ? spanZ : spanX;
            if (pCoord <= pMin + pSpan * END_SLICE_FRACTION) {
                lowSumX[s] += x;
                lowSumZ[s] += z;
                lowCount[s]++;
            }
            if (pCoord >= pMax - pSpan * END_SLICE_FRACTION) {
                highSumX[s] += x;
                highSumZ[s] += z;
                highCount[s]++;
            }

            float aCoord = primaryIsZ[s] ? bx : bz;
            float aMin = primaryIsZ[s] ? minBaseX[s] : minBaseZ[s];
            float aMax = primaryIsZ[s] ? maxBaseX[s] : maxBaseZ[s];
            float aSpan = primaryIsZ[s] ? spanX : spanZ;
            if (aCoord <= aMin + aSpan * END_SLICE_FRACTION) {
                altLowSumX[s] += x;
                altLowSumZ[s] += z;
                altLowCount[s]++;
            }
            if (aCoord >= aMax - aSpan * END_SLICE_FRACTION) {
                altHighSumX[s] += x;
                altHighSumZ[s] += z;
                altHighCount[s]++;
            }
        }

        // Compute deterministic horizontal basis (fwd, right) per island from symmetric slice centroids.
        for (int s = 0; s < slotCount; s++) {
            IslandFrame frame = islands[s];
            float dx = 0.0f;
            float dz = 0.0f;
            float lenSq = 0.0f;
            if (lowCount[s] > 0 && highCount[s] > 0) {
                dx = (highSumX[s] / highCount[s]) - (lowSumX[s] / lowCount[s]);
                dz = (highSumZ[s] / highCount[s]) - (lowSumZ[s] / lowCount[s]);
                lenSq = dx * dx + dz * dz;
            }
            if (lenSq < MIN_ANCHOR_SPAN_SQ && altLowCount[s] > 0 && altHighCount[s] > 0) {
                // Fallback to cross-axis centroids if the primary axis is standing vertically.
                dx = (altHighSumX[s] / altHighCount[s]) - (altLowSumX[s] / altLowCount[s]);
                dz = (altHighSumZ[s] / altHighCount[s]) - (altLowSumZ[s] / altLowCount[s]);
                lenSq = dx * dx + dz * dz;
            }
            if (lenSq >= MIN_ANCHOR_SPAN_SQ) {
                float invLen = (float) (1.0 / Math.sqrt(lenSq));
                frame.fwdX = dx * invLen;
                frame.fwdZ = dz * invLen;
            } else {
                frame.fwdX = 0.0f;
                frame.fwdZ = 1.0f;
            }
            frame.rightX = -frame.fwdZ;
            frame.rightZ = frame.fwdX;

            minLocalU[s] = Float.POSITIVE_INFINITY;
            maxLocalU[s] = Float.NEGATIVE_INFINITY;
            minLocalV[s] = Float.POSITIVE_INFINITY;
            maxLocalV[s] = Float.NEGATIVE_INFINITY;
        }

        // Project nodes into each island's local horizontal frame to find tight bounds.
        for (int i = 0; i < nodeCount; i++) {
            int s = nodeToSlot[i];
            if (s < 0) continue;
            IslandFrame frame = islands[s];
            float x = interpX[i];
            float z = interpZ[i];
            float u = x * frame.rightX + z * frame.rightZ;
            float v = x * frame.fwdX + z * frame.fwdZ;
            if (u < minLocalU[s]) minLocalU[s] = u;
            if (u > maxLocalU[s]) maxLocalU[s] = u;
            if (v < minLocalV[s]) minLocalV[s] = v;
            if (v > maxLocalV[s]) maxLocalV[s] = v;
        }

        // Finalize valid islands and compact out tiny debris.
        int validCount = 0;
        for (int s = 0; s < slotCount; s++) {
            IslandFrame frame = islands[s];
            if (frame.nodeCount < MIN_ISLAND_NODES) {
                continue;
            }
            float rawWidth = maxLocalU[s] - minLocalU[s];
            float rawLength = maxLocalV[s] - minLocalV[s];
            if (rawWidth * rawLength < MIN_ISLAND_FOOTPRINT_AREA) {
                continue;
            }

            float midU = 0.5f * (minLocalU[s] + maxLocalU[s]);
            float midV = 0.5f * (minLocalV[s] + maxLocalV[s]);
            frame.centerX = midU * frame.rightX + midV * frame.fwdX;
            frame.centerZ = midU * frame.rightZ + midV * frame.fwdZ;
            frame.halfWidth = Math.min(0.5f * rawWidth + BOUNDS_PADDING, MAX_HALF_EXTENT);
            frame.halfLength = Math.min(0.5f * rawLength + BOUNDS_PADDING, MAX_HALF_EXTENT);
            frame.shapeHash = computeShapeHash(s, frame, interpX, interpY, interpZ, nodeCount);

            if (validCount != s) {
                copyFrame(frame, islands[validCount]);
                for (int i = 0; i < nodeCount; i++) {
                    if (nodeToSlot[i] == s) {
                        nodeToSlot[i] = validCount;
                    } else if (nodeToSlot[i] == validCount) {
                        nodeToSlot[i] = -1;
                    }
                }
            }
            validCount++;
        }
        return validCount;
    }

    /**
     * Rasterizes the specified island into an ABGR {@code int[TEX_WIDTH * TEX_HEIGHT]} pixel
     * buffer suitable for {@code NativeImage.setColor(x, y, abgr)} and
     * {@code RenderLayer.getEntityShadow}.
     */
    public void rasterizeIsland(
            int islandSlot,
            SoftBodyVehicle vehicle,
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int nodeCount,
            boolean shaderPackActive,
            int[] outAbgr
    ) {
        IslandFrame frame = islands[islandSlot];
        Arrays.fill(minHeight, NO_HIT);

        float cx = frame.centerX;
        float cz = frame.centerZ;
        float minY = frame.minY;
        float rx = frame.rightX;
        float rz = frame.rightZ;
        float fx = frame.fwdX;
        float fz = frame.fwdZ;
        float invSpanU = 1.0f / Math.max(2.0f * frame.halfWidth, 1e-4f);
        float invSpanV = 1.0f / Math.max(2.0f * frame.halfLength, 1e-4f);
        float scaleX = TEX_WIDTH - 1;
        float scaleY = TEX_HEIGHT - 1;

        // 1. Rasterize non-broken collision / body shell triangles.
        TriangleContainer tris = vehicle.triangles;
        for (int t = 0; t < tris.count; t++) {
            if (tris.broken[t]) continue;
            int n1 = tris.node1[t];
            int n2 = tris.node2[t];
            int n3 = tris.node3[t];
            if (n1 >= nodeCount || n2 >= nodeCount || n3 >= nodeCount) continue;
            if (nodeToSlot[n1] != islandSlot || nodeToSlot[n2] != islandSlot || nodeToSlot[n3] != islandSlot) {
                continue;
            }
            float u1 = projectToTexel(interpX[n1] - cx, interpZ[n1] - cz, rx, rz, invSpanU, scaleX);
            float v1 = projectToTexel(interpX[n1] - cx, interpZ[n1] - cz, fx, fz, invSpanV, scaleY);
            float h1 = interpY[n1] - minY;

            float u2 = projectToTexel(interpX[n2] - cx, interpZ[n2] - cz, rx, rz, invSpanU, scaleX);
            float v2 = projectToTexel(interpX[n2] - cx, interpZ[n2] - cz, fx, fz, invSpanV, scaleY);
            float h2 = interpY[n2] - minY;

            float u3 = projectToTexel(interpX[n3] - cx, interpZ[n3] - cz, rx, rz, invSpanU, scaleX);
            float v3 = projectToTexel(interpX[n3] - cx, interpZ[n3] - cz, fx, fz, invSpanV, scaleY);
            float h3 = interpY[n3] - minY;

            rasterizeTriangle(u1, v1, h1, u2, v2, h2, u3, v3, h3);
        }

        // 2. Rasterize structural, support, and wheel beams with a 1-texel cross stamp so
        //    engine bays, trunks, axles, and tires stay solid even without bottom triangles.
        rasterizeBeams(vehicle.normalBeams, islandSlot, interpX, interpY, interpZ, nodeCount,
                cx, cz, minY, rx, rz, fx, fz, invSpanU, invSpanV, scaleX, scaleY);
        rasterizeBeams(vehicle.supportBeams, islandSlot, interpX, interpY, interpZ, nodeCount,
                cx, cz, minY, rx, rz, fx, fz, invSpanU, invSpanV, scaleX, scaleY);

        // 3. Splat individual nodes with a small 1-texel footprint so sparse chassis overhangs
        //    (bumpers, wheel wells, fenders) register continuously.
        for (int i = 0; i < nodeCount; i++) {
            if (nodeToSlot[i] != islandSlot) continue;
            int tx = clampX(Math.round(projectToTexel(interpX[i] - cx, interpZ[i] - cz, rx, rz, invSpanU, scaleX)));
            int ty = clampY(Math.round(projectToTexel(interpX[i] - cx, interpZ[i] - cz, fx, fz, invSpanV, scaleY)));
            float h = interpY[i] - minY;
            stampCross(tx, ty, h);
        }

        // 4. Convert heightfield into dual-band occlusion: crisp contact shadow + rich Sky AO.
        for (int i = 0; i < PIXEL_COUNT; i++) {
            float h = minHeight[i];
            if (h < 1e6f) {
                float clampedH = Math.max(0.0f, h);
                contactField[i] = (float) Math.exp(-CONTACT_DECAY * clampedH);
                ambientField[i] = (float) Math.exp(-AMBIENT_DECAY * clampedH);
            } else {
                contactField[i] = 0.0f;
                ambientField[i] = 0.0f;
            }
        }

        boxBlurSeparable(contactField, blurTemp, CONTACT_BLUR_RADIUS_X, CONTACT_BLUR_RADIUS_Y);
        for (int pass = 0; pass < AMBIENT_BLUR_PASSES; pass++) {
            boxBlurSeparable(ambientField, blurTemp, AMBIENT_BLUR_RADIUS_X, AMBIENT_BLUR_RADIUS_Y);
        }

        float contactWeight = shaderPackActive ? 0.60f : 0.78f;
        float ambientWeight = shaderPackActive ? 0.25f : 0.72f;

        for (int y = 0; y < TEX_HEIGHT; y++) {
            boolean borderY = (y == 0 || y == TEX_HEIGHT - 1);
            int row = y * TEX_WIDTH;
            for (int x = 0; x < TEX_WIDTH; x++) {
                if (borderY || x == 0 || x == TEX_WIDTH - 1) {
                    outAbgr[row + x] = 0;
                    continue;
                }
                int idx = row + x;
                float ao = contactField[idx] * contactWeight + ambientField[idx] * ambientWeight;
                if (ao <= 0.004f) {
                    outAbgr[idx] = 0;
                } else {
                    int alpha = Math.min(255, Math.round(Math.min(1.0f, ao) * 255.0f));
                    outAbgr[idx] = alpha << 24;
                }
            }
        }
    }

    private void rasterizeBeams(
            BeamContainer beams,
            int islandSlot,
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int nodeCount,
            float cx,
            float cz,
            float minY,
            float rx,
            float rz,
            float fx,
            float fz,
            float invSpanU,
            float invSpanV,
            float scaleX,
            float scaleY
    ) {
        for (int b = 0; b < beams.count; b++) {
            if (beams.broken[b]) continue;
            int n1 = beams.node1[b];
            int n2 = beams.node2[b];
            if (n1 >= nodeCount || n2 >= nodeCount) continue;
            if (nodeToSlot[n1] != islandSlot || nodeToSlot[n2] != islandSlot) continue;

            float u1 = projectToTexel(interpX[n1] - cx, interpZ[n1] - cz, rx, rz, invSpanU, scaleX);
            float v1 = projectToTexel(interpX[n1] - cx, interpZ[n1] - cz, fx, fz, invSpanV, scaleY);
            float h1 = interpY[n1] - minY;

            float u2 = projectToTexel(interpX[n2] - cx, interpZ[n2] - cz, rx, rz, invSpanU, scaleX);
            float v2 = projectToTexel(interpX[n2] - cx, interpZ[n2] - cz, fx, fz, invSpanV, scaleY);
            float h2 = interpY[n2] - minY;

            rasterizeLine(u1, v1, h1, u2, v2, h2);
        }
    }

    private void stampCross(int tx, int ty, float h) {
        writeMinHeight(tx, ty, h);
        if (tx > 0) writeMinHeight(tx - 1, ty, h);
        if (tx + 1 < TEX_WIDTH) writeMinHeight(tx + 1, ty, h);
        if (ty > 0) writeMinHeight(tx, ty - 1, h);
        if (ty + 1 < TEX_HEIGHT) writeMinHeight(tx, ty + 1, h);
    }

    private void writeMinHeight(int tx, int ty, float h) {
        int idx = ty * TEX_WIDTH + tx;
        if (h < minHeight[idx]) {
            minHeight[idx] = h;
        }
    }

    private long computeShapeHash(
            int slot,
            IslandFrame frame,
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int nodeCount
    ) {
        long hash = 1469598103934665603L;
        hash = mix(hash, frame.islandId);
        hash = mix(hash, frame.nodeCount);
        hash = mix(hash, Math.round(frame.halfWidth * 20.0f));
        hash = mix(hash, Math.round(frame.halfLength * 20.0f));
        hash = mix(hash, Math.round((frame.maxY - frame.minY) * 20.0f));

        int step = Math.max(1, nodeCount / 32);
        for (int i = 0; i < nodeCount; i += step) {
            if (nodeToSlot[i] != slot) continue;
            float dx = interpX[i] - frame.centerX;
            float dz = interpZ[i] - frame.centerZ;
            int qu = Math.round((dx * frame.rightX + dz * frame.rightZ) * 20.0f);
            int qv = Math.round((dx * frame.fwdX + dz * frame.fwdZ) * 20.0f);
            int qh = Math.round((interpY[i] - frame.minY) * 20.0f);
            hash = mix(hash, qu);
            hash = mix(hash, qv);
            hash = mix(hash, qh);
        }
        return hash;
    }

    private static long mix(long hash, int value) {
        hash ^= value;
        return hash * 1099511628211L;
    }

    private static float projectToTexel(float dx, float dz, float axisX, float axisZ, float invSpan, float scale) {
        float norm = (dx * axisX + dz * axisZ) * invSpan + 0.5f;
        return norm * scale;
    }

    private void rasterizeTriangle(
            float x0, float y0, float h0,
            float x1, float y1, float h1,
            float x2, float y2, float h2
    ) {
        int minX = clampX((int) Math.floor(Math.min(x0, Math.min(x1, x2))));
        int maxX = clampX((int) Math.ceil(Math.max(x0, Math.max(x1, x2))));
        int minY = clampY((int) Math.floor(Math.min(y0, Math.min(y1, y2))));
        int maxY = clampY((int) Math.ceil(Math.max(y0, Math.max(y1, y2))));

        float area = edgeFunction(x0, y0, x1, y1, x2, y2);
        if (Math.abs(area) < 1e-4f) {
            return;
        }
        float invArea = 1.0f / area;

        for (int py = minY; py <= maxY; py++) {
            float cy = py + 0.5f;
            int row = py * TEX_WIDTH;
            for (int px = minX; px <= maxX; px++) {
                float cx = px + 0.5f;
                float w0 = edgeFunction(x1, y1, x2, y2, cx, cy) * invArea;
                float w1 = edgeFunction(x2, y2, x0, y0, cx, cy) * invArea;
                float w2 = 1.0f - w0 - w1;
                if (w0 >= -1e-3f && w1 >= -1e-3f && w2 >= -1e-3f) {
                    float h = w0 * h0 + w1 * h1 + w2 * h2;
                    int idx = row + px;
                    if (h < minHeight[idx]) {
                        minHeight[idx] = h;
                    }
                }
            }
        }
    }

    private static float edgeFunction(float ax, float ay, float bx, float by, float cx, float cy) {
        return (cx - ax) * (by - ay) - (cy - ay) * (bx - ax);
    }

    private void rasterizeLine(float x0, float y0, float h0, float x1, float y1, float h1) {
        float dx = x1 - x0;
        float dy = y1 - y0;
        int steps = Math.max(1, Math.min(TEX_HEIGHT * 2, (int) Math.ceil(Math.max(Math.abs(dx), Math.abs(dy)))));
        float invSteps = 1.0f / steps;
        for (int s = 0; s <= steps; s++) {
            float t = s * invSteps;
            int tx = clampX(Math.round(x0 + dx * t));
            int ty = clampY(Math.round(y0 + dy * t));
            float h = h0 + (h1 - h0) * t;
            stampCross(tx, ty, h);
        }
    }

    private static void boxBlurSeparable(float[] data, float[] temp, int radiusX, int radiusY) {
        float invKernelX = 1.0f / (2 * radiusX + 1);
        for (int y = 0; y < TEX_HEIGHT; y++) {
            int row = y * TEX_WIDTH;
            for (int x = 0; x < TEX_WIDTH; x++) {
                float sum = 0.0f;
                for (int k = -radiusX; k <= radiusX; k++) {
                    int sx = x + k;
                    if (sx >= 0 && sx < TEX_WIDTH) {
                        sum += data[row + sx];
                    }
                }
                temp[row + x] = sum * invKernelX;
            }
        }
        float invKernelY = 1.0f / (2 * radiusY + 1);
        for (int y = 0; y < TEX_HEIGHT; y++) {
            int row = y * TEX_WIDTH;
            for (int x = 0; x < TEX_WIDTH; x++) {
                float sum = 0.0f;
                for (int k = -radiusY; k <= radiusY; k++) {
                    int sy = y + k;
                    if (sy >= 0 && sy < TEX_HEIGHT) {
                        sum += temp[sy * TEX_WIDTH + x];
                    }
                }
                data[row + x] = sum * invKernelY;
            }
        }
    }

    private int findOrAddSlot(int id, int slotCount) {
        for (int s = 0; s < slotCount; s++) {
            if (islandIds[s] == id) {
                return s;
            }
        }
        return slotCount < MAX_ISLANDS_PER_VEHICLE ? slotCount : -1;
    }

    private static int clampX(int v) {
        if (v < 0) return 0;
        return Math.min(v, TEX_WIDTH - 1);
    }

    private static int clampY(int v) {
        if (v < 0) return 0;
        return Math.min(v, TEX_HEIGHT - 1);
    }

    private void ensureNodeSlotCapacity(int nodeCount) {
        if (nodeToSlot.length < nodeCount) {
            nodeToSlot = new int[Math.max(nodeCount, nodeToSlot.length * 2)];
        }
    }

    private static void copyFrame(IslandFrame src, IslandFrame dst) {
        dst.islandId = src.islandId;
        dst.nodeCount = src.nodeCount;
        dst.centerX = src.centerX;
        dst.centerZ = src.centerZ;
        dst.minY = src.minY;
        dst.maxY = src.maxY;
        dst.fwdX = src.fwdX;
        dst.fwdZ = src.fwdZ;
        dst.rightX = src.rightX;
        dst.rightZ = src.rightZ;
        dst.halfWidth = src.halfWidth;
        dst.halfLength = src.halfLength;
        dst.shapeHash = src.shapeHash;
    }
}
