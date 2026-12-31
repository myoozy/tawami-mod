package me.mzy.tawami.visuals.render;

import me.mzy.tawami.simulation.physics.BeamContainer;
import me.mzy.tawami.simulation.physics.LBeamContainer;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.TriangleContainer;

import java.util.Arrays;

/**
 * Pure-Java CPU rasterizer that produces per-connected-component (island) underbody
 * ambient-occlusion and contact-shadow textures for soft-body vehicles.
 *
 * <p>Architecture highlights:
 * <ul>
 *   <li><b>True physical connectivity:</b> Groups nodes by intact structural beams
 *       (DSU over non-broken normal/support/bounded/L beams) so an intact multi-part
 *       vehicle (e.g. semi-truck cab + frame + axles + wheels) forms ONE clean island
 *       without overlapping decals or dropped parts, while torn-off crash pieces
 *       automatically split into independent islands.</li>
 *   <li><b>Low-res compute, smooth high-res output:</b> Rasterizes geometry onto a
 *       fast {@code 32x64} heightfield, bilinearly upsamples 2x to {@code 64x128},
 *       and applies O(1)-per-pixel sliding-window separable Gaussian blur for silky
 *       smooth gradients with minimal CPU cost.</li>
 *   <li><b>Proportional sizing:</b> Pads decal bounds proportionally to each island's
 *       actual width/length so compact cars stay tight and full-size trucks keep
 *       balanced falloff.</li>
 * </ul>
 */
public final class UnderbodyShadowRasterizer {

    /** Low-res heightfield dimensions used for fast triangle/beam rasterization. */
    private static final int FIELD_WIDTH = 32;
    private static final int FIELD_HEIGHT = 64;
    private static final int FIELD_PIXELS = FIELD_WIDTH * FIELD_HEIGHT;

    /** Smooth output texture dimensions (power-of-two 64x128, 2x upsampled from heightfield). */
    public static final int TEX_WIDTH = 64;
    public static final int TEX_HEIGHT = 128;
    public static final int PIXEL_COUNT = TEX_WIDTH * TEX_HEIGHT;

    /** Minimum nodes required for an island to cast a decal (filters tiny debris). */
    public static final int MIN_ISLAND_NODES = 4;

    /** Minimum unpadded horizontal footprint area (m^2) for an island to cast a decal. */
    public static final float MIN_ISLAND_FOOTPRINT_AREA = 0.18f;

    /** Maximum number of distinct islands processed per vehicle in one frame. */
    public static final int MAX_ISLANDS_PER_VEHICLE = 8;

    /** Hard cap on a single island's padded half-extent (metres) to guard against exploded physics. */
    public static final float MAX_HALF_EXTENT = 12.0f;

    // Height-to-AO decay rates (metres^-1).
    private static final float CONTACT_DECAY = 2.6f;
    private static final float AMBIENT_DECAY = 0.45f;

    // Separable sliding-window box blur radii on the 64x128 output grid (3 passes = smooth Gaussian).
    private static final int CONTACT_BLUR_RADIUS_X = 2;
    private static final int CONTACT_BLUR_RADIUS_Y = 2;
    private static final int CONTACT_BLUR_PASSES = 2;
    private static final int AMBIENT_BLUR_RADIUS_X = 4;
    private static final int AMBIENT_BLUR_RADIUS_Y = 6;
    private static final int AMBIENT_BLUR_PASSES = 3;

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

    // Reusable DSU & island extraction scratch buffers (allocation-free hot path).
    private final IslandFrame[] islands = new IslandFrame[MAX_ISLANDS_PER_VEHICLE];
    private final int[] islandIds = new int[MAX_ISLANDS_PER_VEHICLE];
    private final int[] islandOrderSizes = new int[MAX_ISLANDS_PER_VEHICLE];
    private final float[] minBaseX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] maxBaseX = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] minBaseZ = new float[MAX_ISLANDS_PER_VEHICLE];
    private final float[] maxBaseZ = new float[MAX_ISLANDS_PER_VEHICLE];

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

    private int[] dsuParent = new int[NodeContainer.INIT_NODE_CAP];
    private int[] rootSize = new int[NodeContainer.INIT_NODE_CAP];
    private int[] nodeComponent = new int[NodeContainer.INIT_NODE_CAP];
    private int[] nodeToSlot = new int[NodeContainer.INIT_NODE_CAP];

    // Low-res heightfield & AO scratch (32x64 = 2048 floats).
    private final float[] minHeight = new float[FIELD_PIXELS];
    private final float[] lowContact = new float[FIELD_PIXELS];
    private final float[] lowAmbient = new float[FIELD_PIXELS];

    // Smooth upsampled AO scratch (64x128 = 8192 floats).
    private final float[] hiContact = new float[PIXEL_COUNT];
    private final float[] hiAmbient = new float[PIXEL_COUNT];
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
     * Groups the vehicle's interpolated nodes into true physical connected components
     * using intact structural beams (so an intact multi-part vehicle forms a single
     * unified decal, while torn-off crash pieces split into separate decals).
     */
    public int extractIslands(
            SoftBodyVehicle vehicle,
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int nodeCount
    ) {
        if (nodeCount < MIN_ISLAND_NODES) {
            return 0;
        }
        ensureNodeCapacity(nodeCount);
        buildConnectedComponents(vehicle, nodeCount);
        return extractIslands(vehicle, nodeComponent, interpX, interpY, interpZ, nodeCount);
    }

    /**
     * Variant accepting an explicit node-to-island partition (or {@code null} for a
     * single island), useful for deterministic unit tests.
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
        ensureNodeCapacity(nodeCount);

        NodeContainer nodes = vehicle.nodes;
        boolean hasPartition = rawIslands != null && rawIslands.length >= nodeCount;

        // First select up to MAX_ISLANDS_PER_VEHICLE largest components (>= MIN_ISLAND_NODES)
        // so small debris can never crowd out major chassis/frame/wheel components.
        int slotCount = selectLargestComponents(rawIslands, hasPartition, interpX, interpY, interpZ, nodeCount);
        if (slotCount == 0) {
            return 0;
        }

        for (int s = 0; s < slotCount; s++) {
            islands[s].reset(islandIds[s]);
            minBaseX[s] = Float.POSITIVE_INFINITY;
            maxBaseX[s] = Float.NEGATIVE_INFINITY;
            minBaseZ[s] = Float.POSITIVE_INFINITY;
            maxBaseZ[s] = Float.NEGATIVE_INFINITY;
            lowSumX[s] = 0.0f; lowSumZ[s] = 0.0f; lowCount[s] = 0;
            highSumX[s] = 0.0f; highSumZ[s] = 0.0f; highCount[s] = 0;
            altLowSumX[s] = 0.0f; altLowSumZ[s] = 0.0f; altLowCount[s] = 0;
            altHighSumX[s] = 0.0f; altHighSumZ[s] = 0.0f; altHighCount[s] = 0;
        }

        for (int i = 0; i < nodeCount; i++) {
            float x = interpX[i];
            float y = interpY[i];
            float z = interpZ[i];
            if (!Float.isFinite(x) || !Float.isFinite(y) || !Float.isFinite(z)) {
                nodeToSlot[i] = -1;
                continue;
            }
            int id = hasPartition ? rawIslands[i] : 0;
            int slot = findExistingSlot(id, slotCount);
            nodeToSlot[i] = slot;
            if (slot < 0) {
                continue;
            }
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

        for (int s = 0; s < slotCount; s++) {
            primaryIsZ[s] = (maxBaseZ[s] - minBaseZ[s]) >= (maxBaseX[s] - minBaseX[s]);
        }

        // Compute symmetric front/rear end-slice centroids for skew-free heading.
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

            // Proportional padding so compact cars stay tight and trucks keep clean falloff.
            float padU = clampFloat(rawWidth * 0.16f, 0.24f, 0.50f);
            float padV = clampFloat(rawLength * 0.10f, 0.28f, 0.65f);

            float midU = 0.5f * (minLocalU[s] + maxLocalU[s]);
            float midV = 0.5f * (minLocalV[s] + maxLocalV[s]);
            frame.centerX = midU * frame.rightX + midV * frame.fwdX;
            frame.centerZ = midU * frame.rightZ + midV * frame.fwdZ;
            frame.halfWidth = Math.min(0.5f * rawWidth + padU, MAX_HALF_EXTENT);
            frame.halfLength = Math.min(0.5f * rawLength + padV, MAX_HALF_EXTENT);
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
     * Rasterizes the specified island onto a fast {@code 32x64} heightfield, bilinearly
     * upsamples 2x to {@code 64x128}, and runs O(1)-per-pixel sliding-window Gaussian
     * blur to produce a smooth ABGR {@code int[TEX_WIDTH * TEX_HEIGHT]} decal texture.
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
        float scaleX = FIELD_WIDTH - 1;
        float scaleY = FIELD_HEIGHT - 1;

        // 1. Rasterize non-broken collision / body shell triangles onto the 32x64 heightfield.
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

        // 2. Rasterize structural, support, bounded, and wheel beams (1-texel tight lines so
        //    compact cars don't bloat, while truck frame rails and wheels still register clearly).
        rasterizeBeams(vehicle.normalBeams, islandSlot, interpX, interpY, interpZ, nodeCount,
                cx, cz, minY, rx, rz, fx, fz, invSpanU, invSpanV, scaleX, scaleY);
        rasterizeBeams(vehicle.supportBeams, islandSlot, interpX, interpY, interpZ, nodeCount,
                cx, cz, minY, rx, rz, fx, fz, invSpanU, invSpanV, scaleX, scaleY);
        rasterizeBeams(vehicle.boundedBeams, islandSlot, interpX, interpY, interpZ, nodeCount,
                cx, cz, minY, rx, rz, fx, fz, invSpanU, invSpanV, scaleX, scaleY);

        // 3. Splat individual nodes so wheels and frame endpoints always register.
        for (int i = 0; i < nodeCount; i++) {
            if (nodeToSlot[i] != islandSlot) continue;
            int tx = clampFieldX(Math.round(projectToTexel(interpX[i] - cx, interpZ[i] - cz, rx, rz, invSpanU, scaleX)));
            int ty = clampFieldY(Math.round(projectToTexel(interpX[i] - cx, interpZ[i] - cz, fx, fz, invSpanV, scaleY)));
            writeMinHeight(tx, ty, interpY[i] - minY);
        }

        // 4. Convert low-res heightfield into dual-band AO fields.
        for (int i = 0; i < FIELD_PIXELS; i++) {
            float h = minHeight[i];
            if (h < 1e6f) {
                float clampedH = Math.max(0.0f, h);
                lowContact[i] = (float) Math.exp(-CONTACT_DECAY * clampedH);
                lowAmbient[i] = (float) Math.exp(-AMBIENT_DECAY * clampedH);
            } else {
                lowContact[i] = 0.0f;
                lowAmbient[i] = 0.0f;
            }
        }

        // 5. Bilinearly upsample 2x (32x64 -> 64x128) and smooth with O(1) sliding-window Gaussian blur.
        upsampleBilinear2x(lowContact, hiContact);
        upsampleBilinear2x(lowAmbient, hiAmbient);

        for (int pass = 0; pass < CONTACT_BLUR_PASSES; pass++) {
            boxBlurSliding(hiContact, blurTemp, CONTACT_BLUR_RADIUS_X, CONTACT_BLUR_RADIUS_Y);
        }
        for (int pass = 0; pass < AMBIENT_BLUR_PASSES; pass++) {
            boxBlurSliding(hiAmbient, blurTemp, AMBIENT_BLUR_RADIUS_X, AMBIENT_BLUR_RADIUS_Y);
        }

        float contactWeight = shaderPackActive ? 0.52f : 0.62f;
        float ambientWeight = shaderPackActive ? 0.20f : 0.52f;

        for (int y = 0; y < TEX_HEIGHT; y++) {
            boolean borderY = (y == 0 || y == TEX_HEIGHT - 1);
            int row = y * TEX_WIDTH;
            for (int x = 0; x < TEX_WIDTH; x++) {
                if (borderY || x == 0 || x == TEX_WIDTH - 1) {
                    outAbgr[row + x] = 0;
                    continue;
                }
                int idx = row + x;
                float ao = hiContact[idx] * contactWeight + hiAmbient[idx] * ambientWeight;
                if (ao <= 0.004f) {
                    outAbgr[idx] = 0;
                } else {
                    // Gentle smooth-toe curve prevents hard outer cutoffs while keeping cores rich.
                    float clamped = Math.min(1.0f, ao);
                    int alpha = Math.min(255, Math.round(clamped * 255.0f));
                    outAbgr[row + x] = alpha << 24;
                }
            }
        }
    }

    private void buildConnectedComponents(SoftBodyVehicle vehicle, int nodeCount) {
        for (int i = 0; i < nodeCount; i++) {
            dsuParent[i] = i;
        }
        unionBeams(vehicle.normalBeams, nodeCount);
        unionBeams(vehicle.supportBeams, nodeCount);
        unionBeams(vehicle.boundedBeams, nodeCount);
        unionLBeams(vehicle.lBeams, nodeCount);

        for (int i = 0; i < nodeCount; i++) {
            nodeComponent[i] = findRoot(i);
        }
    }

    private void unionBeams(BeamContainer beams, int nodeCount) {
        for (int b = 0; b < beams.count; b++) {
            if (beams.broken[b]) continue;
            int n1 = beams.node1[b];
            int n2 = beams.node2[b];
            if (n1 >= 0 && n2 >= 0 && n1 < nodeCount && n2 < nodeCount) {
                union(n1, n2);
            }
        }
    }

    private void unionLBeams(LBeamContainer beams, int nodeCount) {
        for (int b = 0; b < beams.count; b++) {
            if (beams.broken[b]) continue;
            int n1 = beams.node1[b];
            int n2 = beams.node2[b];
            int n3 = beams.node3[b];
            if (n1 >= 0 && n2 >= 0 && n1 < nodeCount && n2 < nodeCount) {
                union(n1, n2);
            }
            if (n2 >= 0 && n3 >= 0 && n2 < nodeCount && n3 < nodeCount) {
                union(n2, n3);
            }
        }
    }

    private int findRoot(int x) {
        int r = x;
        while (dsuParent[r] != r) {
            r = dsuParent[r];
        }
        while (dsuParent[x] != r) {
            int next = dsuParent[x];
            dsuParent[x] = r;
            x = next;
        }
        return r;
    }

    private void union(int a, int b) {
        int ra = findRoot(a);
        int rb = findRoot(b);
        if (ra != rb) {
            // Keep lower node index as canonical root so island IDs stay stable across frames.
            if (ra < rb) {
                dsuParent[rb] = ra;
            } else {
                dsuParent[ra] = rb;
            }
        }
    }

    /**
     * Picks up to {@link #MAX_ISLANDS_PER_VEHICLE} largest components meeting
     * {@link #MIN_ISLAND_NODES}. Handles arbitrary integer partition IDs (both
     * dense DSU roots and arbitrary IDs from tests).
     */
    private int selectLargestComponents(
            int[] rawIslands,
            boolean hasPartition,
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int nodeCount
    ) {
        if (!hasPartition) {
            islandIds[0] = 0;
            return 1;
        }

        // Fast path: when all IDs are in [0, nodeCount), count exact sizes in O(N) with rootSize[].
        boolean dense = true;
        for (int i = 0; i < nodeCount; i++) {
            int id = rawIslands[i];
            if (id < 0 || id >= nodeCount) {
                dense = false;
                break;
            }
        }

        int slotCount = 0;
        if (dense) {
            Arrays.fill(rootSize, 0, nodeCount, 0);
            for (int i = 0; i < nodeCount; i++) {
                if (Float.isFinite(interpX[i]) && Float.isFinite(interpY[i]) && Float.isFinite(interpZ[i])) {
                    rootSize[rawIslands[i]]++;
                }
            }
            for (int id = 0; id < nodeCount; id++) {
                int sz = rootSize[id];
                if (sz < MIN_ISLAND_NODES) continue;
                slotCount = insertTopComponent(id, sz, slotCount);
            }
            return slotCount;
        }

        // General path for arbitrary partition IDs (small count in tests).
        for (int i = 0; i < nodeCount; i++) {
            if (!Float.isFinite(interpX[i]) || !Float.isFinite(interpY[i]) || !Float.isFinite(interpZ[i])) {
                continue;
            }
            int id = rawIslands[i];
            if (findExistingSlot(id, slotCount) >= 0) continue;
            int sz = 0;
            for (int j = i; j < nodeCount; j++) {
                if (rawIslands[j] == id
                        && Float.isFinite(interpX[j]) && Float.isFinite(interpY[j]) && Float.isFinite(interpZ[j])) {
                    sz++;
                }
            }
            if (sz >= MIN_ISLAND_NODES) {
                slotCount = insertTopComponent(id, sz, slotCount);
            }
        }
        return slotCount;
    }

    private int insertTopComponent(int id, int size, int slotCount) {
        if (slotCount < MAX_ISLANDS_PER_VEHICLE) {
            islandIds[slotCount] = id;
            islandOrderSizes[slotCount] = size;
            return slotCount + 1;
        }
        int minIdx = 0;
        for (int s = 1; s < MAX_ISLANDS_PER_VEHICLE; s++) {
            if (islandOrderSizes[s] < islandOrderSizes[minIdx]) {
                minIdx = s;
            }
        }
        if (size > islandOrderSizes[minIdx]) {
            islandIds[minIdx] = id;
            islandOrderSizes[minIdx] = size;
        }
        return slotCount;
    }

    private int findExistingSlot(int id, int slotCount) {
        for (int s = 0; s < slotCount; s++) {
            if (islandIds[s] == id) {
                return s;
            }
        }
        return -1;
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

    private void writeMinHeight(int tx, int ty, float h) {
        int idx = ty * FIELD_WIDTH + tx;
        if (h < minHeight[idx]) {
            minHeight[idx] = h;
        }
    }

    private static void upsampleBilinear2x(float[] src, float[] dst) {
        for (int y = 0; y < TEX_HEIGHT; y++) {
            float sy = (y + 0.5f) * 0.5f - 0.5f;
            int y0 = clampFieldY((int) Math.floor(sy));
            int y1 = Math.min(FIELD_HEIGHT - 1, y0 + 1);
            float ty = Math.max(0.0f, Math.min(1.0f, sy - y0));
            int srcRow0 = y0 * FIELD_WIDTH;
            int srcRow1 = y1 * FIELD_WIDTH;
            int dstRow = y * TEX_WIDTH;
            for (int x = 0; x < TEX_WIDTH; x++) {
                float sx = (x + 0.5f) * 0.5f - 0.5f;
                int x0 = clampFieldX((int) Math.floor(sx));
                int x1 = Math.min(FIELD_WIDTH - 1, x0 + 1);
                float tx = Math.max(0.0f, Math.min(1.0f, sx - x0));

                float top = src[srcRow0 + x0] + (src[srcRow0 + x1] - src[srcRow0 + x0]) * tx;
                float bot = src[srcRow1 + x0] + (src[srcRow1 + x1] - src[srcRow1 + x0]) * tx;
                dst[dstRow + x] = top + (bot - top) * ty;
            }
        }
    }

    /** O(1)-per-pixel sliding-window separable box blur (zero-padded outside bounds). */
    private static void boxBlurSliding(float[] data, float[] temp, int radiusX, int radiusY) {
        float invKernelX = 1.0f / (2 * radiusX + 1);
        for (int y = 0; y < TEX_HEIGHT; y++) {
            int row = y * TEX_WIDTH;
            float sum = 0.0f;
            for (int k = 0; k <= radiusX && k < TEX_WIDTH; k++) {
                sum += data[row + k];
            }
            for (int x = 0; x < TEX_WIDTH; x++) {
                temp[row + x] = sum * invKernelX;
                int removeIdx = x - radiusX;
                if (removeIdx >= 0) {
                    sum -= data[row + removeIdx];
                }
                int addIdx = x + radiusX + 1;
                if (addIdx < TEX_WIDTH) {
                    sum += data[row + addIdx];
                }
            }
        }

        float invKernelY = 1.0f / (2 * radiusY + 1);
        for (int x = 0; x < TEX_WIDTH; x++) {
            float sum = 0.0f;
            for (int k = 0; k <= radiusY && k < TEX_HEIGHT; k++) {
                sum += temp[k * TEX_WIDTH + x];
            }
            for (int y = 0; y < TEX_HEIGHT; y++) {
                data[y * TEX_WIDTH + x] = sum * invKernelY;
                int removeIdx = y - radiusY;
                if (removeIdx >= 0) {
                    sum -= temp[removeIdx * TEX_WIDTH + x];
                }
                int addIdx = y + radiusY + 1;
                if (addIdx < TEX_HEIGHT) {
                    sum += temp[addIdx * TEX_WIDTH + x];
                }
            }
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
        int minX = clampFieldX((int) Math.floor(Math.min(x0, Math.min(x1, x2))));
        int maxX = clampFieldX((int) Math.ceil(Math.max(x0, Math.max(x1, x2))));
        int minY = clampFieldY((int) Math.floor(Math.min(y0, Math.min(y1, y2))));
        int maxY = clampFieldY((int) Math.ceil(Math.max(y0, Math.max(y1, y2))));

        float area = edgeFunction(x0, y0, x1, y1, x2, y2);
        if (Math.abs(area) < 1e-4f) {
            return;
        }
        float invArea = 1.0f / area;

        for (int py = minY; py <= maxY; py++) {
            float cy = py + 0.5f;
            int row = py * FIELD_WIDTH;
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
        int steps = Math.max(1, Math.min(FIELD_HEIGHT * 2, (int) Math.ceil(Math.max(Math.abs(dx), Math.abs(dy)))));
        float invSteps = 1.0f / steps;
        for (int s = 0; s <= steps; s++) {
            float t = s * invSteps;
            int tx = clampFieldX(Math.round(x0 + dx * t));
            int ty = clampFieldY(Math.round(y0 + dy * t));
            writeMinHeight(tx, ty, h0 + (h1 - h0) * t);
        }
    }

    private static int clampFieldX(int v) {
        if (v < 0) return 0;
        return Math.min(v, FIELD_WIDTH - 1);
    }

    private static int clampFieldY(int v) {
        if (v < 0) return 0;
        return Math.min(v, FIELD_HEIGHT - 1);
    }

    private static float clampFloat(float v, float min, float max) {
        return Math.max(min, Math.min(max, v));
    }

    private void ensureNodeCapacity(int nodeCount) {
        if (nodeToSlot.length < nodeCount) {
            int cap = Math.max(nodeCount, nodeToSlot.length * 2);
            nodeToSlot = new int[cap];
            dsuParent = new int[cap];
            rootSize = new int[cap];
            nodeComponent = new int[cap];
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
