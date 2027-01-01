package me.mzy.tawami.minecraft.client.render;

/**
 * Shared tuning parameters for vehicle decal lighting, clustering, surface caching,
 * and projection-space occlusion.
 */
final class VehicleLightParams {
    private VehicleLightParams() {
    }

    // --- Render distance, LOD & surface projection ---
    static final double MAX_RENDER_DISTANCE = 48.0;
    static final double MAX_RENDER_DISTANCE_SQ = MAX_RENDER_DISTANCE * MAX_RENDER_DISTANCE;
    static final double FADE_START_DISTANCE = 32.0;
    /** Beyond 24 blocks, skip occlusion and subdivision to keep multi-vehicle cost low. */
    static final double OCCLUSION_LOD_DISTANCE_SQ = 24.0 * 24.0;
    static final float SHADOW_SURFACE_BIAS = 0.006f;
    /** Eyes layer lacks VIEW_OFFSET_Z_LAYERING, so use a slightly wider normal bias to prevent Z-fighting. */
    static final float EYES_SURFACE_BIAS = 0.01f;
    static final float MIN_FADE = 0.005f;
    static final float MIN_VISIBLE_INTENSITY = 0.002f;
    static final float NEAR_DEPTH_MIN = 0.25f;
    static final float NEAR_FADE_DEPTH = 0.35f;
    static final float INCIDENCE_BASE = 0.35f;
    static final float INCIDENCE_GAIN = 0.17f;
    /** Half-diagonal of a 1x1x1 block (sqrt(3)/2) used as conservative face culling margin. */
    static final float BLOCK_HALF_DIAG = 0.87f;
    static final int LOG_SAMPLE_INTERVAL = 600;

    // --- Projection-space occlusion & adaptive boundary subdivision ---
    /** Low-resolution projection-space depth buffer (32x16 = 2 KiB, fits in L1 cache). */
    static final int OCC_W = 32;
    static final int OCC_H = 16;
    /** Small depth bias beyond an occluder's far corner to prevent wall self-occlusion without detaching shadows. */
    static final float OCC_BIAS = 0.08f;
    static final float OCC_FADE_SPAN = 0.35f;
    /** Visibility spread across a quad that triggers 2x2 boundary subdivision to avoid 1-block triangle creases. */
    static final float OCC_SUBDIV_THRESHOLD = 0.20f;
    /** Only faces steeper than ~22 deg to the beam (walls/barriers, not grazing road) write occluders. */
    static final float OCC_MIN_INCIDENCE = 0.38f;
    /** Max adaptive boundary subdivision depth: 0 = off, 1 = 2x2, 2 = adaptive 4x4. */
    static final int MAX_SUBDIV_DEPTH = 2;

    // --- Receiving-surface cache ---
    static final float CACHE_MOVE_THRESHOLD = 1.5f;
    static final float CACHE_MOVE_THRESHOLD_SQ = CACHE_MOVE_THRESHOLD * CACHE_MOVE_THRESHOLD;
    /** cos(12 deg) covers yaw, pitch and roll before triggering a surface refresh. */
    static final float CACHE_ANGLE_COS_THRESHOLD = (float) Math.cos(Math.toRadians(12.0));
    /** Refresh parked vehicles every 0.5 s (10 ticks) to pick up nearby block edits. */
    static final long CACHE_REFRESH_TICKS = 10L;
    static final float CACHE_EXPAND_RANGE = 0.5f;
    static final float CACHE_EXPAND_WIDTH = 0.32f;
    static final float CACHE_EXPAND_HEIGHT = 0.25f;
    static final float CACHE_RANGE_SLACK = 0.25f;
    static final float CACHE_ANGLE_SLACK = 0.05f;
    /** Max VoxelShape sub-boxes extracted per non-full opaque block (stairs use 2-3). */
    static final int MAX_SUB_BOXES_PER_BLOCK = 4;

    // --- Lamp clustering & cookie texture pool ---
    static final int MAX_ACTIVE_LIGHTS = 32;
    static final int MAX_CLUSTERS = 8;
    static final int MAX_MEMBERS_PER_CLUSTER = 8;
    /** Merge nearby co-directional lamps (<= 2.8 m) into one solver cone; individual cones are baked into the cookie. */
    static final float CLUSTER_MAX_DIST_SQ = 2.8f * 2.8f;
    /** cos(18 deg): co-directional lamps merge; side/rear/bent lamps split automatically. */
    static final float CLUSTER_MIN_COS = (float) Math.cos(Math.toRadians(18.0));
    static final int COOKIE_TEX_SIZE = 128;
    static final int COOKIE_POOL_SLOTS = 16;

    // --- JBeam optical mapping & cookie synthesis ---
    /** Unified monotonic range scale applied to JBeam lightRange (clamped to [MIN_RANGE, MAX_RANGE]). */
    static final float RANGE_SCALE = 0.45f;
    static final float MIN_RANGE = 2.5f;
    static final float MAX_RANGE = 28.0f;
    /** Bi-projector "lowhighbeam" upward pitch lift and range boost when switched to high beam. */
    static final float HIGH_BEAM_LIFT = 0.045f;
    static final float HIGH_BEAM_RANGE_MULT = 1.45f;
    static final float HIGH_BEAM_MIN_RANGE = 18.0f;
    /** Minimum effective range for a non-auxiliary spotlight to cast occlusion shadows. */
    static final float SHADOW_MIN_RANGE = 8.5f;
    static final float MIN_LAMP_BRIGHTNESS = 0.15f;
    static final float MAX_LAMP_BRIGHTNESS = 1.8f;
    static final float MIN_HALF_ANGLE_DEG = 16f;
    static final float MAX_HALF_ANGLE_DEG = 56f;
    /** Near-field reference distance used to size cluster cone envelopes without clipping separated lamps. */
    static final float CLUSTER_REF_DIST_MAX = 3.0f;
    static final float CLUSTER_REF_DIST_FRAC = 0.35f;
    static final float MAX_CLUSTER_WIDTH = 1.45f;
    static final float MAX_CLUSTER_HEIGHT = 0.90f;
    static final float MIN_MULTI_LAMP_HEIGHT = 0.58f;
    static final double COOKIE_ASSUMED_LAMP_HEIGHT = 0.75;
    static final double COOKIE_MIN_ROW_DIST = 0.85;
    static final double COOKIE_OVERLAP_COMPRESSION = 0.18;
    static final double COOKIE_EDGE_FADE_SLOPE = 12.0;

    // Low-beam layered lobe weights: focused per-lamp core + wide horizontal fan.
    static final double LOW_BEAM_CORE_WEIGHT = 0.68;
    static final double LOW_BEAM_FAN_WEIGHT = 0.52;

    // --- Fallback single low-beam frame (vehicles without authored JBeam lights) ---
    static final float FALLBACK_RANGE = 16f;
    static final float FALLBACK_WIDTH = 0.68f;
    static final float FALLBACK_HEIGHT = 0.34f;
    static final float FALLBACK_MOUNT_HEIGHT = 0.75f;
    static final float FALLBACK_AIM_PITCH_SIN = (float) Math.sin(Math.toRadians(3.0));
}
