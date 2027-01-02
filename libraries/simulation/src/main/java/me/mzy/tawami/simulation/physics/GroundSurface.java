package me.mzy.tawami.simulation.physics;

/**
 * Compact, L1-cache-friendly ground material table indexed by {@code byte} surface IDs.
 *
 * <p>Each surface defines separate static and sliding friction multipliers for smooth
 * ({@code treadCoef = 0}) and deeply treaded ({@code treadCoef = 1}) tires. Tire contacts
 * linearly interpolate between the two using the wheel's {@code treadCoef}, allowing loose
 * surfaces such as sand or mud to remain slippery for street tires while giving off-road
 * tires strong grip. Non-tire vehicle nodes use the smooth (body) multipliers.</p>
 */
public final class GroundSurface {
    public static final byte DEFAULT  = 0;
    public static final byte WOOD     = 1;
    public static final byte METAL    = 2;
    public static final byte DIRT     = 3;
    public static final byte GRASS    = 4;
    public static final byte GRAVEL   = 5;
    public static final byte SAND     = 6;
    public static final byte MUD      = 7;
    public static final byte SNOW     = 8;
    public static final byte ICE      = 9;
    public static final byte BLUE_ICE = 10;
    public static final byte SLIME    = 11;

    public static final int COUNT = 12;

    //                                     DEF    WOOD   MET    DIRT   GRSS   GRVL   SAND   MUD    SNOW   ICE    BICE   SLIME
    private static final float[] SLICK_STATIC  = { 1.00f, 0.85f, 0.80f, 0.58f, 0.55f, 0.48f, 0.30f, 0.22f, 0.26f, 0.12f, 0.06f, 0.40f };
    private static final float[] SLICK_SLIDING = { 1.00f, 0.80f, 0.72f, 0.48f, 0.45f, 0.40f, 0.22f, 0.16f, 0.18f, 0.08f, 0.04f, 0.35f };
    private static final float[] TREAD_STATIC  = { 1.00f, 0.85f, 0.78f, 0.88f, 0.85f, 0.84f, 0.82f, 0.72f, 0.62f, 0.15f, 0.08f, 0.45f };
    private static final float[] TREAD_SLIDING = { 1.00f, 0.80f, 0.70f, 0.82f, 0.78f, 0.78f, 0.74f, 0.62f, 0.52f, 0.10f, 0.05f, 0.40f };

    private GroundSurface() {}

    public static byte sanitize(byte surfaceId) {
        int id = surfaceId & 0xFF;
        return id < COUNT ? surfaceId : DEFAULT;
    }

    public static float tireStaticFriction(byte surfaceId, float treadCoef) {
        int id = surfaceId & 0xFF;
        if (id >= COUNT) id = DEFAULT;
        float tread = Math.clamp(treadCoef, 0.0f, 1.0f);
        float slick = SLICK_STATIC[id];
        return slick + (TREAD_STATIC[id] - slick) * tread;
    }

    public static float tireSlidingFriction(byte surfaceId, float treadCoef) {
        int id = surfaceId & 0xFF;
        if (id >= COUNT) id = DEFAULT;
        float tread = Math.clamp(treadCoef, 0.0f, 1.0f);
        float slick = SLICK_SLIDING[id];
        return slick + (TREAD_SLIDING[id] - slick) * tread;
    }

    public static float bodyStaticFriction(byte surfaceId) {
        int id = surfaceId & 0xFF;
        return SLICK_STATIC[id < COUNT ? id : DEFAULT];
    }

    public static float bodySlidingFriction(byte surfaceId) {
        int id = surfaceId & 0xFF;
        return SLICK_SLIDING[id < COUNT ? id : DEFAULT];
    }
}
