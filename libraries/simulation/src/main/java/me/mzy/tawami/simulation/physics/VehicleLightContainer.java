package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.util.Utility;

import java.util.Arrays;

/**
 * Authored JBeam light emitters ({@code SPOTLIGHT} / {@code POINTLIGHT}) parsed
 * from the {@code props} table. Each emitter rides on three physics nodes
 * ({@code idRef}, {@code idX}, {@code idY}) so crashes, bending, and part
 * detachment move or disable the beam naturally.
 */
public final class VehicleLightContainer {
    private static final int INITIAL_CAPACITY = 16;

    public int count;
    public boolean[] isPointLight = new boolean[INITIAL_CAPACITY];
    public String[] function = new String[INITIAL_CAPACITY];
    public String[] deformGroup = new String[INITIAL_CAPACITY];
    public int[] refNode = new int[INITIAL_CAPACITY];
    public int[] xNode = new int[INITIAL_CAPACITY];
    public int[] yNode = new int[INITIAL_CAPACITY];

    public float[] baseRotX = new float[INITIAL_CAPACITY];
    public float[] baseRotY = new float[INITIAL_CAPACITY];
    public float[] baseRotZ = new float[INITIAL_CAPACITY];
    public float[] baseRotGlobalX = new float[INITIAL_CAPACITY];
    public float[] baseRotGlobalY = new float[INITIAL_CAPACITY];
    public float[] baseRotGlobalZ = new float[INITIAL_CAPACITY];
    public boolean[] hasBaseRotGlobal = new boolean[INITIAL_CAPACITY];

    public float[] baseTransX = new float[INITIAL_CAPACITY];
    public float[] baseTransY = new float[INITIAL_CAPACITY];
    public float[] baseTransZ = new float[INITIAL_CAPACITY];
    public boolean[] hasBaseTrans = new boolean[INITIAL_CAPACITY];
    public float[] baseTransGlobalX = new float[INITIAL_CAPACITY];
    public float[] baseTransGlobalY = new float[INITIAL_CAPACITY];
    public float[] baseTransGlobalZ = new float[INITIAL_CAPACITY];
    public boolean[] hasBaseTransGlobal = new boolean[INITIAL_CAPACITY];

    public float[] colorR = new float[INITIAL_CAPACITY];
    public float[] colorG = new float[INITIAL_CAPACITY];
    public float[] colorB = new float[INITIAL_CAPACITY];
    public float[] range = new float[INITIAL_CAPACITY];
    public float[] brightness = new float[INITIAL_CAPACITY];
    public float[] innerAngleDeg = new float[INITIAL_CAPACITY];
    public float[] outerAngleDeg = new float[INITIAL_CAPACITY];
    public boolean[] castShadows = new boolean[INITIAL_CAPACITY];
    public SlotTransform[] slotContext = new SlotTransform[INITIAL_CAPACITY];

    public int register(
            boolean pointLight,
            String func,
            String deformGrp,
            int ref, int x, int y,
            float rotX, float rotY, float rotZ,
            float rotGX, float rotGY, float rotGZ, boolean hasRotG,
            float transX, float transY, float transZ, boolean hasTrans,
            float transGX, float transGY, float transGZ, boolean hasTransG,
            float r, float g, float b,
            float lightRange, float lightBrightness,
            float innerDeg, float outerDeg,
            boolean shadows,
            SlotTransform context
    ) {
        ensureCapacity();
        int i = count++;
        isPointLight[i] = pointLight;
        function[i] = func != null ? func : "nop";
        deformGroup[i] = deformGrp;
        refNode[i] = ref;
        xNode[i] = x;
        yNode[i] = y;
        baseRotX[i] = rotX;
        baseRotY[i] = rotY;
        baseRotZ[i] = rotZ;
        baseRotGlobalX[i] = rotGX;
        baseRotGlobalY[i] = rotGY;
        baseRotGlobalZ[i] = rotGZ;
        hasBaseRotGlobal[i] = hasRotG;
        baseTransX[i] = transX;
        baseTransY[i] = transY;
        baseTransZ[i] = transZ;
        hasBaseTrans[i] = hasTrans;
        baseTransGlobalX[i] = transGX;
        baseTransGlobalY[i] = transGY;
        baseTransGlobalZ[i] = transGZ;
        hasBaseTransGlobal[i] = hasTransG;
        colorR[i] = r;
        colorG[i] = g;
        colorB[i] = b;
        range[i] = lightRange;
        brightness[i] = lightBrightness;
        innerAngleDeg[i] = innerDeg;
        outerAngleDeg[i] = outerDeg;
        castShadows[i] = shadows;
        slotContext[i] = context;
        return i;
    }

    public void clear() {
        Arrays.fill(function, 0, count, null);
        Arrays.fill(deformGroup, 0, count, null);
        Arrays.fill(slotContext, 0, count, null);
        count = 0;
    }

    private void ensureCapacity() {
        if (count < function.length) return;
        int size = function.length * 2;
        isPointLight = Utility.expand(isPointLight, size);
        function = Arrays.copyOf(function, size);
        deformGroup = Arrays.copyOf(deformGroup, size);
        refNode = Utility.expand(refNode, size);
        xNode = Utility.expand(xNode, size);
        yNode = Utility.expand(yNode, size);
        baseRotX = Utility.expand(baseRotX, size);
        baseRotY = Utility.expand(baseRotY, size);
        baseRotZ = Utility.expand(baseRotZ, size);
        baseRotGlobalX = Utility.expand(baseRotGlobalX, size);
        baseRotGlobalY = Utility.expand(baseRotGlobalY, size);
        baseRotGlobalZ = Utility.expand(baseRotGlobalZ, size);
        hasBaseRotGlobal = Utility.expand(hasBaseRotGlobal, size);
        baseTransX = Utility.expand(baseTransX, size);
        baseTransY = Utility.expand(baseTransY, size);
        baseTransZ = Utility.expand(baseTransZ, size);
        hasBaseTrans = Utility.expand(hasBaseTrans, size);
        baseTransGlobalX = Utility.expand(baseTransGlobalX, size);
        baseTransGlobalY = Utility.expand(baseTransGlobalY, size);
        baseTransGlobalZ = Utility.expand(baseTransGlobalZ, size);
        hasBaseTransGlobal = Utility.expand(hasBaseTransGlobal, size);
        colorR = Utility.expand(colorR, size);
        colorG = Utility.expand(colorG, size);
        colorB = Utility.expand(colorB, size);
        range = Utility.expand(range, size);
        brightness = Utility.expand(brightness, size);
        innerAngleDeg = Utility.expand(innerAngleDeg, size);
        outerAngleDeg = Utility.expand(outerAngleDeg, size);
        castShadows = Utility.expand(castShadows, size);
        slotContext = Arrays.copyOf(slotContext, size);
    }
}
