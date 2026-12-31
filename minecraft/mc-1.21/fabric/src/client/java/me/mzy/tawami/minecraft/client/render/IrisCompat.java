package me.mzy.tawami.minecraft.client.render;

import java.lang.reflect.Method;

/**
 * Reflection-only soft integration with Iris Shaders.
 *
 * <p>Avoids any compile-time dependency on Iris while allowing ground decals to
 * skip Iris's shadow-map pass so they never cast artefacts into sun shadows.</p>
 */
public final class IrisCompat {
    private static final Object IRIS_API_INSTANCE;
    private static final Method IS_RENDERING_SHADOW_PASS;

    static {
        Object api = null;
        Method shadowPass = null;
        try {
            Class<?> apiClass = Class.forName("net.irisshaders.iris.api.v0.IrisApi");
            Method getInstance = apiClass.getMethod("getInstance");
            api = getInstance.invoke(null);
            if (api != null) {
                shadowPass = apiClass.getMethod("isRenderingShadowPass");
            }
        } catch (ReflectiveOperationException | LinkageError ignored) {
            // Iris is not installed or uses an incompatible API; fall back cleanly.
        }
        IRIS_API_INSTANCE = api;
        IS_RENDERING_SHADOW_PASS = shadowPass;
    }

    private IrisCompat() {
    }

    public static boolean isRenderingShadowPass() {
        if (IRIS_API_INSTANCE == null || IS_RENDERING_SHADOW_PASS == null) {
            return false;
        }
        try {
            return Boolean.TRUE.equals(IS_RENDERING_SHADOW_PASS.invoke(IRIS_API_INSTANCE));
        } catch (ReflectiveOperationException ignored) {
            return false;
        }
    }
}
