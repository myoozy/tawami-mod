package me.mzy.tawami.minecraft.client.render;

import java.lang.reflect.Method;

/**
 * Reflection-only soft integration with Iris Shaders.
 *
 * <p>Avoids any compile-time dependency on Iris while letting renderers skip
 * decals during Iris's shadow-map pass and soften wide Sky AO when a shader
 * pack already provides real-time shadows and SSAO.</p>
 */
public final class IrisCompat {
    private static final Object IRIS_API_INSTANCE;
    private static final Method IS_RENDERING_SHADOW_PASS;
    private static final Method IS_SHADER_PACK_IN_USE;

    static {
        Object api = null;
        Method shadowPass = null;
        Method shaderPack = null;
        try {
            Class<?> apiClass = Class.forName("net.irisshaders.iris.api.v0.IrisApi");
            Method getInstance = apiClass.getMethod("getInstance");
            api = getInstance.invoke(null);
            if (api != null) {
                shadowPass = apiClass.getMethod("isRenderingShadowPass");
                shaderPack = apiClass.getMethod("isShaderPackInUse");
            }
        } catch (ReflectiveOperationException | LinkageError ignored) {
            // Iris is not installed or uses an incompatible API; fall back cleanly.
        }
        IRIS_API_INSTANCE = api;
        IS_RENDERING_SHADOW_PASS = shadowPass;
        IS_SHADER_PACK_IN_USE = shaderPack;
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

    public static boolean isShaderPackInUse() {
        if (IRIS_API_INSTANCE == null || IS_SHADER_PACK_IN_USE == null) {
            return false;
        }
        try {
            return Boolean.TRUE.equals(IS_SHADER_PACK_IN_USE.invoke(IRIS_API_INSTANCE));
        } catch (ReflectiveOperationException ignored) {
            return false;
        }
    }
}
