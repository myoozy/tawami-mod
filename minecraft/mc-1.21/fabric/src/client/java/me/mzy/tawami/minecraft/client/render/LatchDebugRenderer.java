package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.simulation.physics.LatchTrigger;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderEvents;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import org.joml.Matrix4f;
import org.joml.Vector3d;
import org.joml.Vector3dc;
import org.joml.Vector3f;

import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;

/** Draws debug latch volumes and the soft proximity highlight for interaction buttons. */
public final class LatchDebugRenderer {
    private static final int AVAILABLE = 0xFFFFB84D;
    private static final int AIMED = 0xFF67FF91;
    private static final int GLOW_RGB = 0x67FF91;
    private static final int CIRCLE_SEGMENTS = 24;
    private static final int GLOW_LAYERS = 4;
    private static boolean enabled;

    /** Per-button smoothed visibility so the glow fades in and out instead of popping. */
    private static final Map<String, Float> glowAlpha = new HashMap<>();
    private static long lastFrameNanos;
    private static float glowPulsePhase;

    private LatchDebugRenderer() {}

    public static void setEnabled(boolean value) {
        enabled = value;
    }

    public static boolean isEnabled() {
        return enabled;
    }

    public static void register() {
        WorldRenderEvents.AFTER_ENTITIES.register(context -> {
            MinecraftClient client = MinecraftClient.getInstance();
            if (client.player == null || client.world == null) return;
            float tickDelta = context.tickCounter().getTickDelta(true);
            var targets = ClientVehicleManager.latchTargets(client.player, tickDelta);
            if (targets.isEmpty()) {
                decayAll(1.0f);
                return;
            }
            var aimed = VehicleInputHandler.findAimedLatch(client, tickDelta, targets);
            var cameraPos = context.camera().getPos();
            Vector3d camera = new Vector3d(cameraPos.x, cameraPos.y, cameraPos.z);

            if (enabled) {
                Matrix4f matrix = context.matrixStack().peek().getPositionMatrix();
                VertexConsumer lines = context.consumers().getBuffer(RenderLayer.getLines());
                for (var target : targets) {
                    var volume = target.volume();
                    if (volume.origin().distanceSquared(camera) > 32.0 * 32.0) continue;
                    int color = target == aimed ? AIMED : AVAILABLE;
                    if (volume.radius() > 0) {
                        sphere(lines, matrix, volume, camera, color);
                    } else {
                        box(lines, matrix, volume, camera, color);
                    }
                }
                return;
            }
            if (client.currentScreen != null) {
                decayAll(1.0f);
                return;
            }

            long now = System.nanoTime();
            float dt = lastFrameNanos == 0L ? 0.016f
                    : (float) Math.max(0.0, Math.min(0.1, (now - lastFrameNanos) / 1_000_000_000.0));
            lastFrameNanos = now;
            glowPulsePhase += dt * 4.2f;

            Vector3d ray = ray(context.camera());
            double reach = client.player.getEntityInteractionRange() + 0.75;
            Matrix4f matrix = context.matrixStack().peek().getPositionMatrix();
            VertexConsumer quads = context.consumers().getBuffer(RenderLayer.getDebugQuads());
            Vector3f right = new Vector3f(1.0f, 0.0f, 0.0f).rotate(context.camera().getRotation());
            Vector3f up = new Vector3f(0.0f, 1.0f, 0.0f).rotate(context.camera().getRotation());
            Vector3d rightVector = new Vector3d(right.x, right.y, right.z).normalize();
            Vector3d upVector = new Vector3d(up.x, up.y, up.z).normalize();

            // Smooth the visibility of every interaction button toward its current
            // cursor proximity; old buttons fade out smoothly when the cursor leaves.
            Map<String, Float> nextAlpha = new HashMap<>();
            Map<String, ClientVehicleManager.LatchTarget> byKey = new HashMap<>();
            for (var target : targets) {
                String key = key(target);
                byKey.put(key, target);
                LatchTrigger.Volume volume = target.volume();
                Vector3d toCenter = volume.center().sub(camera, new Vector3d());
                double along = toCenter.dot(ray);
                double perpendicularSq = Math.max(0.0, toCenter.lengthSquared() - along * along);
                float proximity = target == aimed ? 1.0f
                        : proximityFactor(along, perpendicularSq, volume.boundingRadius(), reach);
                float previous = glowAlpha.getOrDefault(key, 0.0f);
                float blend = 1.0f - (float) Math.exp(-dt * (proximity > previous ? 10.0f : 7.0f));
                nextAlpha.put(key, previous + (proximity - previous) * blend);
            }
            Iterator<Map.Entry<String, Float>> fading = glowAlpha.entrySet().iterator();
            while (fading.hasNext()) {
                var entry = fading.next();
                if (nextAlpha.containsKey(entry.getKey())) continue;
                float next = entry.getValue() * (float) Math.exp(-dt * 7.0f);
                if (next <= 0.01f) fading.remove();
                else entry.setValue(next);
            }
            glowAlpha.putAll(nextAlpha);

            for (var entry : nextAlpha.entrySet()) {
                float alpha = entry.getValue();
                if (alpha <= 0.01f) continue;
                var target = byKey.get(entry.getKey());
                if (target == null) continue;
                LatchTrigger.Volume volume = target.volume();
                Vector3d center = volume.center();
                double distance = center.distance(camera);
                if (distance > 6.0 || distance < 1.0e-4) continue;
                double size = Math.max(0.055, Math.min(0.15, distance * 0.030));
                float pulse = 0.94f + 0.06f * (float) Math.sin(glowPulsePhase + entry.getKey().hashCode());
                drawSoftGlow(quads, matrix, center.sub(camera, new Vector3d()), rightVector, upVector,
                        size * pulse, alpha);
            }
        });
    }

    private static void decayAll(float ignored) {
        glowAlpha.clear();
        lastFrameNanos = 0L;
    }

    private static String key(ClientVehicleManager.LatchTarget target) {
        if (target.trigger() != null) return "trigger:" + target.trigger().id();
        var handle = target.handle();
        return "handle:" + handle.latchGroup() + ":" + handle.node();
    }

    static float proximityFactor(double along, double perpendicularSq, double boundingRadius, double reach) {
        if (!(along > 0.0) || along > reach || !Double.isFinite(perpendicularSq)) return 0.0f;
        double tolerance = Math.max(0.28, boundingRadius * 0.75 + 0.18);
        double influence = tolerance * 1.6;
        double perpendicular = Math.sqrt(Math.max(0.0, perpendicularSq));
        if (perpendicular >= influence) return 0.0f;
        float t = (float) (1.0 - perpendicular / influence);
        return t * t * (3.0f - 2.0f * t);
    }

    /**
     * Soft radial glow billboard: several nested camera-facing translucent quads
     * fade toward the edge, so the interaction button "develops" gradually as
     * the cursor approaches instead of drawing an outline.
     */
    private static void drawSoftGlow(VertexConsumer quads, Matrix4f matrix, Vector3dc center,
                                     Vector3dc right, Vector3dc up, double radius, float alpha) {
        int rgb = GLOW_RGB;
        for (int layer = GLOW_LAYERS; layer >= 1; layer--) {
            float scale = layer / (float) GLOW_LAYERS;
            double r = radius * scale;
            float layerAlpha = alpha * (0.13f + 0.12f * (1.0f - scale));
            int color = (Math.max(0, Math.min(255, Math.round(layerAlpha * 255.0f))) << 24) | rgb;
            Vector3d corner0 = point(center, right, up, -r, -r);
            Vector3d corner1 = point(center, right, up, r, -r);
            Vector3d corner2 = point(center, right, up, r, r);
            Vector3d corner3 = point(center, right, up, -r, r);
            vertex(quads, matrix, corner0, color);
            vertex(quads, matrix, corner1, color);
            vertex(quads, matrix, corner2, color);
            vertex(quads, matrix, corner3, color);
        }
        // Bright small core so the highlighted point reads as a glowing button.
        double core = radius * 0.22;
        int coreColor = (Math.max(0, Math.min(255, Math.round(alpha * 190.0f))) << 24) | rgb;
        vertex(quads, matrix, point(center, right, up, -core, -core), coreColor);
        vertex(quads, matrix, point(center, right, up, core, -core), coreColor);
        vertex(quads, matrix, point(center, right, up, core, core), coreColor);
        vertex(quads, matrix, point(center, right, up, -core, core), coreColor);
    }

    private static Vector3d point(Vector3dc center, Vector3dc right, Vector3dc up, double x, double y) {
        return new Vector3d(center)
                .fma(x, right)
                .fma(y, up);
    }

    private static void vertex(VertexConsumer quads, Matrix4f matrix, Vector3dc p, int color) {
        quads.vertex(matrix, (float) p.x(), (float) p.y(), (float) p.z()).color(color);
    }

    private static Vector3d ray(net.minecraft.client.render.Camera camera) {
        Vector3f forward = new Vector3f(0.0f, 0.0f, 1.0f).rotate(camera.getRotation());
        Vector3d ray = new Vector3d(forward.x, forward.y, forward.z);
        return ray.lengthSquared() > 1.0e-10 ? ray.normalize() : new Vector3d(0.0, 0.0, 1.0);
    }

    private static void box(VertexConsumer lines, Matrix4f matrix, LatchTrigger.Volume volume,
                            Vector3dc camera, int color) {
        Vector3d[] corners = new Vector3d[8];
        for (int i = 0; i < corners.length; i++) corners[i] = volume.corner(i).sub(camera);
        for (int i = 0; i < corners.length; i++) {
            for (int bit = 1; bit < 8; bit <<= 1) {
                if ((i & bit) == 0) line(lines, matrix, corners[i], corners[i | bit], color);
            }
        }
    }

    private static void sphere(VertexConsumer lines, Matrix4f matrix, LatchTrigger.Volume volume,
                               Vector3dc camera, int color) {
        Vector3d center = volume.origin().sub(camera, new Vector3d());
        for (int axis = 0; axis < 3; axis++) {
            Vector3d last = circlePoint(center, axis, volume.radius(), 0);
            for (int step = 1; step <= CIRCLE_SEGMENTS; step++) {
                Vector3d next = circlePoint(center, axis, volume.radius(), step);
                line(lines, matrix, last, next, color);
                last = next;
            }
        }
    }

    private static Vector3d circlePoint(Vector3dc center, int axis, double radius, int step) {
        double angle = 2 * Math.PI * step / CIRCLE_SEGMENTS;
        Vector3d point = new Vector3d(center);
        int first = (axis + 1) % 3;
        int second = (axis + 2) % 3;
        point.setComponent(first, center.get(first) + radius * Math.cos(angle));
        point.setComponent(second, center.get(second) + radius * Math.sin(angle));
        return point;
    }

    private static void line(VertexConsumer lines, Matrix4f matrix, Vector3dc from, Vector3dc to, int color) {
        Vector3d direction = to.sub(from, new Vector3d()).normalize();
        if (!direction.isFinite()) return;
        lines.vertex(matrix, (float) from.x(), (float) from.y(), (float) from.z())
                .color(color).normal((float) direction.x, (float) direction.y, (float) direction.z);
        lines.vertex(matrix, (float) to.x(), (float) to.y(), (float) to.z())
                .color(color).normal((float) direction.x, (float) direction.y, (float) direction.z);
    }
}
