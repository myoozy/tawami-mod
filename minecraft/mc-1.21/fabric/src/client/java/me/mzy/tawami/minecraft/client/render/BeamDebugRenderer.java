package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.TawamiClient;
import me.mzy.tawami.simulation.physics.BeamContainer;
import me.mzy.tawami.simulation.physics.LBeamContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.TorsionBarContainer;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderEvents;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import net.minecraft.client.util.math.MatrixStack;
import net.minecraft.entity.Entity;
import net.minecraft.util.math.Vec3d;

import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;

/** Optional beam wireframe rendered from the physics timeline's published snapshots. */
public final class BeamDebugRenderer {
    private static volatile boolean enabled;
    private static float[] x = new float[0];
    private static float[] y = new float[0];
    private static float[] z = new float[0];
    private record Colors(int[] normal, int[] support, int[] bounded, int[] anisotropic,
                          int[] pressured, int[] angular, int[] torsion) {}
    private static final Map<SoftBodyVehicle, Colors> colors = new IdentityHashMap<>();

    private BeamDebugRenderer() {}

    public static boolean setEnabled(boolean value) {
        enabled = value;
        if (!value) colors.clear();
        return enabled;
    }

    public static boolean isEnabled() {
        return enabled;
    }

    /** Called on the client thread after joining physics; positions remain on the 200 Hz timeline. */
    public static void publish(List<SoftBodyVehicle> vehicles) {
        colors.clear();
        if (!enabled) return;
        for (SoftBodyVehicle vehicle : vehicles) {
            colors.put(vehicle, new Colors(
                    BeamDebugColors.capture(vehicle.normalBeams), BeamDebugColors.capture(vehicle.supportBeams),
                    BeamDebugColors.capture(vehicle.boundedBeams), BeamDebugColors.capture(vehicle.anisotropicBeams),
                    BeamDebugColors.capture(vehicle.pressuredBeams),
                    BeamDebugColors.capture(vehicle.lBeams), BeamDebugColors.capture(vehicle.torsionbars)));
        }
    }

    public static void register() {
        WorldRenderEvents.AFTER_ENTITIES.register(context -> {
            if (!enabled) return;
            MinecraftClient client = MinecraftClient.getInstance();
            if (client.world == null) return;

            Vec3d cameraPos = context.camera().getPos();
            MatrixStack stack = context.matrixStack();
            VertexConsumer lines = context.consumers().getBuffer(RenderLayer.getLines());
            float tickDelta = context.tickCounter().getTickDelta(true);

            for (SoftBodyVehicle vehicle : TawamiClient.PHYSICS_WORLD.vehicles) {
                Colors snapshot = colors.get(vehicle);
                if (snapshot == null) continue;
                Entity entity = ClientVehicleManager.entityFor(vehicle);
                if (entity == null || !ensureCapacity(vehicle.nodes.count)) continue;
                Vec3d origin = ClientVehicleManager.getRenderedEntityOrigin(entity, tickDelta);
                if (!vehicle.renderTimeline.sampleAtTickDeltaRelativeTo(
                        tickDelta, origin.x, origin.y, origin.z, x, y, z, vehicle.nodes.count)) {
                    continue;
                }

                // Subtract in double precision before MatrixStack converts the translation to floats.
                stack.push();
                stack.translate(origin.x - cameraPos.x, origin.y - cameraPos.y, origin.z - cameraPos.z);
                var matrix = stack.peek().getPositionMatrix();
                draw(lines, matrix, vehicle.normalBeams, snapshot.normal());
                draw(lines, matrix, vehicle.supportBeams, snapshot.support());
                draw(lines, matrix, vehicle.boundedBeams, snapshot.bounded());
                draw(lines, matrix, vehicle.anisotropicBeams, snapshot.anisotropic());
                draw(lines, matrix, vehicle.pressuredBeams, snapshot.pressured());
                drawLBeams(lines, matrix, vehicle.lBeams, snapshot.angular());
                drawTorsionBars(lines, matrix, vehicle.torsionbars, snapshot.torsion());
                stack.pop();
            }
        });
    }

    private static boolean ensureCapacity(int count) {
        if (count < 0) return false;
        if (x.length < count) {
            x = new float[count];
            y = new float[count];
            z = new float[count];
        }
        return true;
    }

    private static void draw(VertexConsumer lines, org.joml.Matrix4f matrix, BeamContainer beams, int[] colors) {
        for (int i = 0; i < beams.count; i++) {
            drawLine(lines, matrix, beams.node1[i], beams.node2[i], colors[i]);
        }
    }

    private static void drawLBeams(VertexConsumer lines, org.joml.Matrix4f matrix, LBeamContainer beams, int[] colors) {
        for (int i = 0; i < beams.count; i++) {
            int first = beams.node1[i];
            int second = beams.node2[i];
            int third = beams.node3[i];
            drawLine(lines, matrix, first, second, colors[i]);
            drawLine(lines, matrix, first, third, colors[i]);
            drawLine(lines, matrix, second, third, colors[i]);
        }
    }

    private static void drawTorsionBars(VertexConsumer lines, org.joml.Matrix4f matrix, TorsionBarContainer bars, int[] colors) {
        for (int i = 0; i < bars.count; i++) {
            drawLine(lines, matrix, bars.node1[i], bars.node2[i], colors[i]);
            drawLine(lines, matrix, bars.node2[i], bars.node3[i], colors[i]);
            drawLine(lines, matrix, bars.node3[i], bars.node4[i], colors[i]);
        }
    }

    private static void drawLine(VertexConsumer lines, org.joml.Matrix4f matrix, int first, int second, int color) {
        float dx = x[second] - x[first];
        float dy = y[second] - y[first];
        float dz = z[second] - z[first];
        float length = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (!(length > 0.0f) || !Float.isFinite(length)) return;
        // The line shader uses this direction to expand the segment in screen space.
        dx /= length;
        dy /= length;
        dz /= length;
        lines.vertex(matrix, x[first], y[first], z[first]).color(color).normal(dx, dy, dz);
        lines.vertex(matrix, x[second], y[second], z[second]).color(color).normal(dx, dy, dz);
    }
}
