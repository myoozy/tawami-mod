package me.mzy.tawami.minecraft.client.physics;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.debug.PhysicsTraceController;
import me.mzy.tawami.minecraft.client.hud.ClientVehicleHudRenderer;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.simulation.physics.AsyncPhysicsScheduler;
import me.mzy.tawami.simulation.physics.PhysicsWorld;
import net.minecraft.client.MinecraftClient;
import net.minecraft.text.Text;

import java.util.Locale;

/** Owns client-tick ordering around the asynchronous physics barrier. */
public final class ClientPhysicsLoop {
    private static final double DELTA_TIME = 0.05;
    private static final double FRAME_BUDGET_MS = 1000.0 / 60.0;
    private static final long NOTICE_INTERVAL_NANOS = 5_000_000_000L;
    private final PhysicsWorld world;
    private final AsyncPhysicsScheduler scheduler;
    private final VehicleInputHandler input;
    private final PhysicsTraceController trace;
    private long lastOverrunNoticeNanos;
    private long lastClientStallNoticeNanos;
    private boolean failureReported;
    private double lastTotalMs;

    public ClientPhysicsLoop(PhysicsWorld world, AsyncPhysicsScheduler scheduler,
                             VehicleInputHandler input, PhysicsTraceController trace) {
        this.world = world;
        this.scheduler = scheduler;
        this.input = input;
        this.trace = trace;
    }

    public void tick(MinecraftClient client) {
        AsyncPhysicsScheduler.Completion completion = scheduler.finishPreviousStep();
        if (completion != null) {
            if (completion.timings() != null) lastTotalMs = completion.timings()[0];
            reportCompletion(client, completion);
        }
        trace.tick(client);

        // Lifecycle changes and HUD reads are safe only after the worker joined.
        ClientVehicleManager.update(client);
        for (var vehicle : world.vehicles) {
            vehicle.powertrain.publishGaugeElectrics();
        }
        if (client.world == null || world.vehicles.isEmpty()) lastTotalMs = 0.0;
        ClientVehicleHudRenderer.publish(client, lastTotalMs);
        BeamDebugRenderer.publish(world.vehicles);
        world.checkAutomaticTrace(client.player != null && client.world != null);
        if (client.player == null || client.world == null || scheduler.failure() != null) return;

        input.tick(client);
        // Host capture runs here; workers then own the numerical substeps.
        if (!world.vehicles.isEmpty()) scheduler.startStep(DELTA_TIME);
    }

    private void reportCompletion(MinecraftClient client, AsyncPhysicsScheduler.Completion completion) {
        if (completion.failure() != null) {
            if (!failureReported) {
                failureReported = true;
                Tawami.LOGGER.error("Asynchronous Tawami physics stopped after a worker failure", completion.failure());
                notify(client, "Physics worker failed; simulation stopped. Check latest.log.");
            }
            return;
        }

        boolean clientStall = completion.exceedsClientBudget(FRAME_BUDGET_MS);
        if (!clientStall && !completion.overBudget()) return;

        long now = System.nanoTime();
        boolean reportStall = clientStall && noticeDue(now, lastClientStallNoticeNanos);
        boolean reportOverrun = completion.overBudget() && noticeDue(now, lastOverrunNoticeNanos);
        if (!reportStall && !reportOverrun) return;
        if (reportStall) lastClientStallNoticeNanos = now;
        if (reportOverrun) lastOverrunNoticeNanos = now;

        double totalMs = completion.timings()[0];
        String details = String.format(Locale.ROOT,
                "%.2f ms (tick waited %.2f ms), prepare %.2f ms, worker + queue %.2f ms, publish %.2f ms",
                totalMs, completion.waitMs(), completion.preparationMs(),
                completion.simulationAndQueueMs(), completion.publicationMs());
        if (reportOverrun) {
            Tawami.LOGGER.error("Tawami physics step exceeded the 50 ms tick budget: {}", details);
            notify(client, String.format(Locale.ROOT, "Physics overrun: %.2f ms (tick barrier %.2f ms)",
                    totalMs, completion.waitMs()));
        } else {
            Tawami.LOGGER.warn("Tawami physics exceeded the client frame budget: {}", details);
        }
    }

    private static boolean noticeDue(long now, long lastNotice) {
        return lastNotice == 0L || now - lastNotice >= NOTICE_INTERVAL_NANOS;
    }

    private static void notify(MinecraftClient client, String message) {
        if (client.player != null) client.player.sendMessage(Text.literal("[Tawami] " + message), false);
    }
}
