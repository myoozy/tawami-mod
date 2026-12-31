package me.mzy.tawami.simulation.physics;

import org.joml.Vector3d;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/**
 * Coordinates interactive panel latch handles, triggers, queued toggles, and
 * active opening-assist forces for one {@link SoftBodyVehicle}.
 */
final class VehicleLatchController {
    private static final float KINDA_SMALL_NUMBER = SoftBodyVehicle.KINDA_SMALL_NUMBER;
    private static final float MAX_NODE_SPEED = SoftBodyVehicle.MAX_NODE_SPEED;

    private record LatchToggle(SoftBodyVehicle.LatchHandle handle, boolean assistPanel, String mustReleaseFirst) {
    }

    private record ActiveLatchOpening(String group, int panelPart, LatchOpeningAssist assist) {
    }

    private final SoftBodyVehicle vehicle;
    private final ArrayDeque<LatchToggle> pendingToggles = new ArrayDeque<>();
    private final List<ActiveLatchOpening> activeOpenings = new ArrayList<>();
    private List<SoftBodyVehicle.LatchHandle> handles = List.of();
    private List<LatchTrigger> triggers = List.of();

    VehicleLatchController(SoftBodyVehicle vehicle) {
        this.vehicle = vehicle;
    }

    List<SoftBodyVehicle.LatchHandle> handles() {
        return handles;
    }

    void setHandles(List<SoftBodyVehicle.LatchHandle> handles) {
        this.handles = List.copyOf(handles);
    }

    List<LatchTrigger> triggers() {
        return triggers;
    }

    void setTriggers(List<LatchTrigger> triggers) {
        this.triggers = List.copyOf(triggers);
    }

    void queueToggle(SoftBodyVehicle.LatchHandle handle, boolean assistPanel, String mustReleaseFirst) {
        pendingToggles.addLast(new LatchToggle(handle, assistPanel, mustReleaseFirst));
    }

    void applyToggles() {
        NodeContainer nodes = vehicle.nodes;
        CouplerContainer couplers = vehicle.couplers;
        LatchToggle toggle;
        while ((toggle = pendingToggles.pollFirst()) != null) {
            SoftBodyVehicle.LatchHandle handle = toggle.handle();
            String group = handle.latchGroup();
            if (toggle.mustReleaseFirst() != null && couplers.isLatchGroupEngaged(group)
                    && couplers.isLatchGroupEngaged(toggle.mustReleaseFirst())) {
                continue;
            }
            int panelPart = nodes.partId[handle.node()];
            activeOpenings.removeIf(opening -> opening.group().equals(group));
            if (!couplers.toggleLatchGroup(group, toggle.assistPanel())) {
                if (couplers.hasLatchGroup(group)) {
                    // Closing any latch on a panel cancels lingering opening assist on that panel
                    // (e.g. closing a two-stage hood via its primary latch).
                    activeOpenings.removeIf(opening -> opening.panelPart() == panelPart);
                }
                continue;
            }
            if (toggle.assistPanel()) {
                // Only assist full opening once every latch holding this panel has released.
                if (!couplers.hasOtherEngagedLatchOnPart(group, panelPart, nodes)) {
                    var assist = LatchOpeningAssist.find(vehicle, handle.node(), handle.pushFrom());
                    if (assist != null) {
                        activeOpenings.add(new ActiveLatchOpening(group, panelPart, assist));
                    }
                }
            } else if (handle.pushFrom() >= 0 && handle.openSpeed() > 0.0f) {
                pushLatchOpen(handle);
            }
        }
    }

    void applyOpeningForces(float dt) {
        for (int i = 0; i < activeOpenings.size();) {
            var opening = activeOpenings.get(i);
            if (vehicle.couplers.canPushLatchOpen(opening.group())
                    && opening.assist().apply(vehicle.nodes, vehicle.boundedBeams, dt)) {
                i++;
            } else {
                activeOpenings.remove(i);
            }
        }
    }

    void reset() {
        pendingToggles.clear();
        activeOpenings.clear();
    }

    void clear() {
        handles = List.of();
        triggers = List.of();
        pendingToggles.clear();
        activeOpenings.clear();
    }

    private void pushLatchOpen(SoftBodyVehicle.LatchHandle handle) {
        NodeContainer nodes = vehicle.nodes;
        int door = handle.node();
        int body = handle.pushFrom();
        float doorMass = nodes.mass[door];
        float bodyMass = nodes.mass[body];
        if (!(doorMass > KINDA_SMALL_NUMBER) || !(bodyMass > KINDA_SMALL_NUMBER)) return;
        Vector3d normal = new Vector3d(
                nodes.posX[door] - nodes.posX[body],
                nodes.posY[door] - nodes.posY[body],
                nodes.posZ[door] - nodes.posZ[body]);
        if (!(normal.lengthSquared() > KINDA_SMALL_NUMBER * KINDA_SMALL_NUMBER)
                || !normal.isFinite()) {
            return;
        }
        normal.normalize();

        float speed = Math.min(handle.openSpeed(), MAX_NODE_SPEED);
        float doorSpeed = speed * (bodyMass / (bodyMass + doorMass));
        float bodySpeed = speed * (doorMass / (bodyMass + doorMass));
        nodes.velX[door] += (float) (normal.x * doorSpeed);
        nodes.velY[door] += (float) (normal.y * doorSpeed);
        nodes.velZ[door] += (float) (normal.z * doorSpeed);
        nodes.velX[body] -= (float) (normal.x * bodySpeed);
        nodes.velY[body] -= (float) (normal.y * bodySpeed);
        nodes.velZ[body] -= (float) (normal.z * bodySpeed);
    }
}
