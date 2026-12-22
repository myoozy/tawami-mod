package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.List;

/** Drives the authored extension stop, then applies axial friction near full extension. */
final class LatchOpeningAssist {
    // Force limits scale with movable panel mass (F = m * a) so light doors and
    // heavy hoods/tailgates open with consistent authority.
    private static final double DRIVE_ACCEL = 25.0;          // m/s^2
    private static final double HOLD_ACCEL = 7.0;            // m/s^2
    private static final double MIN_DRIVE_FORCE = 250.0;     // N
    private static final double MAX_DRIVE_FORCE = 2500.0;    // N
    private static final double MIN_HOLD_FORCE = 80.0;       // N
    private static final double MAX_HOLD_FORCE = 700.0;      // N

    private static final double STALL_TIMEOUT_SECONDS = 1.0; // s
    private static final double PROGRESS_EPSILON_FRACTION = 0.005;
    private static final double APPROACH_RAMP_GAIN = 5.0;
    private static final double HOLD_CAPTURE_FRACTION = 0.02;
    private static final double HOLD_RELEASE_FRACTION = 0.07;

    private final List<Stop> stops;
    private final Stop drive;
    private final double maxDriveForce;
    private final double maxHoldForce;
    private double bestLength;
    private double stalledTime;
    private Stop held;

    private record Stop(int beam, int first, int second, double closed, double stroke) {
        double remaining(NodeContainer nodes, BoundedBeamContainer beams) {
            double dx = nodes.posX[second] - nodes.posX[first];
            double dy = nodes.posY[second] - nodes.posY[first];
            double dz = nodes.posZ[second] - nodes.posZ[first];
            return beams.longBoundary(beam, beams.restLength[beam]) - Math.sqrt(dx * dx + dy * dy + dz * dz);
        }
    }

    private LatchOpeningAssist(List<Stop> stops, Stop drive, double panelMass) {
        this.stops = stops;
        this.drive = drive;
        this.maxDriveForce = Math.clamp(panelMass * DRIVE_ACCEL, MIN_DRIVE_FORCE, MAX_DRIVE_FORCE);
        this.maxHoldForce = Math.clamp(panelMass * HOLD_ACCEL, MIN_HOLD_FORCE, MAX_HOLD_FORCE);
        this.bestLength = drive.closed;
    }

    static LatchOpeningAssist find(SoftBodyVehicle vehicle, int flap) {
        var beams = vehicle.boundedBeams;
        var nodes = vehicle.nodes;
        int part = nodes.partId[flap];
        List<Stop> pureStops = collectStops(nodes, beams, part, true);
        List<Stop> stops = pureStops.isEmpty() ? collectStops(nodes, beams, part, false) : pureStops;
        if (stops.isEmpty()) return null;

        // Pick the stop with the longest opening stroke rather than the stiffest
        // limit spring, which can be a short-travel gap limiter near the hinge.
        Stop drive = stops.getFirst();
        for (int i = 1; i < stops.size(); i++) {
            Stop candidate = stops.get(i);
            if (candidate.stroke > drive.stroke) drive = candidate;
        }
        double panelMass = 0.0;
        for (int i = 0; i < nodes.count; i++) {
            if (nodes.partId[i] == part) panelMass += nodes.mass[i];
        }
        return new LatchOpeningAssist(stops, drive, panelMass);
    }

    private static List<Stop> collectStops(NodeContainer nodes, BoundedBeamContainer beams, int part,
                                           boolean pureStopsOnly) {
        List<Stop> stops = new ArrayList<>();
        for (int i = 0; i < beams.count; i++) {
            if (beams.broken[i] || !(beams.limitSpring[i] > 0.0f)) continue;
            if (pureStopsOnly && beams.spring[i] > 0.0f) continue;
            int a = beams.node1[i], b = beams.node2[i];
            if ((nodes.partId[a] == part) == (nodes.partId[b] == part)) continue;
            double dx = nodes.baseX[b] - nodes.baseX[a];
            double dy = nodes.baseY[b] - nodes.baseY[a];
            double dz = nodes.baseZ[b] - nodes.baseZ[a];
            double closed = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double stroke = beams.longBoundary(i, beams.baseRestLength[i]) - closed;
            if (!(stroke > PhysicsWorld.KINDA_SMALL_NUMBER) || !Double.isFinite(stroke)) continue;
            stops.add(new Stop(i, a, b, closed, stroke));
        }
        return stops;
    }

    double maxDriveForce() {
        return maxDriveForce;
    }

    double maxHoldForce() {
        return maxHoldForce;
    }

    int driveBeam() {
        return drive.beam;
    }

    boolean apply(NodeContainer nodes, BoundedBeamContainer beams, float dt) {
        double remainingFraction = 1.0;
        if (held == null) {
            Stop nearest = null;
            for (int i = 0; i < stops.size(); i++) {
                Stop stop = stops.get(i);
                if (beams.broken[stop.beam]) continue;
                double fraction = stop.remaining(nodes, beams) / stop.stroke;
                if (fraction < remainingFraction) {
                    nearest = stop;
                    remainingFraction = fraction;
                }
            }
            if (remainingFraction <= HOLD_CAPTURE_FRACTION) held = nearest;
        }
        Stop active = held == null ? drive : held;
        if (beams.broken[active.beam]) return false;
        int first = active.first, second = active.second;
        double stroke = active.stroke;
        double dx = nodes.posX[second] - nodes.posX[first];
        double dy = nodes.posY[second] - nodes.posY[first];
        double dz = nodes.posZ[second] - nodes.posZ[first];
        double length = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (!(length > PhysicsWorld.KINDA_SMALL_NUMBER) || !Double.isFinite(length)) return false;
        double x = dx / length, y = dy / length, z = dz / length;
        double speed = x * (nodes.velX[second] - nodes.velX[first])
                + y * (nodes.velY[second] - nodes.velY[first])
                + z * (nodes.velZ[second] - nodes.velZ[first]);
        double force;
        if (held != null) {
            // Friction can balance small disturbances at rest. A stronger closing
            // force can slip past it and clear the detent without restarting the drive.
            double remaining = beams.longBoundary(active.beam, beams.restLength[active.beam]) - length;
            if (remaining > HOLD_RELEASE_FRACTION * stroke) return false;
            if (!(nodes.mass[first] > PhysicsWorld.KINDA_SMALL_NUMBER)
                    || !(nodes.mass[second] > PhysicsWorld.KINDA_SMALL_NUMBER)) return false;
            double invFirst = 1.0 / nodes.mass[first], invSecond = 1.0 / nodes.mass[second];
            double acceleration =
                    x * (nodes.forceX[second] * invSecond - nodes.forceX[first] * invFirst)
                    + y * (nodes.forceY[second] * invSecond - nodes.forceY[first] * invFirst)
                    + z * (nodes.forceZ[second] * invSecond - nodes.forceZ[first] * invFirst);
            double freeSpeed = speed + dt * acceleration;
            force = Math.clamp(-freeSpeed / (dt * (invFirst + invSecond)), -maxHoldForce, maxHoldForce);
        } else {
            stalledTime += dt;
            if (length > bestLength + PROGRESS_EPSILON_FRACTION * stroke) {
                bestLength = length;
                stalledTime = 0.0;
            }
            if (stalledTime >= STALL_TIMEOUT_SECONDS) return false;
            double targetSpeed = stroke * Math.min(1.0, remainingFraction * APPROACH_RAMP_GAIN);
            force = maxDriveForce * Math.clamp((targetSpeed - speed) / stroke, -1.0, 1.0);
        }
        float fx = (float) (x * force), fy = (float) (y * force), fz = (float) (z * force);
        nodes.forceX[first] -= fx;
        nodes.forceY[first] -= fy;
        nodes.forceZ[first] -= fz;
        nodes.forceX[second] += fx;
        nodes.forceY[second] += fy;
        nodes.forceZ[second] += fz;
        return true;
    }
}
