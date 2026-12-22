package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.List;

/** Drives a released panel outward to its authored extension stop, then holds with axial friction. */
final class LatchOpeningAssist {
    // Force limits scale with movable panel mass (F = m * a) so light doors and
    // heavy hoods/tailgates open smoothly at the latch lever arm without bending panels.
    private static final double DRIVE_ACCEL = 17.0;          // m/s^2
    private static final double HOLD_ACCEL = 7.0;            // m/s^2
    private static final double MIN_DRIVE_FORCE = 220.0;     // N
    private static final double MAX_DRIVE_FORCE = 2500.0;    // N
    private static final double MIN_HOLD_FORCE = 80.0;       // N
    private static final double MAX_HOLD_FORCE = 700.0;      // N

    private static final double MIN_STOP_STROKE = 0.05;      // m; skips tiny safety-catch/clearance limits
    private static final double STALL_TIMEOUT_SECONDS = 1.0; // s
    private static final double PROGRESS_EPSILON_FRACTION = 0.005;
    private static final double APPROACH_RAMP_GAIN = 5.0;
    private static final double HOLD_CAPTURE_FRACTION = 0.08;
    private static final double HOLD_RELEASE_FRACTION = 0.15;

    private final List<Stop> stops;
    private final Stop drive;
    private final int pushNode;
    private final int reactNode;
    private final int normalN0;
    private final int normalN1;
    private final int normalN2;
    private final double normalSign;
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

    private LatchOpeningAssist(List<Stop> stops, Stop drive, double panelMass,
                               int pushNode, int reactNode,
                               int normalN0, int normalN1, int normalN2, double normalSign) {
        this.stops = stops;
        this.drive = drive;
        this.pushNode = pushNode;
        this.reactNode = reactNode;
        this.normalN0 = normalN0;
        this.normalN1 = normalN1;
        this.normalN2 = normalN2;
        this.normalSign = normalSign;
        this.maxDriveForce = Math.clamp(panelMass * DRIVE_ACCEL, MIN_DRIVE_FORCE, MAX_DRIVE_FORCE);
        this.maxHoldForce = Math.clamp(panelMass * HOLD_ACCEL, MIN_HOLD_FORCE, MAX_HOLD_FORCE);
        this.bestLength = drive.closed;
    }

    static LatchOpeningAssist find(SoftBodyVehicle vehicle, int flap) {
        return find(vehicle, flap, -1);
    }

    static LatchOpeningAssist find(SoftBodyVehicle vehicle, int flap, int bodyAnchor) {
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

        int react = bodyAnchor >= 0 && bodyAnchor != flap ? bodyAnchor
                : (nodes.partId[drive.first] == part ? drive.second : drive.first);
        // Track the largest triangle on the panel so the outward push direction
        // rotates live with both the vehicle and the opening panel.
        int[] tri = findOutwardReferenceTriangle(nodes, vehicle.triangles, part);
        if (tri != null) {
            return new LatchOpeningAssist(stops, drive, panelMass, flap, react,
                    tri[0], tri[1], tri[2], tri[3]);
        }
        return new LatchOpeningAssist(stops, drive, panelMass, drive.second, drive.first,
                -1, -1, -1, 0.0);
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
            if (!(stroke >= MIN_STOP_STROKE) || !Double.isFinite(stroke)) continue;
            stops.add(new Stop(i, a, b, closed, stroke));
        }
        return stops;
    }

    private static int[] findOutwardReferenceTriangle(NodeContainer nodes, TriangleContainer triangles, int part) {
        if (triangles == null || triangles.count == 0 || nodes.count == 0) return null;
        double cx = 0.0, cy = 0.0, cz = 0.0;
        int finite = 0;
        for (int i = 0; i < nodes.count; i++) {
            double x = nodes.baseX[i], y = nodes.baseY[i], z = nodes.baseZ[i];
            if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z)) {
                cx += x; cy += y; cz += z; finite++;
            }
        }
        if (finite == 0) return null;
        cx /= finite; cy /= finite; cz /= finite;

        int bestN0 = -1, bestN1 = -1, bestN2 = -1;
        double bestArea = 0.0;
        int bestSign = 1;
        for (int i = 0; i < triangles.count; i++) {
            int n0 = triangles.node1[i], n1 = triangles.node2[i], n2 = triangles.node3[i];
            if (nodes.partId[n0] != part || nodes.partId[n1] != part || nodes.partId[n2] != part) continue;
            double ax = nodes.baseX[n1] - nodes.baseX[n0];
            double ay = nodes.baseY[n1] - nodes.baseY[n0];
            double az = nodes.baseZ[n1] - nodes.baseZ[n0];
            double bx = nodes.baseX[n2] - nodes.baseX[n0];
            double by = nodes.baseY[n2] - nodes.baseY[n0];
            double bz = nodes.baseZ[n2] - nodes.baseZ[n0];
            double tx = ay * bz - az * by;
            double ty = az * bx - ax * bz;
            double tz = ax * by - ay * bx;
            double area = tx * tx + ty * ty + tz * tz;
            if (!(area > bestArea)) continue;
            double tcX = (nodes.baseX[n0] + nodes.baseX[n1] + nodes.baseX[n2]) / 3.0 - cx;
            double tcY = (nodes.baseY[n0] + nodes.baseY[n1] + nodes.baseY[n2]) / 3.0 - cy;
            double tcZ = (nodes.baseZ[n0] + nodes.baseZ[n1] + nodes.baseZ[n2]) / 3.0 - cz;
            bestArea = area;
            bestN0 = n0;
            bestN1 = n1;
            bestN2 = n2;
            bestSign = (tx * tcX + ty * tcY + tz * tcZ) >= 0.0 ? 1 : -1;
        }
        if (bestN0 < 0 || !(bestArea > 1e-10)) return null;
        return new int[]{bestN0, bestN1, bestN2, bestSign};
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
        int targetFirst = first, targetSecond = second;
        double fxDir = x, fyDir = y, fzDir = z;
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
            // Measure velocity error on the stop beam itself so its stroke and speed units match
            // regardless of lever arm ratio between the latch node and the stop beam.
            // Only push in the opening direction (never yank a fast-moving panel backward into its latch).
            force = maxDriveForce * Math.clamp((targetSpeed - speed) / stroke, 0.0, 1.0);
            if (normalN0 >= 0) {
                double ax = nodes.posX[normalN1] - nodes.posX[normalN0];
                double ay = nodes.posY[normalN1] - nodes.posY[normalN0];
                double az = nodes.posZ[normalN1] - nodes.posZ[normalN0];
                double bx = nodes.posX[normalN2] - nodes.posX[normalN0];
                double by = nodes.posY[normalN2] - nodes.posY[normalN0];
                double bz = nodes.posZ[normalN2] - nodes.posZ[normalN0];
                double nx = (ay * bz - az * by) * normalSign;
                double ny = (az * bx - ax * bz) * normalSign;
                double nz = (ax * by - ay * bx) * normalSign;
                double nLen = Math.sqrt(nx * nx + ny * ny + nz * nz);
                if (nLen > PhysicsWorld.KINDA_SMALL_NUMBER && Double.isFinite(nLen)) {
                    targetFirst = reactNode;
                    targetSecond = pushNode;
                    fxDir = nx / nLen;
                    fyDir = ny / nLen;
                    fzDir = nz / nLen;
                }
            }
        }
        float fx = (float) (fxDir * force), fy = (float) (fyDir * force), fz = (float) (fzDir * force);
        nodes.forceX[targetFirst] -= fx;
        nodes.forceY[targetFirst] -= fy;
        nodes.forceZ[targetFirst] -= fz;
        nodes.forceX[targetSecond] += fx;
        nodes.forceY[targetSecond] += fy;
        nodes.forceZ[targetSecond] += fz;
        return true;
    }
}
