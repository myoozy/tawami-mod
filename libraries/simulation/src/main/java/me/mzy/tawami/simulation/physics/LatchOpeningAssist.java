package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.List;

/**
 * Drives a released panel outward to its authored extension stop (or natural
 * open displacement when no bounded stop exists), then holds with axial friction.
 */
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
    private static final double FALLBACK_OPEN_STROKE = 0.75; // m; latch lift target when no bounded stop exists
    private static final double MIN_STALL_HOLD_TRAVEL = 0.15; // m; stalled past this enters hold instead of dropping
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
    private final double closedGap;
    private double bestLength;
    private double stalledTime;
    private Stop held;
    private double heldDistance;
    private boolean heldByGap;

    private record Stop(int beam, int first, int second, double closed, double stroke, double limitSpring) {
        double remaining(NodeContainer nodes, BoundedBeamContainer beams) {
            double dx = nodes.posX[second] - nodes.posX[first];
            double dy = nodes.posY[second] - nodes.posY[first];
            double dz = nodes.posZ[second] - nodes.posZ[first];
            return beams.longBoundary(beam, beams.restLength[beam]) - Math.sqrt(dx * dx + dy * dy + dz * dz);
        }
    }

    private LatchOpeningAssist(List<Stop> stops, Stop drive, double panelMass,
                               int pushNode, int reactNode, double closedGap,
                               int normalN0, int normalN1, int normalN2, double normalSign) {
        this.stops = stops;
        this.drive = drive;
        this.pushNode = pushNode;
        this.reactNode = reactNode;
        this.closedGap = closedGap;
        this.normalN0 = normalN0;
        this.normalN1 = normalN1;
        this.normalN2 = normalN2;
        this.normalSign = normalSign;
        this.maxDriveForce = Math.clamp(panelMass * DRIVE_ACCEL, MIN_DRIVE_FORCE, MAX_DRIVE_FORCE);
        this.maxHoldForce = Math.clamp(panelMass * HOLD_ACCEL, MIN_HOLD_FORCE, MAX_HOLD_FORCE);
        this.bestLength = drive != null ? drive.closed : closedGap;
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

        // Pick the stiffest stop (the primary physical limiter) rather than the
        // longest-stroke stop, which can be a soft secondary overextension guard
        // that slams the panel into the real stop and rebounds it shut.
        Stop drive = null;
        if (!stops.isEmpty()) {
            drive = stops.getFirst();
            for (int i = 1; i < stops.size(); i++) {
                Stop candidate = stops.get(i);
                if (candidate.limitSpring > drive.limitSpring
                        || (candidate.limitSpring == drive.limitSpring && candidate.stroke > drive.stroke)) {
                    drive = candidate;
                }
            }
        }
        double panelMass = 0.0;
        for (int i = 0; i < nodes.count; i++) {
            if (nodes.partId[i] == part) panelMass += nodes.mass[i];
        }

        int react = bodyAnchor >= 0 && bodyAnchor != flap ? bodyAnchor
                : (drive != null
                ? (nodes.partId[drive.first] == part ? drive.second : drive.first)
                : findBodyAnchor(nodes, vehicle.normalBeams, part, flap));
        // Track the largest triangle on the panel so the outward push direction
        // rotates live with both the vehicle and the opening panel.
        int[] tri = findOutwardReferenceTriangle(nodes, vehicle.triangles, part);
        if (drive == null && (tri == null || react < 0)) return null;

        double closedGap = react >= 0 ? baseDistance(nodes, react, flap) : 0.0;
        if (tri != null && react >= 0) {
            return new LatchOpeningAssist(stops, drive, panelMass, flap, react, closedGap,
                    tri[0], tri[1], tri[2], tri[3]);
        }
        return new LatchOpeningAssist(stops, drive, panelMass, drive.second, drive.first,
                baseDistance(nodes, drive.first, drive.second), -1, -1, -1, 0.0);
    }

    private static int findBodyAnchor(NodeContainer nodes, BeamContainer beams, int part, int flap) {
        for (int i = 0; i < beams.count; i++) {
            if (beams.broken[i]) continue;
            int a = beams.node1[i], b = beams.node2[i];
            if ((nodes.partId[a] == part) == (nodes.partId[b] == part)) continue;
            int body = nodes.partId[a] == part ? b : a;
            if (body != flap) return body;
        }
        return -1;
    }

    private static double baseDistance(NodeContainer nodes, int a, int b) {
        double dx = nodes.baseX[b] - nodes.baseX[a];
        double dy = nodes.baseY[b] - nodes.baseY[a];
        double dz = nodes.baseZ[b] - nodes.baseZ[a];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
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
            stops.add(new Stop(i, a, b, closed, stroke, beams.limitSpring[i]));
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

        // First compute the panel's area-weighted average outward normal so a single
        // oversized vertical lip/fascia triangle cannot dictate the opening direction.
        double avgX = 0.0, avgY = 0.0, avgZ = 0.0;
        double sumPX = 0.0, sumPY = 0.0, sumPZ = 0.0;
        int panelTris = 0;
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
            double tcX = (nodes.baseX[n0] + nodes.baseX[n1] + nodes.baseX[n2]) / 3.0;
            double tcY = (nodes.baseY[n0] + nodes.baseY[n1] + nodes.baseY[n2]) / 3.0;
            double tcZ = (nodes.baseZ[n0] + nodes.baseZ[n1] + nodes.baseZ[n2]) / 3.0;
            if (tx * (tcX - cx) + ty * (tcY - cy) + tz * (tcZ - cz) < 0.0) {
                tx = -tx; ty = -ty; tz = -tz;
            }
            avgX += tx; avgY += ty; avgZ += tz;
            sumPX += tcX; sumPY += tcY; sumPZ += tcZ;
            panelTris++;
        }
        if (panelTris == 0) return null;
        double avgLen = Math.sqrt(avgX * avgX + avgY * avgY + avgZ * avgZ);
        if (!(avgLen > PhysicsWorld.KINDA_SMALL_NUMBER) || !Double.isFinite(avgLen)) return null;
        avgX /= avgLen; avgY /= avgLen; avgZ /= avgLen;
        sumPX = sumPX / panelTris - cx;
        sumPY = sumPY / panelTris - cy;
        sumPZ = sumPZ / panelTris - cz;
        if (avgX * sumPX + avgY * sumPY + avgZ * sumPZ < 0.0) {
            avgX = -avgX; avgY = -avgY; avgZ = -avgZ;
        }

        // Pick one real panel triangle best aligned with that average outward normal,
        // weighted by area, so apply() rotates live with just one cross product.
        int bestN0 = -1, bestN1 = -1, bestN2 = -1;
        double bestScore = 0.0;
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
            double len = Math.sqrt(tx * tx + ty * ty + tz * tz);
            if (!(len > 1e-5)) continue;
            double dot = (tx * avgX + ty * avgY + tz * avgZ) / len;
            double score = Math.abs(dot) * len;
            if (!(score > bestScore)) continue;
            bestScore = score;
            bestN0 = n0;
            bestN1 = n1;
            bestN2 = n2;
            bestSign = dot >= 0.0 ? 1 : -1;
        }
        if (bestN0 < 0) return null;
        return new int[]{bestN0, bestN1, bestN2, bestSign};
    }

    double maxDriveForce() {
        return maxDriveForce;
    }

    double maxHoldForce() {
        return maxHoldForce;
    }

    int driveBeam() {
        return drive != null ? drive.beam : -1;
    }

    boolean apply(NodeContainer nodes, BoundedBeamContainer beams, float dt) {
        double remainingFraction = 1.0;
        boolean hasStops = !stops.isEmpty();
        if (held == null && !heldByGap) {
            if (hasStops) {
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
            } else {
                double gap = liveDistance(nodes, reactNode, pushNode);
                double travel = gap - closedGap;
                remainingFraction = Math.max(0.0, 1.0 - travel / FALLBACK_OPEN_STROKE);
                if (remainingFraction <= HOLD_CAPTURE_FRACTION) {
                    heldByGap = true;
                    heldDistance = gap;
                }
            }
        }

        boolean holdMode = held != null || heldByGap;
        int first;
        int second;
        double stroke;
        if (held != null) {
            if (beams.broken[held.beam]) return false;
            first = held.first;
            second = held.second;
            stroke = held.stroke;
        } else if (heldByGap) {
            first = reactNode;
            second = pushNode;
            stroke = Math.max(MIN_STALL_HOLD_TRAVEL, heldDistance - closedGap);
        } else if (drive != null) {
            if (beams.broken[drive.beam]) return false;
            first = drive.first;
            second = drive.second;
            stroke = drive.stroke;
        } else {
            first = reactNode;
            second = pushNode;
            stroke = FALLBACK_OPEN_STROKE;
        }

        double dx = nodes.posX[second] - nodes.posX[first];
        double dy = nodes.posY[second] - nodes.posY[first];
        double dz = nodes.posZ[second] - nodes.posZ[first];
        double length = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (!Double.isFinite(length)) return false;

        boolean hasLiveNormal = false;
        double normX = 0.0, normY = 0.0, normZ = 0.0;
        if (!holdMode && normalN0 >= 0) {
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
                hasLiveNormal = true;
                normX = nx / nLen;
                normY = ny / nLen;
                normZ = nz / nLen;
            }
        }

        // A zero-length latch gap is normal at the closed pose when driving along the panel normal.
        if (!(length > PhysicsWorld.KINDA_SMALL_NUMBER) && !hasLiveNormal) return false;
        double x = 0.0, y = 0.0, z = 0.0, speed = 0.0;
        if (length > PhysicsWorld.KINDA_SMALL_NUMBER) {
            x = dx / length;
            y = dy / length;
            z = dz / length;
            speed = x * (nodes.velX[second] - nodes.velX[first])
                    + y * (nodes.velY[second] - nodes.velY[first])
                    + z * (nodes.velZ[second] - nodes.velZ[first]);
        } else {
            speed = normX * (nodes.velX[second] - nodes.velX[first])
                    + normY * (nodes.velY[second] - nodes.velY[first])
                    + normZ * (nodes.velZ[second] - nodes.velZ[first]);
        }
        double force;
        int targetFirst = first, targetSecond = second;
        double fxDir = x, fyDir = y, fzDir = z;
        if (holdMode) {
            if (!(length > PhysicsWorld.KINDA_SMALL_NUMBER)) return false;
            // Friction can balance small disturbances at rest. A stronger closing
            // force can slip past it and clear the detent without restarting the drive.
            double remaining = held != null
                    ? beams.longBoundary(held.beam, beams.restLength[held.beam]) - length
                    : heldDistance - length;
            double releaseLimit = held != null ? HOLD_RELEASE_FRACTION * stroke : 0.5 * stroke;
            if (remaining > releaseLimit) return false;
            if (!(nodes.mass[first] > PhysicsWorld.KINDA_SMALL_NUMBER)
                    || !(nodes.mass[second] > PhysicsWorld.KINDA_SMALL_NUMBER)) return false;
            double invFirst = 1.0 / nodes.mass[first], invSecond = 1.0 / nodes.mass[second];
            double acceleration =
                    x * (nodes.forceX[second] * invSecond - nodes.forceX[first] * invFirst)
                    + y * (nodes.forceY[second] * invSecond - nodes.forceY[first] * invFirst)
                    + z * (nodes.forceZ[second] * invSecond - nodes.forceZ[first] * invFirst);
            double freeSpeed = speed + dt * acceleration;
            double holdTargetSpeed = heldByGap && remaining > 0.0
                    ? Math.min(stroke, remaining * APPROACH_RAMP_GAIN)
                    : 0.0;
            force = Math.clamp((holdTargetSpeed - freeSpeed) / (dt * (invFirst + invSecond)),
                    -maxHoldForce, maxHoldForce);
        } else {
            stalledTime += dt;
            if (length > bestLength + PROGRESS_EPSILON_FRACTION * stroke) {
                bestLength = length;
                stalledTime = 0.0;
            }
            if (stalledTime >= STALL_TIMEOUT_SECONDS) {
                // If the panel already opened a meaningful distance before hitting a
                // physical limit (e.g. hinge geometry or a support beam), hold it open
                // instead of dropping it so detent/closing springs slam it shut.
                double gap = liveDistance(nodes, reactNode, pushNode);
                if (gap - closedGap >= MIN_STALL_HOLD_TRAVEL) {
                    heldByGap = true;
                    heldDistance = gap;
                    return true;
                }
                return false;
            }
            double targetSpeed = stroke * Math.min(1.0, remainingFraction * APPROACH_RAMP_GAIN);
            // Measure velocity error on the stop beam itself so its stroke and speed units match
            // regardless of lever arm ratio between the latch node and the stop beam.
            // Only push in the opening direction (never yank a fast-moving panel backward into its latch).
            force = maxDriveForce * Math.clamp((targetSpeed - speed) / stroke, 0.0, 1.0);
            if (hasLiveNormal) {
                targetFirst = reactNode;
                targetSecond = pushNode;
                fxDir = normX;
                fyDir = normY;
                fzDir = normZ;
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

    private static double liveDistance(NodeContainer nodes, int a, int b) {
        double dx = nodes.posX[b] - nodes.posX[a];
        double dy = nodes.posY[b] - nodes.posY[a];
        double dz = nodes.posZ[b] - nodes.posZ[a];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }
}
