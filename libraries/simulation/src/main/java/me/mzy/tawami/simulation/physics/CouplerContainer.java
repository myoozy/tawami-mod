package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.util.Utility;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Arrays;
import java.util.List;
import java.util.Map;

/**
 * Two-node, impulse-based coupler constraints.
 *
 * <p>Couplers deliberately do not participate in the beam stiffness matrix:
 * they have no spring/damping coefficients. Latching is velocity-limited by
 * the JBeam latch speed, while an attached pair cancels relative velocity.
 * The impulse required by that constraint, divided by the substep duration,
 * is compared directly with the JBeam coupler strength.</p>
 */
public final class CouplerContainer {
    public static final byte LATCHING = 0;
    public static final byte ATTACHED = 1;
    public static final byte BROKEN = 2;
    public static final byte RELEASED = 3;
    public static final byte OPEN = 4;

    private static final int INITIAL_CAPACITY = 16;
    private static final float MANUAL_CLOSE_SPEED = 1.25f;
    private static final float MANUAL_CLOSE_SLOWDOWN = 5.0f;
    private static final float MANUAL_CLOSE_FORCE = 600.0f;
    private static final float MANUAL_CLOSE_SEAT_RADIUS = 0.001f;
    private static final float SEAT_RAMP_GAIN = 20.0f;
    private static final float RELEASE_HYSTERESIS_FACTOR = 1.15f;

    public int count;
    public int[] node1 = new int[INITIAL_CAPACITY];
    public int[] node2 = new int[INITIAL_CAPACITY];
    public float[] strength = new float[INITIAL_CAPACITY];
    public float[] captureRadius = new float[INITIAL_CAPACITY];
    public float[] lockRadius = new float[INITIAL_CAPACITY];
    public float[] latchSpeed = new float[INITIAL_CAPACITY];
    public String[] breakGroup = new String[INITIAL_CAPACITY];
    public byte[] state = new byte[INITIAL_CAPACITY];
    private boolean[] manualClose = new boolean[INITIAL_CAPACITY];

    private final Map<String, List<Integer>> breakGroupToCouplers = new HashMap<>();
    private final Map<String, List<Integer>> latchGroups = new HashMap<>();
    private boolean[] attachedNodeMask = new boolean[0];
    private int topologyVersion;

    int topologyVersion() {
        return topologyVersion;
    }

    /** Derived scratch, refreshed after internal integration before each soft-contact solve. */
    void prepareSelfCollisionMask() {
        Arrays.fill(attachedNodeMask, false);
        for (int i = 0; i < count; i++) {
            if (state[i] != ATTACHED) continue;
            attachedNodeMask[node1[i]] = true;
            attachedNodeMask[node2[i]] = true;
        }
    }

    boolean suppressesSelfCollision(int node) {
        return node >= 0 && node < attachedNodeMask.length && attachedNodeMask[node];
    }

    public int add(PhysicsSpecs.CouplerSpec spec, int node1Index, int node2Index) {
        return add(spec, node1Index, node2Index, null);
    }

    int add(PhysicsSpecs.CouplerSpec spec, int node1Index, int node2Index, String latchGroup) {
        ensureCapacity();
        int required = Math.max(node1Index, node2Index) + 1;
        if (required > attachedNodeMask.length) {
            attachedNodeMask = Arrays.copyOf(attachedNodeMask,
                    Math.max(required, Math.max(INITIAL_CAPACITY, attachedNodeMask.length * 2)));
        }
        int index = count++;
        node1[index] = node1Index;
        node2[index] = node2Index;
        strength[index] = Math.max(0.0f, spec.strength());
        captureRadius[index] = Math.max(0.0f, spec.captureRadius());
        lockRadius[index] = Math.max(0.0f, spec.lockRadius());
        latchSpeed[index] = Math.max(0.0f, spec.latchSpeed());
        breakGroup[index] = normalizeGroup(spec.breakGroup());
        state[index] = LATCHING;
        manualClose[index] = false;
        if (breakGroup[index] != null) {
            breakGroupToCouplers.computeIfAbsent(breakGroup[index], ignored -> new ArrayList<>())
                    .add(index);
        }
        String group = normalizeGroup(latchGroup);
        if (group != null) {
            latchGroups.computeIfAbsent(group, ignored -> new ArrayList<>()).add(index);
        }
        return index;
    }

    public boolean hasLatchGroup(String group) {
        return latchGroups.containsKey(group);
    }

    public boolean hasPair(int first, int second) {
        for (int i = 0; i < count; i++) {
            if ((node1[i] == first && node2[i] == second) || (node1[i] == second && node2[i] == first)) return true;
        }
        return false;
    }

    boolean isLatchGroupEngaged(String group) {
        List<Integer> indices = latchGroups.get(group);
        if (indices == null) return false;
        for (int index : indices) {
            if (state[index] == ATTACHED || state[index] == LATCHING) return true;
        }
        return false;
    }

    public record LatchEndpoints(int flap, int body) {}

    public LatchEndpoints latchEndpoints(String group, int preferredPart, NodeContainer nodes) {
        List<Integer> indices = latchGroups.get(group);
        if (indices == null) return null;
        for (int index : indices) {
            int first = node1[index], second = node2[index];
            int partA = nodes.partId[first];
            int partB = nodes.partId[second];
            if (partA == partB) continue;
            // The movable panel is the lighter side of the coupler pair (e.g. door/hood/trunk vs chassis).
            // Using mass avoids swapping panel and body when an interior trigger sits on the cabin.
            double massA = partMass(nodes, partA);
            double massB = partMass(nodes, partB);
            boolean firstIsFlap;
            if (Math.abs(massA - massB) > PhysicsWorld.KINDA_SMALL_NUMBER) {
                firstIsFlap = massA < massB;
            } else {
                firstIsFlap = partA == preferredPart;
            }
            return firstIsFlap ? new LatchEndpoints(first, second) : new LatchEndpoints(second, first);
        }
        return null;
    }

    boolean hasOtherEngagedLatchOnPart(String excludedGroup, int part, NodeContainer nodes) {
        for (var entry : latchGroups.entrySet()) {
            if (entry.getKey().equals(excludedGroup)) continue;
            List<Integer> indices = entry.getValue();
            boolean engaged = false;
            boolean touchesPart = false;
            for (int index : indices) {
                if (state[index] == ATTACHED || state[index] == LATCHING) engaged = true;
                if (nodes.partId[node1[index]] == part || nodes.partId[node2[index]] == part) {
                    touchesPart = true;
                }
            }
            if (engaged && touchesPart) return true;
        }
        return false;
    }

    private static double partMass(NodeContainer nodes, int part) {
        double total = 0.0;
        for (int i = 0; i < nodes.count; i++) {
            if (nodes.partId[i] == part) total += nodes.mass[i];
        }
        return total;
    }

    boolean toggleLatchGroup(String group) {
        return toggleLatchGroup(group, false);
    }

    boolean toggleLatchGroup(String group, boolean assistManualClose) {
        List<Integer> indices = latchGroups.get(group);
        if (indices == null) return false;
        boolean engaged = isLatchGroupEngaged(group);
        for (int index : indices) {
            if (state[index] == BROKEN) continue;
            if (!engaged) {
                // Manual close starts a velocity-limited pull from the current separation.
                state[index] = LATCHING;
                manualClose[index] = assistManualClose;
            } else if (state[index] == ATTACHED || state[index] == LATCHING) {
                if (state[index] == ATTACHED) topologyVersion++;
                state[index] = RELEASED;
                manualClose[index] = false;
            }
        }
        return engaged;
    }

    boolean canPushLatchOpen(String group) {
        List<Integer> indices = latchGroups.get(group);
        if (indices == null) return false;
        boolean released = false;
        for (int i = 0; i < indices.size(); i++) {
            int index = indices.get(i);
            if (state[index] == ATTACHED || state[index] == LATCHING) return false;
            released |= state[index] == RELEASED || state[index] == OPEN;
        }
        return released;
    }

    /** Solves each pair once after ordinary forces have updated node velocities. */
    public void solveVelocityConstraints(NodeContainer nodes, float dt) {
        if (!(dt > 0.0f) || !Float.isFinite(dt)) return;
        float invDt = 1.0f / dt;

        for (int i = 0; i < count; i++) {
            if (state[i] == BROKEN) continue;
            int n1 = node1[i];
            int n2 = node2[i];
            float m1 = nodes.mass[n1];
            float m2 = nodes.mass[n2];
            if (!(m1 > PhysicsWorld.KINDA_SMALL_NUMBER)
                    || !(m2 > PhysicsWorld.KINDA_SMALL_NUMBER)) continue;

            float dx = nodes.posX[n2] - nodes.posX[n1];
            float dy = nodes.posY[n2] - nodes.posY[n1];
            float dz = nodes.posZ[n2] - nodes.posZ[n1];
            float distanceSq = dx * dx + dy * dy + dz * dz;
            if (state[i] == RELEASED || state[i] == OPEN) {
                float radius = Math.max(captureRadius[i], lockRadius[i]);
                if (state[i] == RELEASED) {
                    float releaseRadius = radius * RELEASE_HYSTERESIS_FACTOR;
                    if (distanceSq > releaseRadius * releaseRadius) state[i] = OPEN;
                    continue;
                }
                if (!(distanceSq <= radius * radius)) continue;
                state[i] = LATCHING;
                // Seat passively recaptured latches (e.g. a two-stage hood's primary latch)
                // flush to the same seat radius instead of stopping at lockRadius.
                manualClose[i] = true;
            }
            float distance = (float) Math.sqrt(Math.max(0.0f, distanceSq));
            float nx = 0.0f, ny = 0.0f, nz = 0.0f;
            if (distance > PhysicsWorld.KINDA_SMALL_NUMBER) {
                float invDistance = 1.0f / distance;
                nx = dx * invDistance;
                ny = dy * invDistance;
                nz = dz * invDistance;
            }

            float rvx = nodes.velX[n2] - nodes.velX[n1];
            float rvy = nodes.velY[n2] - nodes.velY[n1];
            float rvz = nodes.velZ[n2] - nodes.velZ[n1];
            float desiredX;
            float desiredY;
            float desiredZ;

            boolean assisted = state[i] == LATCHING && manualClose[i] && distance > lockRadius[i];
            if (state[i] == LATCHING && distance > lockRadius[i]) {
                float speedLimit = latchSpeed[i];
                float targetDistance = lockRadius[i];
                if (assisted) {
                    // Return to the authored approach speed before the lock engages,
                    // then glide through lockRadius so the panel seats flush instead of stopping 5 mm open.
                    float outsideCapture = Math.max(0.0f, distance - Math.max(captureRadius[i], lockRadius[i]));
                    float boost = Math.min(MANUAL_CLOSE_SPEED, speedLimit + outsideCapture * MANUAL_CLOSE_SLOWDOWN);
                    speedLimit = Math.max(speedLimit, boost);
                    targetDistance = Math.min(lockRadius[i], MANUAL_CLOSE_SEAT_RADIUS);
                }
                float closingSpeed = Math.min(speedLimit, (distance - targetDistance) * invDt);
                desiredX = -nx * closingSpeed;
                desiredY = -ny * closingSpeed;
                desiredZ = -nz * closingSpeed;
                // Attraction is radial while the latch is still travelling.
                float radialVelocity = rvx * nx + rvy * ny + rvz * nz;
                rvx = nx * radialVelocity;
                rvy = ny * radialVelocity;
                rvz = nz * radialVelocity;
            } else {
                if (state[i] != ATTACHED) {
                    state[i] = ATTACHED;
                    topologyVersion++;
                }
                float seatRadius = Math.min(lockRadius[i], MANUAL_CLOSE_SEAT_RADIUS);
                float correctionSpeed;
                if (distance > lockRadius[i]) {
                    manualClose[i] = false;
                    correctionSpeed = Math.min(latchSpeed[i], (distance - lockRadius[i]) * invDt);
                } else if (manualClose[i] && distance > seatRadius) {
                    // Keep pulling gently until flush while ATTACHED suppresses self-collision
                    // and holds full coupler strength against disturbances.
                    correctionSpeed = Math.min(latchSpeed[i], Math.min(distance * SEAT_RAMP_GAIN, distance * invDt));
                } else {
                    manualClose[i] = false;
                    correctionSpeed = 0.0f;
                }
                desiredX = -nx * correctionSpeed;
                desiredY = -ny * correctionSpeed;
                desiredZ = -nz * correctionSpeed;
            }

            float reducedMass = Utility.reducedMass(m1, m2);
            float impulseX = reducedMass * (desiredX - rvx);
            float impulseY = reducedMass * (desiredY - rvy);
            float impulseZ = reducedMass * (desiredZ - rvz);
            float impulseMagnitude = (float) Math.sqrt(
                    impulseX * impulseX + impulseY * impulseY + impulseZ * impulseZ);
            float requiredForce = impulseMagnitude * invDt;
            if (!Float.isFinite(requiredForce) || (!assisted && requiredForce > strength[i])) {
                if (state[i] == ATTACHED) topologyVersion++;
                state[i] = BROKEN;
                continue;
            }
            if (assisted) {
                // A manual pull can fall short against an obstacle without breaking
                // the latch merely because the requested speed was unreachable.
                float limit = Math.min(MANUAL_CLOSE_FORCE, strength[i]);
                if (requiredForce > limit) {
                    float scale = limit / requiredForce;
                    impulseX *= scale;
                    impulseY *= scale;
                    impulseZ *= scale;
                }
            }

            float invM1 = 1.0f / m1;
            float invM2 = 1.0f / m2;
            nodes.velX[n1] -= impulseX * invM1;
            nodes.velY[n1] -= impulseY * invM1;
            nodes.velZ[n1] -= impulseZ * invM1;
            nodes.velX[n2] += impulseX * invM2;
            nodes.velY[n2] += impulseY * invM2;
            nodes.velZ[n2] += impulseZ * invM2;
        }
    }

    public void breakByGroup(String group) {
        List<Integer> indices = breakGroupToCouplers.get(group);
        if (indices == null) return;
        for (int index : indices) {
            if (state[index] == ATTACHED) topologyVersion++;
            state[index] = BROKEN;
        }
    }

    public void reset() {
        for (int i = 0; i < count; i++) state[i] = LATCHING;
        Arrays.fill(manualClose, false);
        Arrays.fill(attachedNodeMask, false);
        topologyVersion++;
    }

    public void clear() {
        count = 0;
        Arrays.fill(attachedNodeMask, false);
        breakGroupToCouplers.clear();
        latchGroups.clear();
        topologyVersion++;
    }

    private void ensureCapacity() {
        if (count < node1.length) return;
        int newSize = node1.length * 2;
        node1 = Utility.expand(node1, newSize);
        node2 = Utility.expand(node2, newSize);
        strength = Utility.expand(strength, newSize);
        captureRadius = Utility.expand(captureRadius, newSize);
        lockRadius = Utility.expand(lockRadius, newSize);
        latchSpeed = Utility.expand(latchSpeed, newSize);
        breakGroup = java.util.Arrays.copyOf(breakGroup, newSize);
        state = java.util.Arrays.copyOf(state, newSize);
        manualClose = Arrays.copyOf(manualClose, newSize);
    }

    private static String normalizeGroup(String group) {
        return group == null || group.isBlank() ? null : group.trim();
    }
}
