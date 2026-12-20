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
    private final Map<String, GroupForces> groupForceConfig = new HashMap<>();
    private final Map<String, Float> openForceRemaining = new HashMap<>();
    private final Map<String, Float> closeForceRemaining = new HashMap<>();
    private boolean[] attachedNodeMask = new boolean[0];

    private record GroupForces(float openMagnitude, float openDuration,
                               float closeMagnitude, float closeDuration) {
    }

    /** Installs authored advancedCouplerControl opening/closing forces for a latch group. */
    public void configureLatchGroupForces(String group, float openMagnitude, float openDuration,
                                          float closeMagnitude, float closeDuration) {
        String key = normalizeGroup(group);
        if (key == null) return;
        float openMag = positive(openMagnitude);
        float openDur = positive(openDuration);
        float closeMag = positive(closeMagnitude);
        float closeDur = positive(closeDuration);
        if ((openMag > 0.0f && openDur > 0.0f) || (closeMag > 0.0f && closeDur > 0.0f)) {
            groupForceConfig.put(key, new GroupForces(openMag, openDur, closeMag, closeDur));
        }
    }

    private static float positive(float value) {
        return Float.isFinite(value) && value > 0.0f ? value : 0.0f;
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

    public LatchEndpoints latchEndpointsForPart(String group, int part, NodeContainer nodes) {
        List<Integer> indices = latchGroups.get(group);
        if (indices == null) return null;
        for (int index : indices) {
            int first = node1[index], second = node2[index];
            boolean firstOnPart = nodes.partId[first] == part;
            boolean secondOnPart = nodes.partId[second] == part;
            if (firstOnPart != secondOnPart) {
                return firstOnPart ? new LatchEndpoints(first, second) : new LatchEndpoints(second, first);
            }
        }
        return null;
    }

    boolean toggleLatchGroup(String group) {
        return toggleLatchGroup(group, false);
    }

    boolean toggleLatchGroup(String group, boolean assistManualClose) {
        List<Integer> indices = latchGroups.get(group);
        if (indices == null) return false;
        boolean engaged = isLatchGroupEngaged(group);
        GroupForces forces = groupForceConfig.get(normalizeGroup(group));
        if (engaged) {
            closeForceRemaining.remove(group);
            if (forces != null && forces.openMagnitude > 0.0f && forces.openDuration > 0.0f) {
                openForceRemaining.put(group, forces.openDuration);
            }
        } else {
            openForceRemaining.remove(group);
            if (forces != null && forces.closeMagnitude > 0.0f && forces.closeDuration > 0.0f) {
                closeForceRemaining.put(group, forces.closeDuration);
            }
        }
        for (int index : indices) {
            if (state[index] == BROKEN) continue;
            if (!engaged) {
                // Manual close starts a velocity-limited pull from the current separation.
                state[index] = LATCHING;
                manualClose[index] = assistManualClose;
            } else if (state[index] == ATTACHED || state[index] == LATCHING) {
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

    /**
     * Applies BeamNG advancedCouplerControl {@code openForceMagnitude} /
     * {@code closeForceMagnitude} forces along each released latch pair's axis.
     * Opening pushes the two nodes apart; closing pulls them together.
     */
    void applyLatchGroupForces(NodeContainer nodes, float dt) {
        if (!(dt > 0.0f) || !Float.isFinite(dt)) return;
        if (openForceRemaining.isEmpty() && closeForceRemaining.isEmpty()) return;
        applyGroupForceTimers(openForceRemaining, true, nodes, dt);
        applyGroupForceTimers(closeForceRemaining, false, nodes, dt);
    }

    private void applyGroupForceTimers(Map<String, Float> timers, boolean opening,
                                       NodeContainer nodes, float dt) {
        var iterator = timers.entrySet().iterator();
        while (iterator.hasNext()) {
            var entry = iterator.next();
            String group = entry.getKey();
            GroupForces forces = groupForceConfig.get(group);
            if (forces == null) {
                iterator.remove();
                continue;
            }
            float magnitude = opening ? forces.openMagnitude : forces.closeMagnitude;
            float remaining = entry.getValue();
            if (!(magnitude > 0.0f) || remaining <= 0.0f) {
                iterator.remove();
                continue;
            }
            float scale = Math.min(1.0f, remaining / dt);
            boolean applied = false;
            List<Integer> indices = latchGroups.get(group);
            if (indices != null) {
                for (int index : indices) {
                    byte stateValue = state[index];
                    if (stateValue == BROKEN) continue;
                    if (opening) {
                        if (stateValue == ATTACHED || stateValue == LATCHING) continue;
                    } else if (stateValue == ATTACHED) {
                        continue;
                    }
                    int n1 = node1[index], n2 = node2[index];
                    if (!(nodes.mass[n1] > PhysicsWorld.KINDA_SMALL_NUMBER)
                            || !(nodes.mass[n2] > PhysicsWorld.KINDA_SMALL_NUMBER)) continue;
                    float dx = nodes.posX[n2] - nodes.posX[n1];
                    float dy = nodes.posY[n2] - nodes.posY[n1];
                    float dz = nodes.posZ[n2] - nodes.posZ[n1];
                    float distSq = dx * dx + dy * dy + dz * dz;
                    if (!(distSq > PhysicsWorld.KINDA_SMALL_NUMBER * PhysicsWorld.KINDA_SMALL_NUMBER)) continue;
                    float invDist = 1.0f / (float) Math.sqrt(distSq);
                    float f = magnitude * scale;
                    float fx = dx * invDist * f;
                    float fy = dy * invDist * f;
                    float fz = dz * invDist * f;
                    if (opening) {
                        nodes.forceX[n1] -= fx; nodes.forceY[n1] -= fy; nodes.forceZ[n1] -= fz;
                        nodes.forceX[n2] += fx; nodes.forceY[n2] += fy; nodes.forceZ[n2] += fz;
                    } else {
                        nodes.forceX[n1] += fx; nodes.forceY[n1] += fy; nodes.forceZ[n1] += fz;
                        nodes.forceX[n2] -= fx; nodes.forceY[n2] -= fy; nodes.forceZ[n2] -= fz;
                    }
                    applied = true;
                }
            }
            remaining -= dt;
            if (remaining <= 0.0f || !applied) {
                iterator.remove();
            } else {
                entry.setValue(remaining);
            }
        }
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
                float radiusSq = radius * radius;
                if (state[i] == RELEASED) {
                    if (distanceSq > radiusSq) state[i] = OPEN;
                    continue;
                }
                if (!(distanceSq <= radiusSq)) continue;
                state[i] = LATCHING;
                manualClose[i] = false;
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
                if (assisted) {
                    // Return to the authored approach speed before the lock engages.
                    float outsideCapture = Math.max(0.0f, distance - Math.max(captureRadius[i], lockRadius[i]));
                    float boost = Math.min(MANUAL_CLOSE_SPEED, speedLimit + outsideCapture * MANUAL_CLOSE_SLOWDOWN);
                    speedLimit = Math.max(speedLimit, boost);
                }
                float closingSpeed = Math.min(speedLimit, (distance - lockRadius[i]) * invDt);
                desiredX = -nx * closingSpeed;
                desiredY = -ny * closingSpeed;
                desiredZ = -nz * closingSpeed;
                // Attraction is radial while the latch is still travelling.
                float radialVelocity = rvx * nx + rvy * ny + rvz * nz;
                rvx = nx * radialVelocity;
                rvy = ny * radialVelocity;
                rvz = nz * radialVelocity;
            } else {
                state[i] = ATTACHED;
                manualClose[i] = false;
                float correctionSpeed = distance > lockRadius[i]
                        ? Math.min(latchSpeed[i], (distance - lockRadius[i]) * invDt)
                        : 0.0f;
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
        for (int index : indices) state[index] = BROKEN;
    }

    public void reset() {
        for (int i = 0; i < count; i++) state[i] = LATCHING;
        Arrays.fill(manualClose, false);
        Arrays.fill(attachedNodeMask, false);
        openForceRemaining.clear();
        closeForceRemaining.clear();
    }

    public void clear() {
        count = 0;
        Arrays.fill(attachedNodeMask, false);
        breakGroupToCouplers.clear();
        latchGroups.clear();
        groupForceConfig.clear();
        openForceRemaining.clear();
        closeForceRemaining.clear();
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
