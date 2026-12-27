package me.mzy.tawami.simulation.physics;

import java.util.Arrays;

/**
 * Opt-in buffered solver experiment. Global offsets are assigned at the last
 * broad-phase rebuild and remain stable until its candidate list is replaced.
 */
final class ContactVelocityLimiter implements CollisionPipeline.BufferedVelocityHook {
    private static final int CAPACITY = SoftBodyCollisionManager.MAX_GLOBAL_NODES;
    private final int[] parent = new int[CAPACITY];
    private final int[] touched = new int[CAPACITY];
    private final SoftBodyVehicle[] owners = new SoftBodyVehicle[CAPACITY];
    private final double[] linear = new double[CAPACITY];
    private final double[] quadratic = new double[CAPACITY];
    private final float[] scale = new float[CAPACITY];
    private int size;
    long adjustedGroups;

    ContactVelocityLimiter() {
        Arrays.fill(parent, -1);
    }

    private int root(int i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    }

    private int register(SoftBodyVehicle vehicle, int node) {
        int i = vehicle.globalNodeOffset + node;
        if (parent[i] == -1) {
            parent[i] = i;
            owners[i] = vehicle;
            touched[size++] = i;
            linear[i] = quadratic[i] = 0;
        } else if (owners[i] != vehicle) {
            throw new IllegalStateException("Overlapping vehicle node ranges");
        }
        return root(i);
    }

    @Override public void adjust(SoftBodyCollisionManager contacts, SoftContactResults results, int count) {
        for (int j = 0; j < size; j++) parent[touched[j]] = -1;
        size = 0;
        try {
            for (int id = 0; id < count; id++) {
                if (results.result[id] != 2) continue;
                int p = register(contacts.contactNodeVeh[id], contacts.contactNodeId[id]);
                SoftBodyVehicle v = contacts.contactTriVeh[id];
                parent[register(v, contacts.contactTriA[id])] = p;
                parent[register(v, contacts.contactTriB[id])] = p;
                parent[register(v, contacts.contactTriC[id])] = p;
            }
            // K(s) - K(0) = A*s + B*s*s for a shared scale on all impulses in the group.
            for (int j = 0; j < size; j++) {
                int i = touched[j];
                int r = root(i);
                parent[i] = r;
                NodeContainer n = owners[i].nodes;
                int k = i - owners[i].globalNodeOffset;
                double x = n.collisionDeltaVelX[k], y = n.collisionDeltaVelY[k], z = n.collisionDeltaVelZ[k];
                linear[r] += n.mass[k] * (n.velX[k]*x + n.velY[k]*y + n.velZ[k]*z);
                quadratic[r] += .5 * n.mass[k] * (x*x + y*y + z*z);
            }
            boolean changed = false;
            for (int j = 0; j < size; j++) {
                int r = touched[j];
                if (parent[r] != r) continue;
                double b = quadratic[r];
                scale[r] = b > 0 ? (float) Math.clamp(-.5 * linear[r] / b, 0, 1) : 1;
                if (scale[r] < 1) {
                    adjustedGroups++;
                    changed = true;
                }
            }
            if (!changed) return;
            for (int j = 0; j < size; j++) {
                int i = touched[j];
                float s = scale[parent[i]];
                if (s == 1) continue;
                NodeContainer n = owners[i].nodes;
                int k = i - owners[i].globalNodeOffset;
                n.collisionDeltaVelX[k] *= s;
                n.collisionDeltaVelY[k] *= s;
                n.collisionDeltaVelZ[k] *= s;
            }
        } finally {
            for (int j = 0; j < size; j++) owners[touched[j]] = null;
        }
    }
}
