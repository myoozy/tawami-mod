// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.Arrays;

/** Body side of the wheel torque Jacobian for a coupled driveline. */
public final class DriveReactionResponse {
    private final int channels;
    private final int[] ids;
    private final double[] basis;
    private int size;
    private double[] row;

    public DriveReactionResponse(int wheels, int channels) {
        this(wheels, 0, channels);
    }

    public DriveReactionResponse(int wheels, int mounts, int channels) {
        this.channels = channels;
        ids = new int[3 * (wheels + mounts)];
        basis = new double[ids.length * channels * 3];
    }

    public void reset() {
        size = 0;
    }

    public void include(WheelContainer wheels, int wheel, double[] wheelRow) {
        row = wheelRow;
        wheels.driveReaction(wheel, 1, this);
    }

    public void includeMoment(NodeContainer nodes, int[] support, float x, float y, float z, double[] coefficients) {
        row = coefficients;
        TorqueReactionSolver.distribute(nodes, support, 0, 3, x, y, z, this);
    }

    // Sum contributions before forming the Gram matrix. Two wheels can share
    // a mount, so opposing torques may cancel on some or all of its nodes.
    void add(int node, double x, double y, double z) {
        int index = 0;
        while (index < size && ids[index] != node) index++;
        int p = index * channels * 3;
        if (index == size) {
            ids[size++] = node;
            Arrays.fill(basis, p, p + channels * 3, 0);
        }
        for (int i = 0; i < channels; i++) {
            basis[p++] += row[i] * x;
            basis[p++] += row[i] * y;
            basis[p++] += row[i] * z;
        }
    }

    /** Add J v_free and J M^-1 J^T without applying any forces during prediction. */
    public void accumulate(NodeContainer nodes, double dt, double[] slip, double[] response) {
        for (int n = 0; n < size; n++) {
            int id = ids[n];
            double inv = 1.0 / nodes.mass[id];
            double vx = nodes.velX[id] + dt * inv * nodes.forceX[id];
            double vy = nodes.velY[id] + dt * inv * nodes.forceY[id];
            double vz = nodes.velZ[id] + dt * inv * nodes.forceZ[id];
            int start = n * channels * 3;
            for (int i = 0, p = start; i < channels; i++, p += 3) {
                double x = basis[p], y = basis[p + 1], z = basis[p + 2];
                slip[i] += x * vx + y * vy + z * vz;
                for (int j = 0, q = start; j < channels; j++, q += 3) {
                    response[i * channels + j] += inv * (x * basis[q] + y * basis[q + 1] + z * basis[q + 2]);
                }
            }
        }
    }
}
