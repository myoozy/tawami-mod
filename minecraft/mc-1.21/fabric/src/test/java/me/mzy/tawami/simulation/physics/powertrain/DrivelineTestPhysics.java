// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;

/** Independent measurements for the synthetic LSD and split rigs with X-axis hubs. */
final class DrivelineTestPhysics {
    private DrivelineTestPhysics() {}

    // Three 3 kg supports at (0,0), (1,0), (0,1) relative to the first node.
    // The centroidal XY inertia block is [[2,1],[1,2]], so (I^-1)xx = 2/3.
    static final double MOUNT_INVERSE_INERTIA = 2.0 / 3.0;

    static double localSpeed(SoftBodyVehicle vehicle, int wheel) {
        int first = vehicle.wheels.torqueCouplingNode[wheel];
        int upper = vehicle.wheels.torqueArm2Node[wheel];
        // The supports are one metre apart along Y, so delta Vz measures omega X.
        double mountSpeed = vehicle.nodes.velZ[upper] - vehicle.nodes.velZ[first];
        return vehicle.wheels.getAngularVelocity(wheel) - mountSpeed;
    }

    static double kineticEnergy(SoftBodyVehicle vehicle) {
        var nodes = vehicle.nodes;
        double energy = 0;
        for (int i = 0; i < nodes.count; i++) {
            double x = nodes.velX[i], y = nodes.velY[i], z = nodes.velZ[i];
            energy += 0.5 * nodes.mass[i] * (x * x + y * y + z * z);
        }
        return energy;
    }
}
