// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

class DriveReactionResponseTest {
    @Test
    void sharedMountCancelsDifferentialTorqueAndRespondsToCommonTorque() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("test_rig");
        NodeContainer nodes = vehicle.nodes;
        nodes.count = 5;
        for (int i = 0; i < nodes.count; i++) nodes.mass[i] = 1;
        nodes.posX[0] = -1;
        nodes.posX[1] = 1;
        nodes.posY[2] = 1;
        nodes.posZ[4] = 1;
        WheelContainer wheels = vehicle.wheels;
        wheels.count = 2;
        for (int i = 0; i < 2; i++) {
            wheels.node1[i] = 3;
            wheels.node2[i] = 4;
            wheels.wheelDir[i] = 1;
            wheels.setReactionNodes(i, 0, 1, 2);
        }
        // Free motion is a +2 rad/s rotation about Z after the force update.
        nodes.velY[0] = -2;
        nodes.velY[1] = 2;
        nodes.forceX[2] = -20;
        DriveReactionResponse body = new DriveReactionResponse(2, 2);
        body.include(wheels, 0, new double[]{0.5, 1});
        body.include(wheels, 1, new double[]{0.5, -1});
        double[] slip = new double[2], response = new double[4];
        body.accumulate(nodes, 0.1, slip, response);
        assertArrayEquals(new double[]{-2, 0}, slip, 1e-6);
        // Moment of inertia about the centroid is 8/3.
        assertArrayEquals(new double[]{0.375, 0, 0, 0}, response, 1e-6);
        assertEquals(-20, nodes.forceX[2]);
        body.reset();
        body.include(wheels, 0, new double[]{1, 1});
        body.accumulate(nodes, 0.1, slip, response);
        assertArrayEquals(new double[]{0.75, 0.375, 0.375, 0.375}, response, 1e-6);
    }
}
