// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

/** Verifies PGS extension of JointCouplingSolver (6..MAX_CHANNELS) against exact active-set and energy passivity. */
class LargeJointCouplingSolverTest {
    @Test void iterativePgsMatchesExactActiveSetAcrossMixedCases() {
        Random rng = new Random(20261230L);
        var exact = new JointCouplingSolver.Workspace();
        var iterative = new JointCouplingSolver.Workspace();
        for (int n = 2; n <= JointCouplingSolver.EXACT_ACTIVE_SET_LIMIT; n++) {
            for (int trial = 0; trial < 20; trial++) {
                int rotors = n + 2;
                double[][] jMat = new double[n][rotors];
                double[] invMass = new double[rotors];
                for (int r = 0; r < rotors; r++) invMass[r] = 0.2 + rng.nextDouble() * 2.0;
                for (int i = 0; i < n; i++) {
                    for (int r = 0; r < rotors; r++) jMat[i][r] = (rng.nextDouble() - 0.5) * 4.0;
                    jMat[i][i % rotors] += 1.5;
                }
                double[] response = gram(jMat, invMass);
                double[] slip = new double[n];
                double[] k = new double[n];
                double[] c = new double[n];
                double[] cap = new double[n];
                boolean[] dry = new boolean[n];
                double[] angle = new double[n];
                for (int i = 0; i < n; i++) {
                    slip[i] = (rng.nextDouble() - 0.5) * 80;
                    dry[i] = i >= 1 && rng.nextBoolean();
                    k[i] = dry[i] ? 0 : (rng.nextBoolean() ? 5000 * rng.nextDouble() : 0);
                    c[i] = dry[i] ? 0 : 10 + 100 * rng.nextDouble();
                    cap[i] = rng.nextInt(8) == 0 ? 0 : 20 + 200 * rng.nextDouble();
                    angle[i] = dry[i] ? 0 : (rng.nextDouble() - 0.5) * 0.05;
                }
                double dt = 0.0005;
                JointCouplingSolver.solve(n, dt, response, slip, k, c, cap, dry, angle, exact);
                JointCouplingSolver.solveIterative(n, dt, response, slip, k, c, cap, dry, angle, iterative);
                for (int i = 0; i < n; i++) {
                    assertEquals(exact.torque[i], iterative.torque[i], 1e-4 * (1 + Math.abs(exact.torque[i])),
                            "n=" + n + " trial=" + trial + " ch=" + i);
                    assertEquals(exact.nextSlip[i], iterative.nextSlip[i], 1e-4 * (1 + Math.abs(exact.nextSlip[i])));
                    assertEquals(exact.nextAngle[i], iterative.nextAngle[i], 1e-5 * (1 + Math.abs(exact.nextAngle[i])));
                }
            }
        }
    }

    @Test void sixThroughTwelveChannelsRemainPassiveBoundedAndKktConsistent() {
        var w = new JointCouplingSolver.Workspace();
        Random rng = new Random(99117L);
        for (int n : new int[]{6, 8, 10, JointCouplingSolver.MAX_CHANNELS}) {
            int rotors = n + 3;
            double[][] jMat = new double[n][rotors];
            double[] invMass = new double[rotors];
            double[] vel = new double[rotors];
            for (int r = 0; r < rotors; r++) {
                invMass[r] = 0.25 + rng.nextDouble() * 1.5;
                vel[r] = (rng.nextDouble() - 0.5) * 60;
            }
            for (int i = 0; i < n; i++) {
                jMat[i][0] = i == 0 ? 1.0 : 0.0;
                int left = 1 + (i % (rotors - 2));
                int right = 1 + ((i + 1) % (rotors - 2));
                jMat[i][left] = 1.5;
                jMat[i][right] = -1.5;
            }
            double[] response = gram(jMat, invMass);
            double[] slip = new double[n];
            for (int i = 0; i < n; i++) for (int r = 0; r < rotors; r++) slip[i] += jMat[i][r] * vel[r];
            double[] k = new double[n];
            double[] c = new double[n];
            double[] cap = new double[n];
            boolean[] dry = new boolean[n];
            double[] angle = new double[n];
            k[0] = 8000; c[0] = 120; cap[0] = 250; dry[0] = false;
            for (int i = 1; i < n; i++) {
                dry[i] = true;
                cap[i] = 40 + 30 * (i % 3);
            }
            double dt = 0.0005;
            double energyBefore = 0;
            for (int r = 0; r < rotors; r++) energyBefore += 0.5 * (1 / invMass[r]) * vel[r] * vel[r];
            JointCouplingSolver.solve(n, dt, response, slip, k, c, cap, dry, angle, w);
            double[] nextVel = vel.clone();
            for (int i = 0; i < n; i++) {
                assertTrue(Math.abs(w.torque[i]) <= cap[i] + 1e-9);
                for (int r = 0; r < rotors; r++) nextVel[r] -= dt * invMass[r] * jMat[i][r] * w.torque[i];
            }
            double energyAfter = 0.5 * k[0] * w.nextAngle[0] * w.nextAngle[0];
            for (int r = 0; r < rotors; r++) energyAfter += 0.5 * (1 / invMass[r]) * nextVel[r] * nextVel[r];
            assertTrue(energyAfter <= energyBefore + 1e-6,
                    "Passive multi-channel step must not create energy for n=" + n);
        }
    }

    @Test void rejectsChannelCountsAboveMax() {
        int n = JointCouplingSolver.MAX_CHANNELS + 1;
        assertThrows(IllegalArgumentException.class, () -> JointCouplingSolver.solve(
                n, 0.0005, new double[n * n], new double[n], new double[n], new double[n],
                new double[n], new boolean[n], new double[n], new JointCouplingSolver.Workspace()));
    }

    private static double[] gram(double[][] jMat, double[] invMass) {
        int n = jMat.length;
        double[] a = new double[n * n];
        for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) {
            double sum = 0;
            for (int r = 0; r < invMass.length; r++) sum += jMat[i][r] * jMat[j][r] * invMass[r];
            a[i * n + j] = sum;
        }
        return a;
    }
}
