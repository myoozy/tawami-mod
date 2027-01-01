package me.mzy.tawami.simulation.physics;

import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

public class EdgeContactTest {
    private static final float DT = 0.0005f;
    private final SoftBodyVehicle x = new SoftBodyVehicle(null), y = new SoftBodyVehicle(null);
    private final List<SoftBodyVehicle> pair = List.of(x, y);
    private final SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
    private final CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager);
    private final CandidateTaskRunner runner = new CandidateTaskRunner();

    // Two arrays of opposing triangular fins. Only the interiors of the leading edges meet.
    private void setup(int size, double angle, float gap) {
        for (SoftBodyVehicle v : pair) {
            boolean second = v == y;
            float dx = second ? (float) Math.cos(angle) : 1;
            float dy = second ? (float) Math.sin(angle) : 0;
            NodeContainer n = v.nodes;
            TriangleContainer t = v.triangles;
            n.count = 3 * size;
            t.count = size;
            for (int i = 0; i < size; i++) {
                t.node1[i] = 3 * i;
                t.node2[i] = 3 * i + 1;
                t.node3[i] = 3 * i + 2;
                t.collision[i] = true;
                t.partId[i] = -1;
                for (int j = 0; j < 3; j++) {
                    int k = i * 3 + j;
                    float l = j == 2 ? 0 : j - 0.5f;
                    n.baseX[k] = n.prevPosX[k] = n.posX[k] = 1.2f * (i % 6) + l * dx;
                    n.baseY[k] = n.prevPosY[k] = n.posY[k] = 1.2f * (i / 6) + l * dy;
                    n.baseZ[k] = n.prevPosZ[k] = n.posZ[k] = (second ? -1 : 1)
                            * (gap / 2 + (j == 2 ? 0.6f : 0));
                    n.mass[k] = 1;
                    n.collision[k] = true;
                }
            }
            v.collisionChunks.rebuild();
        }
    }

    private void rebuild() {
        for (SoftBodyVehicle v : pair) v.collisionChunks.refit(10 * DT);
        manager.clearContacts();
        runner.generateAndAppend(pipeline, manager, pair, false, false);
    }

    private float crossing(double degrees, float depth) {
        setup(1, Math.toRadians(degrees), 0.004f);
        for (SoftBodyVehicle v : pair) {
            for (int i = 0; i < 3; i++) {
                float move = (v == x ? -1 : 1) * (depth + 0.004f) / 2;
                v.nodes.posZ[i] += move;
                v.nodes.velZ[i] = move / DT;
            }
        }
        rebuild();
        pipeline.solveSoftBodyContacts(pair, DT);
        return (x.nodes.posZ[0] + x.nodes.posZ[1] - y.nodes.posZ[0] - y.nodes.posZ[1]) / 2;
    }

    // Free motion of the two leading edges, including approach before the first crossing.
    private float approach(double degrees, float speed, int phase) {
        setup(1, Math.toRadians(degrees), 0.06f + (phase + 0.5f) * speed * DT / 10);
        for (SoftBodyVehicle v : pair) {
            Arrays.fill(v.nodes.velZ, 0, 3, (v == x ? -1 : 1) * speed / 2);
        }
        float minGap = Float.POSITIVE_INFINITY;
        for (int step = 0; step < 10; step++) {
            for (SoftBodyVehicle v : pair) {
                for (int i = 0; i < 3; i++) {
                    v.nodes.prevPosZ[i] = v.nodes.posZ[i];
                    v.nodes.posZ[i] += v.nodes.velZ[i] * DT;
                }
            }
            if (step == 0) rebuild();
            pipeline.solveSoftBodyContacts(pair, DT);
            float gap = (x.nodes.posZ[0] + x.nodes.posZ[1] - y.nodes.posZ[0] - y.nodes.posZ[1]) / 2;
            minGap = Math.min(minGap, gap);
        }
        return minGap;
    }

    @Test void predictiveBoundsCatchApproachBetweenRebuilds() {
        assertTrue(approach(70, 20, 3) > 0);
    }

    @Test void interiorCrossingAndMomentum() {
        assertEquals(CollisionPipeline.SOFT_CONTACT_THICKNESS, crossing(53, 0.006f), 1e-6);
        assertEquals(1, manager.edges.resolved);
        assertEquals(0, x.nodes.velZ[0] + y.nodes.velZ[0], 1e-5);
        assertEquals(0, x.nodes.velZ[0], 1e-5);
    }

    @Test void noSelfOrSeparatedPairs() {
        setup(1, 1, 4);
        rebuild();
        assertEquals(0, manager.edges.count);
        manager.edges.generate(List.of(x));
        assertEquals(0, manager.edges.count);
    }

    @Test void duplicateFacesAndBrokenOwner() {
        setup(1, 1, 0.01f);
        rebuild();
        int unique = manager.edges.count;
        assertTrue(unique > 0);
        TriangleContainer t = x.triangles;
        t.count = 2;
        t.collision[1] = true;
        t.node1[1] = 1;
        t.node2[1] = 0;
        t.node3[1] = 2;
        t.partId[1] = -1;
        rebuild();
        assertEquals(unique, manager.edges.count);
        t.broken[0] = true;
        rebuild();
        assertEquals(unique, manager.edges.count);
        t.broken[1] = true;
        assertEquals(0, manager.edges.solve());
        rebuild();
        assertEquals(0, manager.edges.count);
    }

    @Test void diagonalBoxesRejectEmptyCornersButKeepSweptApproach() {
        setup(1, 0, 0);
        for (var v : pair) {
            var n = v.nodes;
            for (int i = 0; i < 3; i++) {
                n.posY[i] = n.prevPosY[i] = n.posX[i] + (v == x ? 0 : 0.1f);
            }
        }
        rebuild();
        assertTrue(x.collisionChunks.surfaceOverlap(y.collisionChunks));
        assertEquals(0, manager.edges.count);
        Arrays.fill(y.nodes.velY, 0, 3, -20f);
        rebuild();
        assertTrue(manager.edges.count > 0);
        Arrays.fill(y.nodes.velY, 0, 3, 0);
        for (int i = 0; i < 3; i++) y.nodes.prevPosY[i] -= 0.1f;
        rebuild();
        assertTrue(manager.edges.count > 0);
    }

    @Test void nearThicknessContactSurvivesDiagonalProjectionInEveryPlane() {
        setup(1, 0, 0);
        float shift = CollisionPipeline.SOFT_CONTACT_THICKNESS * 0.707f;
        for (int plane = 0; plane < 3; plane++) {
            for (int sign : new int[]{-1, 1}) {
                for (var v : pair) {
                    var n = v.nodes;
                    float[][] pos = {n.posX, n.posY, n.posZ};
                    float[][] prev = {n.prevPosX, n.prevPosY, n.prevPosZ};
                    for (int i = 0; i < 3; i++) {
                        float l = i == 2 ? 0 : i - 0.5f;
                        int j = (plane + 1) % 3, k = (plane + 2) % 3;
                        pos[plane][i] = prev[plane][i] = l + (v == x ? 0 : shift);
                        pos[j][i] = prev[j][i] = sign * (l - (v == x ? 0 : shift));
                        pos[k][i] = prev[k][i] = i == 2 ? 1 : 0;
                    }
                }
                rebuild();
                assertTrue(manager.edges.count > 0);
            }
        }
    }

    @Test void targetSweepIsFilteredPerQueryNotPerRefit() {
        setup(36, 1.1, 0.01f);
        y.collisionChunks.refit(0);
        var probe = new EdgeContactTest();
        probe.setup(1, 0, 0.01f);
        for (double offset : new double[]{0, 6, 0}) {
            probe.x.entityX = offset;
            probe.x.collisionChunks.refit(0);
            manager.edges.clear();
            probe.x.collisionChunks.appendEdges(y.collisionChunks, manager.edges);
            assertTrue(manager.edges.count > 0);
        }
    }

    @Test void parallelAndDegenerate() {
        setup(1, 0, 0.01f);
        x.nodes.posX[1] = x.nodes.posX[0];
        rebuild();
        assertEquals(0, manager.edges.solve());
    }

    // Offset, coplanar grids force shared-edge ownership and a dense point-face workload.
    private void panels(float gap) {
        for (SoftBodyVehicle v : pair) {
            NodeContainer n = v.nodes;
            TriangleContainer t = v.triangles;
            n.count = 81;
            t.count = 0;
            for (int i = 0; i < 81; i++) {
                n.baseX[i] = n.prevPosX[i] = n.posX[i] = (i % 9) * 0.2f + (v == x ? 0 : 0.065f);
                n.baseY[i] = n.prevPosY[i] = n.posY[i] = (i / 9) * 0.2f + (v == x ? 0 : 0.095f);
                n.baseZ[i] = n.prevPosZ[i] = n.posZ[i] = v == x ? gap : 0;
                n.mass[i] = 1;
                n.collision[i] = true;
                if (i % 9 == 8 || i >= 72) continue;
                for (int j = 0; j < 2; j++) {
                    int f = t.count++;
                    t.node1[f] = i;
                    t.node2[f] = i + (j == 0 ? 1 : 9);
                    t.node3[f] = i + 10;
                    t.partId[f] = -1;
                    t.collision[f] = true;
                }
            }
            v.collisionChunks.rebuild();
        }
    }

    private long window() {
        long start = System.nanoTime();
        for (int step = 0; step < 100; step++) {
            for (SoftBodyVehicle v : pair) {
                NodeContainer n = v.nodes;
                System.arraycopy(n.baseX, 0, n.posX, 0, n.count);
                System.arraycopy(n.baseY, 0, n.posY, 0, n.count);
                System.arraycopy(n.baseZ, 0, n.posZ, 0, n.count);
            }
            if (step % 10 == 0) rebuild();
            pipeline.solveSoftBodyContacts(pair, DT);
        }
        return System.nanoTime() - start;
    }

    public static void main(String[] args) {
        EdgeContactTest rig = new EdgeContactTest();
        if (args[0].equals("audit")) {
            for (float speed : new float[]{20, 60, 120}) {
                int crossed = 0;
                for (int deg = 10; deg <= 170; deg += 5) {
                    for (int phase = 0; phase < 10; phase++) {
                        if (rig.approach(deg, speed, phase) < 0) crossed++;
                    }
                }
                System.out.printf("speed %.0f crossed %d/330%n", speed, crossed);
            }
            for (float depth : new float[]{0.002f, 0.006f, 0.018f, 0.035f}) {
                int crossed = 0;
                double sum = 0;
                for (int deg = 10; deg <= 170; deg += 5) {
                    float gap = rig.crossing(deg, depth);
                    if (gap < 0) crossed++;
                    sum += Math.max(0, -gap);
                }
                System.out.printf("depth %.3f crossed %d/33 mean_mm %.3f%n", depth, crossed, sum * 1000 / 33);
            }
            return;
        }
        for (float gap : new float[]{2, 0.04f, 0.012f, 0.016f}) {
            if (gap == 0.016f) rig.panels(gap);
            else rig.setup(36, 1.1, gap);
            long cold = rig.window();
            for (int i = 0; i < 120; i++) rig.window();
            long[] times = new long[300];
            for (int i = 0; i < times.length; i++) times[i] = rig.window();
            Arrays.sort(times);
            System.out.printf("gap %.3f point %d edge %d hit %d drop %d first %.3f p50 %.3f p95 %.3f p99 %.3f%n",
                    gap, rig.manager.contactCount.get(), rig.manager.edges.count, rig.manager.edges.resolved,
                    rig.manager.edges.dropped, cold / 1e6, times[149] / 1e6, times[284] / 1e6, times[296] / 1e6);
        }
    }
}
