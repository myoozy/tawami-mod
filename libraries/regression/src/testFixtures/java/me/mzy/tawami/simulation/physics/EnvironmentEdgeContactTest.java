package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

public class EnvironmentEdgeContactTest {
    private static final float DT = 0.0005f;

    /** Creates a vehicle with a single triangle whose leading edge is (0 -> 1). */
    private static SoftBodyVehicle singleTriangle(
            float ax, float ay, float az,
            float bx, float by, float bz,
            float cx, float cy, float cz) {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        NodeContainer n = v.nodes;
        TriangleContainer t = v.triangles;
        n.count = 3;
        t.count = 1;
        t.node1[0] = 0;
        t.node2[0] = 1;
        t.node3[0] = 2;
        t.collision[0] = true;
        t.partId[0] = -1;

        float[] xs = {ax, bx, cx};
        float[] ys = {ay, by, cz == az ? ay + 0.5f : cy};
        float[] zs = {az, bz, cz};
        // Respect caller's exact cy.
        ys[2] = cy;
        for (int i = 0; i < 3; i++) {
            n.baseX[i] = n.prevPosX[i] = n.posX[i] = xs[i];
            n.baseY[i] = n.prevPosY[i] = n.posY[i] = ys[i];
            n.baseZ[i] = n.prevPosZ[i] = n.posZ[i] = zs[i];
            n.mass[i] = 1.0f;
            n.collision[i] = true;
            n.friction[i] = 0.5f;
            n.slidingFriction[i] = 0.5f;
        }
        v.collisionChunks.rebuild();
        return v;
    }

    @Test
    void fencePostStopsMiddleOfEdgeWhenEndpointsMiss() {
        // Fence post at cell (0, 0, 0): [0.375, 0, 0.375] to [0.625, 1, 0.625].
        VoxelSnapshot snapshot = new VoxelSnapshot();
        snapshot.cacheBlock(VoxelSnapshot.asLong(0, 0, 0), VoxelSnapshot.TYPE_COMPLEX,
                new float[]{0.375f, 0.0f, 0.375f, 0.625f, 1.0f, 0.625f});

        // Horizontal bumper edge from x=0.0 to x=1.0 (endpoints well outside the fence post).
        SoftBodyVehicle v = singleTriangle(
                0.0f, 0.5f, 0.36f,
                1.0f, 0.5f, 0.36f,
                0.5f, 0.5f, -0.3f);
        CollisionPipeline pipeline = new CollisionPipeline(snapshot, new SoftBodyCollisionManager());

        // Move forward (+Z) at 20 m/s so the middle of edge 0-1 enters the fence post.
        for (int i = 0; i < 3; i++) {
            v.nodes.velZ[i] = 20.0f;
        }
        for (int step = 0; step < 5; step++) {
            for (int i = 0; i < 3; i++) {
                v.nodes.prevPosZ[i] = v.nodes.posZ[i];
                v.nodes.posZ[i] += v.nodes.velZ[i] * DT;
            }
            pipeline.solveEnvironmentCollisions(v, DT);
        }

        // Edge midpoint must stay on the entry side (z <= 0.375 + epsilon) and forward velocity stopped.
        float midZ = 0.5f * (v.nodes.posZ[0] + v.nodes.posZ[1]);
        assertTrue(midZ <= 0.376f, "Fence post should block edge midpoint, got z=" + midZ);
        assertTrue(v.nodes.velZ[0] <= 1e-4f && v.nodes.velZ[1] <= 1e-4f,
                "Forward velocity should be stopped by fence post");
    }

    @Test
    void diagonalEdgeDeflectsAlongNonAxisAlignedCornerNormal() {
        // Standalone 1x1 pillar at (0, 0, 0); all horizontal neighbors are air.
        VoxelSnapshot snapshot = new VoxelSnapshot();
        snapshot.cacheBlock(VoxelSnapshot.asLong(0, 0, 0), VoxelSnapshot.TYPE_FULL, null);

        // Diagonal edge at 45 degrees approaching the (-X, -Z) corner (0, y, 0) from outside.
        // Endpoints (-0.4, 0.5, 0.4) and (0.4, 0.5, -0.4) pass outside the pillar; midpoint clips (0,0).
        SoftBodyVehicle v = singleTriangle(
                -0.4f, 0.5f, 0.38f,
                0.38f, 0.5f, -0.4f,
                -0.5f, 0.5f, -0.5f);
        CollisionPipeline pipeline = new CollisionPipeline(snapshot, new SoftBodyCollisionManager());

        // Move in (+X, +Z) toward the corner so the edge clips into [0,1]x[0,1] by ~1.4 cm.
        for (int i = 0; i < 3; i++) {
            v.nodes.posX[i] += 0.02f;
            v.nodes.posZ[i] += 0.02f;
            v.nodes.velX[i] = 10.0f;
            v.nodes.velZ[i] = 10.0f;
        }
        double keBefore = kineticEnergy(v);
        pipeline.solveEnvironmentCollisions(v, DT);
        double keAfter = kineticEnergy(v);

        // Push should be diagonal (-X and -Z), not purely X or purely Z.
        float dx = v.nodes.posX[0] - (-0.38f);
        float dz = v.nodes.posZ[0] - 0.40f;
        assertTrue(dx < -0.005f && dz < -0.005f,
                "Expected diagonal corner deflection, got dx=" + dx + " dz=" + dz);
        assertTrue(keAfter <= keBefore + 1e-6,
                "Kinetic energy must not increase: before=" + keBefore + " after=" + keAfter);
    }

    @Test
    void thinTrapdoorBlocksEdgeWithoutWrongSideEjection() {
        // Closed vertical trapdoor on the -Z face of cell (0, 0, 0): thickness 0.1875 (3/16 block).
        VoxelSnapshot snapshot = new VoxelSnapshot();
        snapshot.cacheBlock(VoxelSnapshot.asLong(0, 0, 0), VoxelSnapshot.TYPE_COMPLEX,
                new float[]{0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.1875f});

        // Horizontal edge crossing the trapdoor from z = -0.005 (outside) to z = +0.02 (inside).
        SoftBodyVehicle v = singleTriangle(
                -0.2f, 0.5f, -0.005f,
                1.2f, 0.5f, -0.005f,
                0.5f, 0.5f, -0.5f);
        CollisionPipeline pipeline = new CollisionPipeline(snapshot, new SoftBodyCollisionManager());

        for (int i = 0; i < 3; i++) {
            v.nodes.posZ[i] += 0.025f;
            v.nodes.velZ[i] = 50.0f;
        }
        pipeline.solveEnvironmentCollisions(v, DT);

        // Must be pushed back to z <= 0.0 (entry side), never forward past 0.1875.
        assertTrue(v.nodes.posZ[0] <= 1e-4f && v.nodes.posZ[1] <= 1e-4f,
                "Trapdoor should push edge back to entry side, got z=" + v.nodes.posZ[0]);
    }

    @Test
    void flatRoadSeamsNeverSnagSlidingEdgeHorizontally() {
        // Flat road of full blocks at y = -1 across x = -1..2, z = -1..1.
        VoxelSnapshot snapshot = new VoxelSnapshot();
        for (int x = -1; x <= 2; x++) {
            for (int z = -1; z <= 1; z++) {
                snapshot.cacheBlock(VoxelSnapshot.asLong(x, -1, z), VoxelSnapshot.TYPE_FULL, null);
            }
        }

        // Edge skimming slightly below y = 0 across the seam at x = 0 and x = 1.
        SoftBodyVehicle v = singleTriangle(
                -0.2f, 0.002f, 0.5f,
                1.2f, 0.002f, 0.5f,
                0.5f, 0.5f, 0.5f);
        v.nodes.slidingFriction[0] = v.nodes.slidingFriction[1] = 0.0f;
        CollisionPipeline pipeline = new CollisionPipeline(snapshot, new SoftBodyCollisionManager());

        // Move slightly down into the road while sliding fast along +X.
        for (int i = 0; i < 3; i++) {
            v.nodes.posY[i] -= 0.005f;
            v.nodes.velX[i] = 20.0f;
            v.nodes.velY[i] = -2.0f;
        }
        pipeline.solveEnvironmentCollisions(v, DT);

        // Must be pushed strictly upward (+Y), with no horizontal seam snag slowing velX.
        assertTrue(v.nodes.posY[0] >= -1e-4f && v.nodes.posY[1] >= -1e-4f,
                "Edge should be pushed up to road surface y=0");
        assertEquals(20.0f, v.nodes.velX[0], 1e-3f, "Flat road seam must not snag horizontal velocity");
        assertEquals(20.0f, v.nodes.velX[1], 1e-3f, "Flat road seam must not snag horizontal velocity");
    }

    @Test
    void deeplyBuriedEdgeStaysCastInCementWithoutExplosion() {
        // Block suddenly spawned right around the middle of an edge (both endpoints outside).
        VoxelSnapshot snapshot = new VoxelSnapshot();
        snapshot.cacheBlock(VoxelSnapshot.asLong(0, 0, 0), VoxelSnapshot.TYPE_FULL, null);

        SoftBodyVehicle v = singleTriangle(
                -0.3f, 0.5f, 0.5f,
                1.3f, 0.5f, 0.5f,
                0.5f, 1.5f, 0.5f);
        CollisionPipeline pipeline = new CollisionPipeline(snapshot, new SoftBodyCollisionManager());

        // prevPos is already deeply inside the newly appeared block (0.5 m from every face).
        pipeline.solveEnvironmentCollisions(v, DT);

        // Must remain untouched (no violent ejection).
        assertEquals(-0.3f, v.nodes.posX[0], 1e-6f);
        assertEquals(0.5f, v.nodes.posY[0], 1e-6f);
        assertEquals(0.5f, v.nodes.posZ[0], 1e-6f);
        assertEquals(0.0f, v.nodes.velX[0], 1e-6f);
        assertEquals(0.0f, v.nodes.velY[0], 1e-6f);
        assertEquals(0.0f, v.nodes.velZ[0], 1e-6f);
    }

    private static double kineticEnergy(SoftBodyVehicle v) {
        double ke = 0.0;
        NodeContainer n = v.nodes;
        for (int i = 0; i < n.count; i++) {
            double v2 = n.velX[i] * n.velX[i] + n.velY[i] * n.velY[i] + n.velZ[i] * n.velZ[i];
            ke += 0.5 * n.mass[i] * v2;
        }
        return ke;
    }
}
