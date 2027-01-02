package me.mzy.tawami.simulation.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;

class TireBlockFrictionTest {
    private static final float DT = 0.0005f;

    @Test
    void treadDoesNotReduceGripOnBlocks() {
        VoxelSnapshot terrain = new VoxelSnapshot();
        terrain.cacheBlock(VoxelSnapshot.asLong(0, -1, 0), VoxelSnapshot.TYPE_FULL, null);
        CollisionPipeline pipeline = new CollisionPipeline(terrain, new SoftBodyCollisionManager());

        assertEquals(0.0f, speedAfterContact(pipeline, 0.0f, 0.09f));

        float slidingSpeed = speedAfterContact(pipeline, 1.0f, 1.0f);
        assertTrue(slidingSpeed > 0.0f && slidingSpeed < 1.0f);
        assertEquals(slidingSpeed, speedAfterContact(pipeline, 0.0f, 1.0f));
        assertEquals(slidingSpeed, speedAfterContact(pipeline, 0.7f, 1.0f));
    }

    @Test
    void sandIsSlipperyForStreetTiresButGrippyForOffroadTires() {
        VoxelSnapshot sand = new VoxelSnapshot();
        sand.cacheBlock(VoxelSnapshot.asLong(0, -1, 0), VoxelSnapshot.TYPE_FULL, null, GroundSurface.SAND);
        CollisionPipeline sandPipeline = new CollisionPipeline(sand, new SoftBodyCollisionManager());

        VoxelSnapshot pavement = new VoxelSnapshot();
        pavement.cacheBlock(VoxelSnapshot.asLong(0, -1, 0), VoxelSnapshot.TYPE_FULL, null, GroundSurface.DEFAULT);
        CollisionPipeline pavementPipeline = new CollisionPipeline(pavement, new SoftBodyCollisionManager());

        float streetOnPavement = speedAfterContact(pavementPipeline, 0.3f, 1.0f);
        float streetOnSand = speedAfterContact(sandPipeline, 0.3f, 1.0f);
        float offroadOnSand = speedAfterContact(sandPipeline, 1.0f, 1.0f);

        // Higher remaining speed = less friction braking = more slippery.
        assertTrue(streetOnSand > streetOnPavement, "Street tire should be more slippery on sand than pavement");
        assertTrue(offroadOnSand < streetOnSand, "Off-road tire should grip significantly better on sand than street tire");
        assertTrue(offroadOnSand > streetOnPavement, "Off-road tire on sand should still have slightly less grip than pavement");
    }

    @Test
    void iceIsSlipperyForAllTiresAndBodyNodes() {
        VoxelSnapshot ice = new VoxelSnapshot();
        ice.cacheBlock(VoxelSnapshot.asLong(0, -1, 0), VoxelSnapshot.TYPE_FULL, null, GroundSurface.ICE);
        CollisionPipeline icePipeline = new CollisionPipeline(ice, new SoftBodyCollisionManager());

        VoxelSnapshot pavement = new VoxelSnapshot();
        pavement.cacheBlock(VoxelSnapshot.asLong(0, -1, 0), VoxelSnapshot.TYPE_FULL, null, GroundSurface.DEFAULT);
        CollisionPipeline pavementPipeline = new CollisionPipeline(pavement, new SoftBodyCollisionManager());

        float streetOnIce = speedAfterContact(icePipeline, 0.3f, 1.0f);
        float offroadOnIce = speedAfterContact(icePipeline, 1.0f, 1.0f);
        float streetOnPavement = speedAfterContact(pavementPipeline, 0.3f, 1.0f);

        assertTrue(streetOnIce > streetOnPavement);
        assertTrue(offroadOnIce > streetOnPavement);
        // Body node (non-tire) also uses block surface friction.
        assertTrue(bodySpeedAfterContact(icePipeline, 1.0f) > bodySpeedAfterContact(pavementPipeline, 1.0f));
    }

    @Test
    void complexBlockPreservesSurfaceId() {
        VoxelSnapshot terrain = new VoxelSnapshot();
        float[] slab = new float[] { 0.0f, 0.0f, 0.0f, 1.0f, 0.5f, 1.0f };
        terrain.cacheBlock(VoxelSnapshot.asLong(0, 0, 0), VoxelSnapshot.TYPE_COMPLEX, slab, GroundSurface.SNOW);
        assertEquals(GroundSurface.SNOW, terrain.surfaceAt(0.5, 0.25, 0.5));
        assertEquals(VoxelSnapshot.SURFACE_NONE, terrain.surfaceAt(0.5, 0.75, 0.5));
    }

    private static float bodySpeedAfterContact(CollisionPipeline pipeline, float speed) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("body-test");
        NodeContainer nodes = vehicle.nodes;
        int node = nodes.addNode(new PhysicsSpecs.NodeSpec(
                "chassis", 0.25f, 0.000025f, 0.25f, 1.0f, 1.0f, 0.8f, 0, true, false, List.of()));
        nodes.prevPosX[node] = nodes.posX[node];
        nodes.prevPosY[node] = nodes.posY[node];
        nodes.prevPosZ[node] = nodes.posZ[node];
        nodes.posX[node] += speed * DT;
        nodes.posY[node] -= 0.1f * DT;
        nodes.velX[node] = speed;
        nodes.velY[node] = -0.1f;

        pipeline.solveEnvironmentCollisions(vehicle, DT);
        return nodes.velX[node];
    }

    private static float speedAfterContact(CollisionPipeline pipeline, float tread, float speed) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("test");
        NodeContainer nodes = vehicle.nodes;
        int node = nodes.addNode(new PhysicsSpecs.NodeSpec(
                "tire", 0.25f, 0.000025f, 0.25f, 1.0f, 1.0f, 0.8f, 0, true, false, List.of()));
        nodes.bindToTire(node, 0);
        nodes.prevPosX[node] = nodes.posX[node];
        nodes.prevPosY[node] = nodes.posY[node];
        nodes.prevPosZ[node] = nodes.posZ[node];
        nodes.posX[node] += speed * DT;
        nodes.posY[node] -= 0.1f * DT;
        nodes.velX[node] = speed;
        nodes.velY[node] = -0.1f;

        WheelContainer wheels = vehicle.wheels;
        wheels.count = 1;
        wheels.frictionCoef[0] = 1.0f;
        wheels.slidingFrictionCoef[0] = 0.8f;
        wheels.noLoadCoef[0] = 1.0f;
        wheels.fullLoadCoef[0] = 1.0f;
        wheels.stribeckVelMult[0] = 1.0f;
        wheels.stribeckExponent[0] = 1.75f;
        wheels.treadCoef[0] = tread;

        pipeline.solveEnvironmentCollisions(vehicle, DT);
        return nodes.velX[node];
    }
}
