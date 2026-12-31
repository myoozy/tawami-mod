package me.mzy.tawami.simulation.physics;

import java.util.Arrays;

/**
 * Scans the world voxel footprint of one {@link SoftBodyVehicle} per step.
 *
 * <p>Bounds are computed per structural terrain island so detached parts do not
 * inflate one vehicle-wide AABB; oversized islands fall back to swept per-node
 * path segments.</p>
 */
final class VehicleTerrainScanner {
    private static final int MAX_AABB_SIZE = SoftBodyVehicle.MAX_AABB_SIZE;

    private final SoftBodyVehicle vehicle;
    private TerrainBounds[] terrainBounds = new TerrainBounds[0];
    private final TerrainBounds pathBounds = new TerrainBounds();

    VehicleTerrainScanner(SoftBodyVehicle vehicle) {
        this.vehicle = vehicle;
    }

    void scan(double dt, SoftBodyVehicle.VoxelBlockSampler sampler) {
        NodeContainer nodes = vehicle.nodes;
        if (nodes.count == 0) return;

        SelfCollisionIslandIndex islands = vehicle.selfCollisionIslands;
        int count = islands.prepareTerrainIslands();
        if (terrainBounds.length < count) {
            int oldSize = terrainBounds.length;
            terrainBounds = Arrays.copyOf(terrainBounds, Math.max(count, oldSize * 2));
            for (int i = oldSize; i < terrainBounds.length; i++) terrainBounds[i] = new TerrainBounds();
        }
        for (int i = 0; i < count; i++) terrainBounds[i].reset();
        for (int i = 0; i < nodes.count; i++) {
            TerrainBounds bounds = terrainBounds[islands.terrainIsland(i)];
            double x = vehicle.entityX + nodes.posX[i];
            double y = vehicle.entityY + nodes.posY[i];
            double z = vehicle.entityZ + nodes.posZ[i];
            bounds.include(x, y, z);
            bounds.include(x + dt * nodes.velX[i], y + dt * nodes.velY[i], z + dt * nodes.velZ[i]);
        }
        boolean split = false;
        for (int i = 0; i < count; i++) {
            TerrainBounds b = terrainBounds[i];
            if (b.oversized()) split = true;
            else b.scan(sampler);
        }
        if (!split) return;

        // A center clamp can drop both ends. Cover only swept paths in large islands.
        for (int i = 0; i < nodes.count; i++) {
            if (!terrainBounds[islands.terrainIsland(i)].oversized()) continue;
            double x = vehicle.entityX + nodes.posX[i];
            double y = vehicle.entityY + nodes.posY[i];
            double z = vehicle.entityZ + nodes.posZ[i];
            double dx = dt * nodes.velX[i];
            double dy = dt * nodes.velY[i];
            double dz = dt * nodes.velZ[i];
            double span = Math.max(Math.abs(dx), Math.max(Math.abs(dy), Math.abs(dz)));
            if (!Double.isFinite(span)) continue;
            int steps = Math.max(1, (int) Math.ceil(span / MAX_AABB_SIZE));
            for (int j = 0; j < steps; j++) {
                double from = (double) j / steps;
                double to = (double) (j + 1) / steps;
                pathBounds.reset();
                pathBounds.include(x + dx * from, y + dy * from, z + dz * from);
                pathBounds.include(x + dx * to, y + dy * to, z + dz * to);
                pathBounds.scan(sampler);
            }
        }
    }

    private static final class TerrainBounds {
        double minX, minY, minZ, maxX, maxY, maxZ;

        void reset() {
            minX = minY = minZ = Double.POSITIVE_INFINITY;
            maxX = maxY = maxZ = Double.NEGATIVE_INFINITY;
        }

        void include(double x, double y, double z) {
            minX = Math.min(minX, x);
            minY = Math.min(minY, y);
            minZ = Math.min(minZ, z);
            maxX = Math.max(maxX, x);
            maxY = Math.max(maxY, y);
            maxZ = Math.max(maxZ, z);
        }

        boolean oversized() {
            return maxX - minX > MAX_AABB_SIZE || maxY - minY > MAX_AABB_SIZE || maxZ - minZ > MAX_AABB_SIZE;
        }

        void scan(SoftBodyVehicle.VoxelBlockSampler sampler) {
            int endX = (int) Math.ceil(maxX) + 1;
            int endY = (int) Math.ceil(maxY) + 1;
            int endZ = (int) Math.ceil(maxZ) + 1;
            for (int x = (int) Math.floor(minX) - 1; x <= endX; x++) {
                for (int y = (int) Math.floor(minY) - 1; y <= endY; y++) {
                    for (int z = (int) Math.floor(minZ) - 1; z <= endZ; z++) sampler.sampleBlock(x, y, z);
                }
            }
        }
    }
}
