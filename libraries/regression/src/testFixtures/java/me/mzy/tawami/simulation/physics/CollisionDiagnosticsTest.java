package me.mzy.tawami.simulation.physics;

import java.util.List;
import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class CollisionDiagnosticsTest {
    @Test
    void zeroGravityOmitsOnlyTheGravityForce() {
        SoftBodyVehicle falling = point();
        SoftBodyVehicle floating = point();
        float dt = 0.0005f;
        falling.solveInternalForces(dt, 1.0f, ElectricSnapshot.EMPTY);
        floating.solveInternalForces(dt, 1.0f, ElectricSnapshot.EMPTY, 0.0f);
        assertEquals(PhysicsWorld.GRAVITY * dt, falling.nodes.velY[0], 1e-8f);
        assertEquals(PhysicsWorld.GRAVITY * dt * dt, falling.nodes.posY[0], 1e-10f);
        assertEquals(0.0f, floating.nodes.velY[0]);
        assertEquals(0.0f, floating.nodes.posY[0]);
        assertThrows(IllegalArgumentException.class, () -> floating.solveInternalForces(
                dt, 1.0f, ElectricSnapshot.EMPTY, Float.NaN));
    }

    @Test
    void observingContactsDoesNotChangeTheirResultsAndClearsDisappearingHits() {
        for (CollisionPipeline.SoftContactMode mode : CollisionPipeline.SoftContactMode.values()) {
            Scene reference = scene(mode);
            Scene observed = scene(mode);
            SoftContactDiagnostics diagnostics = new SoftContactDiagnostics();
            observed.pipeline.setContactDiagnostics(diagnostics);
            long expected = reference.pipeline.solveSoftBodyContacts(reference.vehicles, 0.0005f);
            long actual = observed.pipeline.solveSoftBodyContacts(observed.vehicles, 0.0005f);
            assertEquals(expected, actual);
            for (int v = 0; v < reference.vehicles.size(); v++) {
                NodeContainer a = reference.vehicles.get(v).nodes, b = observed.vehicles.get(v).nodes;
                for (int i = 0; i < a.count; i++) {
                    assertEquals(a.posX[i], b.posX[i]);
                    assertEquals(a.posY[i], b.posY[i]);
                    assertEquals(a.posZ[i], b.posZ[i]);
                    assertEquals(a.velX[i], b.velX[i]);
                    assertEquals(a.velY[i], b.velY[i]);
                    assertEquals(a.velZ[i], b.velZ[i]);
                }
            }
            assertTrue(diagnostics.active[0]);
            assertFalse(diagnostics.swept[0]);
            assertEquals(0.015f, diagnostics.penetration[0], 1e-7f);
            assertEquals(1.0f, diagnostics.side[0]);
            assertEquals(1.0f, diagnostics.nz[0]);
            assertTrue(diagnostics.dpZ[0] > 0.0f);
            NodeContainer p = observed.vehicles.get(0).nodes;
            p.posX[0] = p.prevPosX[0] = 3.0f;
            p.posZ[0] = p.prevPosZ[0] = 0.3f;
            observed.pipeline.solveSoftBodyContacts(observed.vehicles, 0.0005f);
            assertFalse(diagnostics.active[0], "stale diagnostic output must not look like a new hit");
        }
    }

    private static SoftBodyVehicle point() {
        SoftBodyVehicle result = new SoftBodyVehicle(null);
        result.nodes.count = 1;
        result.nodes.mass[0] = 2.0f;
        return result;
    }

    private static Scene scene(CollisionPipeline.SoftContactMode mode) {
        SoftBodyVehicle p = point(), t = new SoftBodyVehicle(null);
        p.nodes.posX[0] = p.nodes.prevPosX[0] = 0.25f;
        p.nodes.posY[0] = p.nodes.prevPosY[0] = 0.25f;
        p.nodes.posZ[0] = p.nodes.prevPosZ[0] = 0.01f;
        p.nodes.velZ[0] = -0.5f;
        t.nodes.count = 3;
        t.globalNodeOffset = 1000;
        t.nodes.posX[1] = t.nodes.prevPosX[1] = 1.0f;
        t.nodes.posY[2] = t.nodes.prevPosY[2] = 1.0f;
        for (int i = 0; i < 3; i++) t.nodes.mass[i] = 1000000.0f;
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(p, 0, t, 0, 1, 2);
        return new Scene(List.of(p, t), new CollisionPipeline(new VoxelSnapshot(), manager, mode));
    }

    private record Scene(List<SoftBodyVehicle> vehicles, CollisionPipeline pipeline) { }
}
