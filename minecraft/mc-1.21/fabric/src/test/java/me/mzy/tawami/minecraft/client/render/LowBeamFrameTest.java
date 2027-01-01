package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.VehicleCameraData.RefNodes;
import org.joml.Quaternionf;
import org.joml.Vector3f;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class LowBeamFrameTest {
    @Test
    void mountFollowsRigidMotionIncludingInversion() {
        var n = new NodeContainer();
        n.count = 5;
        n.baseZ[1] = -1;
        n.baseX[2] = 1;
        n.baseY[3] = 1;
        n.baseX[4] = -1;
        n.baseZ[4] = 2;
        var refs = new RefNodes(0, 1, 2, 3);
        var f = new LowBeamFrame();
        assertTrue(f.update(n, refs, n.baseX, n.baseY, n.baseZ));
        assertTrue(f.lamp.equals(new Vector3f(0, .75f, 2.05f), 1e-5f));
        var rot = new Quaternionf().rotationXYZ(.32f, -.61f, 3.1f);
        var offset = new Vector3f(3, -1, 2);
        var lamp = rot.transform(new Vector3f(f.lamp)).add(offset);
        var forward = rot.transform(new Vector3f(f.forward));
        var up = rot.transform(new Vector3f(f.up));
        for (int i = 0; i < n.count; i++) {
            var p = rot.transform(new Vector3f(n.baseX[i], n.baseY[i], n.baseZ[i])).add(offset);
            n.posX[i] = p.x;
            n.posY[i] = p.y;
            n.posZ[i] = p.z;
        }
        n.posZ[4] = 100;
        assertTrue(f.update(n, refs, n.posX, n.posY, n.posZ));
        assertTrue(f.lamp.equals(lamp, 1e-5f));
        assertTrue(f.forward.equals(forward, 1e-5f));
        assertTrue(f.up.equals(up, 1e-5f));
        assertFalse(f.update(n, refs, new float[5], new float[5], new float[5]));
    }

    @Test
    void coneBoundsContainLampAndFarCorners() {
        var n = new NodeContainer();
        n.count = 5;
        n.baseZ[1] = -1;
        n.baseX[2] = 1;
        n.baseY[3] = 1;
        n.baseX[4] = -1;
        n.baseZ[4] = 2;
        var refs = new RefNodes(0, 1, 2, 3);
        var f = new LowBeamFrame();
        assertTrue(f.update(n, refs, n.baseX, n.baseY, n.baseZ));

        Vector3f lo = new Vector3f(), hi = new Vector3f();
        f.computeBounds(lo, hi);
        assertTrue(lo.x <= f.lamp.x && f.lamp.x <= hi.x);
        assertTrue(lo.y <= f.lamp.y && f.lamp.y <= hi.y);
        assertTrue(lo.z <= f.lamp.z && f.lamp.z <= hi.z);
        assertTrue(hi.z >= f.lamp.z + LowBeamFrame.RANGE * 0.95f);
        assertTrue(hi.x - lo.x >= LowBeamFrame.RANGE * LowBeamFrame.WIDTH * 1.9f);
    }

    @Test
    void coneDistanceFadeUsesNearestPointOnConeBox() {
        // Cone extends from z=0 to z=16; camera at z=48 is 32 blocks from the cone tip -> full fade.
        double distSq = LowBeamDecal.squaredDistanceToBox(0, 0, 48, -9, -5, 0, 9, 5, 16);
        assertEquals(32.0 * 32.0, distSq, 1e-6);
        assertEquals(1.0f, LowBeamDecal.computeDistanceFade(distSq), 1e-6f);

        // Camera inside the cone box has distance 0.
        assertEquals(0.0, LowBeamDecal.squaredDistanceToBox(1, 0, 8, -9, -5, 0, 9, 5, 16), 1e-9);
        // Camera 48 blocks beyond the cone tip fades to 0.
        double farSq = LowBeamDecal.squaredDistanceToBox(0, 0, 64, -9, -5, 0, 9, 5, 16);
        assertEquals(0.0f, LowBeamDecal.computeDistanceFade(farSq), 1e-6f);
    }
}
