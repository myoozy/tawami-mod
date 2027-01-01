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
}
