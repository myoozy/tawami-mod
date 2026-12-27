package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class FlexbodyTearsTest {
    private static FlexbodyContainer panel() {
        var f = new FlexbodyContainer();
        f.allocateSkinningBuffers(3);
        f.restNodes = new float[][]{{0, .1f, 0}, {0, 0, .1f}, {0, 0, 0}};
        f.originalIslands = f.renderIslands = new int[]{0, 0, 0};
        for (int i = 0; i < 3; i++) {
            f.vCenterNode[i] = i;
            f.vVxNode[i] = (i+1)%3;
            f.vVyNode[i] = (i+2)%3;
            f.vVzNode[i] = -1;
            f.vUseCrossZ[i] = true;
            f.vRestCrossLength[i] = .01f;
        }
        return f;
    }

    @Test
    void splitCanPrecedeSeparationAndDoesNotShiftOtherDrawRanges() {
        var f = panel();
        int[] draw = {2,2,2, 0,1,2, 1,1,1};
        var tears = new FlexbodyTears(f, draw);
        float[] x = {0, 5, 0}, y = f.restNodes[1], z = f.restNodes[2];
        assertFalse(tears.update(x,y,z));
        f.renderIslands = new int[]{0,1,0};
        assertFalse(tears.update(new float[]{0,.35f,0},y,z));
        assertTrue(tears.update(x,y,z));
        assertEquals(3, tears.firstChanged());
        assertEquals(6, tears.changedLimit());
        assertArrayEquals(new int[]{2,2,2, 0,0,0, 1,1,1}, draw);
        assertFalse(tears.update(x,y,z));
        f.restoreRenderTopology();
        assertTrue(tears.update(x,y,z));
        assertArrayEquals(new int[]{2,2,2, 0,1,2, 1,1,1}, draw);
        assertFalse(tears.update(x,y,z));
    }

    @Test
    void initialBoundariesAndLongEdgesSurvive() {
        var f = panel();
        f.originalIslands = new int[]{0,1,0};
        f.renderIslands = new int[]{1,0,1};
        var tears = new FlexbodyTears(f, new int[]{0,1,2});
        assertFalse(tears.update(new float[]{0,9,0},f.restNodes[1],f.restNodes[2]));
        f = panel();
        f.restNodes[0][1] = 8;
        f.renderIslands = new int[]{0,1,0};
        tears = new FlexbodyTears(f, new int[]{0,1,2});
        assertFalse(tears.update(new float[]{0,9,0},f.restNodes[1],f.restNodes[2]));
    }

    @Test
    void syntheticPropAndPanelShareOneIndexBlockAcrossBreakAndRepair() {
        var f = panel();
        f.allocateSkinningBuffers(6);
        for (int i = 0; i < 6; i++) {
            int base = i < 3 ? 0 : 3;
            f.vCenterNode[i] = i < 3 ? i : base;
            f.vVxNode[i] = i < 3 ? (i+1)%3 : base+1;
            f.vVyNode[i] = i < 3 ? (i+2)%3 : base+2;
            f.vVzNode[i] = -1;
            f.vUseCrossZ[i] = true;
            f.vRestCrossLength[i] = .01f;
        }
        int[] draw = {3,4,5, 0,1,2};
        var tears = new FlexbodyTears(f, draw);
        float[] x = {0, 5, 0}, y = f.restNodes[1], z = f.restNodes[2];
        assertFalse(tears.update(x,y,z));
        f.renderIslands = new int[]{0,1,0};
        assertTrue(tears.update(x,y,z));
        assertArrayEquals(new int[]{3,4,5, 0,0,0}, draw);
        f.restoreRenderTopology();
        assertTrue(tears.update(x,y,z));
        assertArrayEquals(new int[]{3,4,5, 0,1,2}, draw);
    }

    @Test
    void splitAxisCanStretchVerticesSharingOneCenter() {
        var f = panel();
        f.vCenterNode[1] = f.vCenterNode[2] = 0;
        f.vVxNode[1] = 1;
        f.vVyNode[1] = 2;
        f.vWeightX[1] = 1;
        f.vVxNode[2] = 1;
        f.vVyNode[2] = 2;
        f.vWeightY[2] = 1;
        f.renderIslands = new int[]{0,1,0};
        var tears = new FlexbodyTears(f, new int[]{0,1,2});
        assertTrue(tears.update(new float[]{0,9,0},f.restNodes[1],f.restNodes[2]));
    }
}
