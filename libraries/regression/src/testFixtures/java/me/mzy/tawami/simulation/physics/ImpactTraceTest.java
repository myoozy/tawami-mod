package me.mzy.tawami.simulation.physics;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import static org.junit.jupiter.api.Assertions.*;

class ImpactTraceTest {
    @Test
    void separatesFreeFallFromLocalSpikeAndKeepsFirstEvent(@TempDir Path dir) throws Exception {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("synthetic");
        NodeContainer n = vehicle.nodes;
        n.count = 2;
        n.mass[0] = n.mass[1] = 1;
        n.names[1] = "test,tip";
        n.velY[0] = n.velY[1] = -200;
        n.posX[1] = 1;
        BeamContainer b = vehicle.normalBeams;
        b.count = 1;
        b.node2[0] = 1;
        b.baseRestLength[0] = b.restLength[0] = b.actuationRatio[0] = 1;
        b.spring[0] = 10;
        // A preloaded support must not freeze the window before the impact.
        BeamContainer support = vehicle.supportBeams;
        support.count = 1;
        support.node2[0] = 1;
        support.baseRestLength[0] = 0.25f;
        ImpactTrace trace = new ImpactTrace();
        var vehicles = List.of(vehicle);
        for (int i = 0; i < 4100; i++) {
            trace.sample(vehicles, 0);
            if (i == 2100) n.posX[1] = 3;
            trace.sample(vehicles, 1);
            if (i == 2100) n.velY[1] = 200;
            trace.sample(vehicles, 2);
            if (i == 2100) {
                b.broken[0] = true;
                support.broken[0] = true;
                n.posX[1] = 100;
            }
        }
        trace.finish();
        n.names[1] = "changed";
        trace.write(dir, "test");
        var rows = Files.readAllLines(dir.resolve("test-impact.csv"));
        assertEquals(6001, rows.size());
        assertTrue(rows.getLast().startsWith("0,2600,terrain,2100,"));
        assertTrue(rows.contains("0,2100,soft,2100,40000.0,20.0,0,0.0,1,2.0,normal,0,3.0"));
        assertTrue(rows.getLast().endsWith(",,-1,0.0"));
        assertTrue(Files.readString(dir.resolve("test-beams.csv")).contains("stretch,2100,soft,normal,0,0,1,false,3.0,"));
        assertTrue(Files.readString(dir.resolve("test-nodes.csv")).contains("speed,2100,terrain,1,\"test,tip\""));
    }

    @Test
    void negativeBindingAndCollapsedCross() {
        FlexbodyContainer f = new FlexbodyContainer();
        f.meshCount = 1;
        f.meshName[0] = "fixture";
        f.meshVertexStarts = new int[]{0};
        f.allocateSkinningBuffers(1);
        f.isSkinningBound = true;
        f.vUseCrossZ[0] = true;
        f.vVxNode[0] = 1;
        f.vVyNode[0] = 2;
        f.vVzNode[0] = -1;
        f.vWeightX[0] = -2;
        f.vWeightZ[0] = 3;
        float[][] pos = {{0,2,0},{0,0,1},{0,0,0}};
        assertTrue(ImpactTrace.vertexPeaks(f,pos,"").contains(",5.0,-4.0,0.0,3.0,"));
        pos[1][2] = 0;
        assertTrue(ImpactTrace.vertexPeaks(f,pos,"").contains(",4.0,-4.0,0.0,0.0,"));
    }
}
