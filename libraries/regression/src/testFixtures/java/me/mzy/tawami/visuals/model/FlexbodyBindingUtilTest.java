package me.mzy.tawami.visuals.model;

import me.mzy.tawami.simulation.physics.BeamGraph;
import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class FlexbodyBindingUtilTest {
    @Test
    void offAxisHelperStillWorksBehindDenseCollinearNodes() {
        for (int rank : new int[]{16, 17, 32}) {
            NodeContainer n = new NodeContainer();
            n.count = rank + 1;
            for (int i = 1; i < rank; i++) n.baseX[i] = i * .01f;
            n.baseY[rank] = .35f;
            var pool = java.util.stream.IntStream.rangeClosed(0, rank).boxed().toList();
            var f = flexForOneVertex();
            assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(f, n, 0,
                    .002, .003, .001, 0, 0, 1, null, pool), "helper rank " + rank);
            assertTrue(f.vVxNode[0] == rank || f.vVyNode[0] == rank);
            assertRestPositionReconstructs(f, n, .002, .003, .001);
            n.baseY[rank] = 0;
            assertFalse(FlexbodyBindingUtil.calculateDecoupledWeights(f, n, 0,
                    .002, .003, .001, 0, 0, 1, null, pool));
        }
    }

    private static SoftBodyVehicle panelWithPins() {
        SoftBodyVehicle v = new SoftBodyVehicle("synthetic_panel");
        v.nodes.count = 5;
        v.nodes.baseX[1] = v.nodes.baseY[2] = 1;
        v.nodes.baseX[3] = 0.02f;
        v.nodes.baseY[4] = 0.02f;
        var b = v.normalBeams;
        for (int i = 1; i < 5; i++) {
            int j = b.count++;
            b.node1[j] = 0;
            b.node2[j] = i;
            if (i >= 3) b.assignedBreakGroups[j] = List.of("mount");
        }
        return v;
    }

    @Test
    void panelVertexNearPinStaysOnPanelAfterMountSeparation() {
        var v = panelWithPins();
        var graph = BeamGraph.from(v);
        var pool = FlexbodyBindingUtil.panelAnchors(List.of(3, 0, 4, 1, 2), v.nodes, 0, graph);
        assertEquals(List.of(0, 1, 2), pool);
        var f = v.flexbodies;
        f.allocateSkinningBuffers(1);
        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(f, v.nodes, 0,
                .02, 0, .01, 0, 0, 1, graph, pool));
        assertEquals(0, f.vCenterNode[0]);
        assertTrue(pool.contains(f.vVxNode[0]) && pool.contains(f.vVyNode[0]));
        assertEquals(-1, f.vVzNode[0]);
    }

    @Test
    void ambiguousOrDegeneratePanelsPreserveAuthoredAnchors() {
        var v = panelWithPins();
        var pool = List.of(0, 1, 2, 3, 4);
        var graph = BeamGraph.from(v);
        v.nodes.partId[3] = 1;
        assertEquals(pool, FlexbodyBindingUtil.panelAnchors(pool, v.nodes, 0, graph));
        v.nodes.partId[3] = 0;
        v.nodes.baseY[2] = 0;
        v.nodes.baseX[2] = 2;
        assertEquals(pool, FlexbodyBindingUtil.panelAnchors(pool, v.nodes, 0, graph));
        v.nodes.baseY[2] = 1;
        int beam = v.normalBeams.count++;
        v.normalBeams.node1[beam] = 3;
        v.normalBeams.node2[beam] = 4;
        assertEquals(pool, FlexbodyBindingUtil.panelAnchors(pool, v.nodes, 0, BeamGraph.from(v)));
    }


    @Test
    void mixedVertexVotesDoNotRetainAFourthAnchorFromThePreviousVertex() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("synth_lattice");
        NodeContainer nodes = vehicle.nodes;
        nodes.count = 4;
        nodes.baseX[1] = nodes.baseY[2] = nodes.baseZ[3] = 1;
        for (int i = 1; i < 4; i++) {
            for (int j = 0; j < i; j++) {
                int beam = vehicle.normalBeams.count++;
                vehicle.normalBeams.node1[beam] = i;
                vehicle.normalBeams.node2[beam] = j;
            }
        }
        FlexbodyContainer flex = vehicle.flexbodies;
        flex.vehicleNamespace = "synth_lattice";
        flex.meshCount = 1;
        flex.meshName[0] = "triad";
        flex.scaleX[0] = flex.scaleY[0] = flex.scaleZ[0] = 1;
        DaeMeshLoader.RawGeometry mesh = new DaeMeshLoader.RawGeometry();
        mesh.vertexCount = 3;
        // The outer two vertices vote for the tetrahedron. The near-planar
        // middle vertex must lower the vote below the 75% mesh threshold.
        mesh.positions = new float[]{0.2f, -0.4f, 0.3f, 0.2f, -0.01f, 0.3f, 0.2f, -0.4f, 0.3f};
        String key = flex.vehicleNamespace + ":" + flex.meshName[0];
        assertNull(DaeMeshLoader.MESH_CACHE.putIfAbsent(key, mesh));
        try {
            FlexbodyBindingUtil.performBinding(flex, vehicle);
            for (int i = 0; i < mesh.vertexCount; i++) {
                assertTrue(flex.vUseCrossZ[i]);
                assertEquals(-1, flex.vVzNode[i]);
            }
            assertRestPositionReconstructs(flex, nodes, 0.2, 0.3, 0.4);
            assertEquals(0.01, Math.abs(flex.vWeightZ[1]), 1e-6);
            assertEquals(flex.vWeightZ[0], flex.vWeightZ[2]);
        } finally {
            DaeMeshLoader.MESH_CACHE.remove(key, mesh);
        }
    }

    @Test
    void sparseSuspensionPoolRetainsAuthoredWheelAxisForRotation() {
        NodeContainer nodes = nodes(point(0, 0, -0.16), point(-0.1, 0, 0), point(0.17, 0, 0));
        FlexbodyContainer flex = flexForOneVertex();
        assertTrue(FlexbodyBindingUtil.calculateWithPreferredPool(flex, nodes, 0,
                0.04, 0.08, -0.03, 0, 1, 0, null, FlexbodyBindingUtil.ExplicitZMode.DISABLED,
                List.of(0), List.of(0, 1, 2)));
        assertTrue(flex.vUseCrossZ[0]);
        assertRestPositionReconstructs(flex, nodes, 0.04, 0.08, -0.03);
    }

    @Test
    void collinearSuspensionPoolRetriesOnlyTheAuthoredNodes() {
        NodeContainer nodes = nodes(point(0, 0, 0), point(0.1, 0, 0), point(0.2, 0, 0),
                point(0, 0.2, 0), point(0.01, 0.02, 0.01));
        FlexbodyContainer flex = flexForOneVertex();
        assertTrue(FlexbodyBindingUtil.calculateWithPreferredPool(flex, nodes, 0,
                0.04, 0.08, 0.03, 0, 0, 1, null, FlexbodyBindingUtil.ExplicitZMode.DISABLED,
                List.of(0, 1, 2), List.of(0, 1, 2, 3)));
        assertTrue(flex.vVxNode[0] == 3 || flex.vVyNode[0] == 3);
        assertRestPositionReconstructs(flex, nodes, 0.04, 0.08, 0.03);
    }

    @Test
    void usableSuspensionPoolStillExcludesWheelAxis() {
        NodeContainer nodes = nodes(point(0, 0, 0), point(0.2, 0, 0), point(0, 0.2, 0),
                point(0.04, 0.08, 0.029));
        FlexbodyContainer flex = flexForOneVertex();
        assertTrue(FlexbodyBindingUtil.calculateWithPreferredPool(flex, nodes, 0,
                0.04, 0.08, 0.03, 0, 0, 1, null, FlexbodyBindingUtil.ExplicitZMode.DISABLED,
                List.of(0, 1, 2), List.of(0, 1, 2, 3)));
        assertTrue(flex.vCenterNode[0] < 3 && flex.vVxNode[0] < 3 && flex.vVyNode[0] < 3);
        assertRestPositionReconstructs(flex, nodes, 0.04, 0.08, 0.03);
    }

    @Test
    void choosesAWellConditionedPairInsteadOfTheTwoNearestCollinearNodes() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(0.30, 0, 0),
                point(0.35, 0.03, 0),
                point(0, 0.50, 0));
        FlexbodyContainer flex = flexForOneVertex();

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.10, 0.05, 0, 0, 0, 1, List.of(0, 1, 2, 3)));

        assertTrue(selectedAcuteAngleDegrees(flex, nodes) >= FlexbodyBindingUtil.PREFERRED_BASIS_ANGLE_DEGREES);
        assertRestPositionReconstructs(flex, nodes, 0.10, 0.05, 0);
    }

    @Test
    void prefersLocatorCoordinatesInsideBeamNgDebugBounds() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(0.10, 0, 0),
                point(0, 0.10, 0),
                point(1, 0, 0),
                point(0, 1, 0));
        FlexbodyContainer flex = flexForOneVertex();

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.50, 0.50, 0, 0, 0, 1, List.of(0, 1, 2, 3, 4)));

        assertTrue(flex.vWeightX[0] >= FlexbodyBindingUtil.PREFERRED_LOCATOR_MIN);
        assertTrue(flex.vWeightX[0] <= FlexbodyBindingUtil.PREFERRED_LOCATOR_MAX);
        assertTrue(flex.vWeightY[0] >= FlexbodyBindingUtil.PREFERRED_LOCATOR_MIN);
        assertTrue(flex.vWeightY[0] <= FlexbodyBindingUtil.PREFERRED_LOCATOR_MAX);
        assertRestPositionReconstructs(flex, nodes, 0.50, 0.50, 0);
    }

    @Test
    void rejectsACollinearNodePool() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(1, 0, 0),
                point(2, 0, 0),
                point(3, 0, 0));
        FlexbodyContainer flex = flexForOneVertex();

        assertFalse(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.25, 0, 0, 0, 1, 0, List.of(0, 1, 2, 3)));
    }

    @Test
    void usesARealFourthNodeForAThreeDimensionalLocator() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(1, 0, 0),
                point(0, 1, 0),
                point(0, 0, 1));
        FlexbodyContainer flex = flexForOneVertex();

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.2, 0.3, 0.4, 0, 0, 1, List.of(0, 1, 2, 3)));

        assertFalse(flex.vUseCrossZ[0]);
        assertTrue(flex.vVzNode[0] >= 0);
        assertRestPositionReconstructs(flex, nodes, 0.2, 0.3, 0.4);
    }

    @Test
    void fallsBackToCrossNormalWhenExplicitZWouldAmplifyNodeMotion() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(1, 0, 0),
                point(0, 1, 0),
                point(1, 1, 0.6));
        FlexbodyContainer flex = flexForOneVertex();

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.2, 0.2, 0.5, 0, 0, 1, List.of(0, 1, 2, 3)));

        assertTrue(flex.vUseCrossZ[0]);
        assertEquals(-1, flex.vVzNode[0]);
        assertTrue(FlexbodyBindingUtil.affineNodeGain(
                flex.vWeightX[0], flex.vWeightY[0], 0.0) <= FlexbodyBindingUtil.MAX_AFFINE_NODE_GAIN);
        assertRestPositionReconstructs(flex, nodes, 0.2, 0.2, 0.5);
    }

    @Test
    void affineGainCountsCenterNodeExtrapolation() {
        assertEquals(7.592, FlexbodyBindingUtil.affineNodeGain(-1.765, -1.531, 0.706), 1.0e-3);
    }

    @Test
    void sparseExplicitVerticesDoNotSplitAMeshBetweenDeformationModels() {
        assertFalse(FlexbodyBindingUtil.retainExplicitZForMesh(4_643, 8_555));
        assertTrue(FlexbodyBindingUtil.retainExplicitZForMesh(863, 1_078));
        assertTrue(FlexbodyBindingUtil.retainExplicitZForMesh(182, 195));
    }

    @Test
    void crossNormalPositionWeightUsesMetricOffset() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(2, 0, 0),
                point(0, 3, 0));
        FlexbodyContainer flex = flexForOneVertex();

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.2, 0.3, 0.6, 0, 0, 1, List.of(0, 1, 2)));

        assertTrue(flex.vUseCrossZ[0]);
        assertEquals(0.6, flex.vWeightZ[0], 1.0e-6);
        assertEquals(6.0, flex.vRestCrossLength[0], 1.0e-6);
        assertRestPositionReconstructs(flex, nodes, 0.2, 0.3, 0.6);
    }

    @Test
    void disconnectedFourthNodeFallsBackToCrossNormal() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(1, 0, 0),
                point(0, 1, 0),
                point(0, 0, 1));
        FlexbodyContainer flex = flexForOneVertex();
        BeamGraph graph = graph(nodes.count, new int[][]{{0, 1}, {0, 2}, {1, 2}}, false);

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.2, 0.3, 0.4, 0, 0, 1,
                graph, List.of(0, 1, 2, 3)));

        assertTrue(flex.vUseCrossZ[0]);
        assertEquals(-1, flex.vVzNode[0]);
        assertRestPositionReconstructs(flex, nodes, 0.2, 0.3, 0.4);
    }

    @Test
    void cohesiveTetrahedronUsesItsFourthNode() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(1, 0, 0),
                point(0, 1, 0),
                point(0, 0, 1));
        FlexbodyContainer flex = flexForOneVertex();
        BeamGraph graph = graph(nodes.count,
                new int[][]{{0, 1}, {0, 2}, {1, 2}, {0, 3}, {1, 3}, {2, 3}}, false);

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.2, 0.3, 0.4, 0, 0, 1,
                graph, List.of(0, 1, 2, 3)));

        assertFalse(flex.vUseCrossZ[0]);
        assertTrue(flex.vVzNode[0] >= 0);
        assertRestPositionReconstructs(flex, nodes, 0.2, 0.3, 0.4);
    }

    @Test
    void cohesiveButNearlyPlanarVertexPrefersCrossNormal() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(1, 0, 0),
                point(0, 1, 0),
                point(0, 0, 1));
        FlexbodyContainer flex = flexForOneVertex();
        BeamGraph graph = graph(nodes.count,
                new int[][]{{0, 1}, {0, 2}, {1, 2}, {0, 3}, {1, 3}, {2, 3}}, false);

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.2, 0.3, 0.01, 0, 0, 1,
                graph, List.of(0, 1, 2, 3)));

        assertTrue(flex.vUseCrossZ[0]);
        assertRestPositionReconstructs(flex, nodes, 0.2, 0.3, 0.01);
    }

    @Test
    void fourthNodeAcrossBreakGroupFallsBackToCrossNormal() {
        NodeContainer nodes = nodes(
                point(0, 0, 0),
                point(1, 0, 0),
                point(0, 1, 0),
                point(0, 0, 1));
        FlexbodyContainer flex = flexForOneVertex();
        BeamGraph graph = graph(nodes.count,
                new int[][]{{0, 1}, {0, 2}, {1, 2}, {0, 3}, {1, 3}, {2, 3}}, true);

        assertTrue(FlexbodyBindingUtil.calculateDecoupledWeights(
                flex, nodes, 0, 0.2, 0.3, 0.4, 0, 0, 1,
                graph, List.of(0, 1, 2, 3)));

        assertTrue(flex.vUseCrossZ[0]);
        assertEquals(-1, flex.vVzNode[0]);
        assertRestPositionReconstructs(flex, nodes, 0.2, 0.3, 0.4);
    }

    private static FlexbodyContainer flexForOneVertex() {
        FlexbodyContainer flex = new FlexbodyContainer();
        flex.allocateSkinningBuffers(1);
        return flex;
    }

    private static NodeContainer nodes(double[]... positions) {
        NodeContainer nodes = new NodeContainer();
        nodes.count = positions.length;
        for (int i = 0; i < positions.length; i++) {
            nodes.baseX[i] = (float) positions[i][0];
            nodes.baseY[i] = (float) positions[i][1];
            nodes.baseZ[i] = (float) positions[i][2];
        }
        return nodes;
    }

    private static BeamGraph graph(int nodeCount, int[][] edges, boolean fourthNodeBreakGroup) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.nodes.count = nodeCount;
        vehicle.normalBeams.count = edges.length;
        for (int beam = 0; beam < edges.length; beam++) {
            vehicle.normalBeams.node1[beam] = edges[beam][0];
            vehicle.normalBeams.node2[beam] = edges[beam][1];
            if (fourthNodeBreakGroup && (edges[beam][0] == 3 || edges[beam][1] == 3)) {
                vehicle.normalBeams.assignedBreakGroups[beam] = List.of("detach");
            }
        }
        return BeamGraph.from(vehicle);
    }

    private static double[] point(double x, double y, double z) {
        return new double[]{x, y, z};
    }

    private static double selectedAcuteAngleDegrees(FlexbodyContainer flex, NodeContainer nodes) {
        int center = flex.vCenterNode[0], vx = flex.vVxNode[0], vy = flex.vVyNode[0];
        double ux = nodes.baseX[vx] - nodes.baseX[center];
        double uy = nodes.baseY[vx] - nodes.baseY[center];
        double uz = nodes.baseZ[vx] - nodes.baseZ[center];
        double vxv = nodes.baseX[vy] - nodes.baseX[center];
        double vyv = nodes.baseY[vy] - nodes.baseY[center];
        double vzv = nodes.baseZ[vy] - nodes.baseZ[center];
        double cosine = Math.abs(ux * vxv + uy * vyv + uz * vzv)
                / Math.sqrt((ux * ux + uy * uy + uz * uz) * (vxv * vxv + vyv * vyv + vzv * vzv));
        return Math.toDegrees(Math.acos(Math.min(1, cosine)));
    }

    private static void assertRestPositionReconstructs(FlexbodyContainer flex, NodeContainer nodes,
                                                       double expectedX, double expectedY, double expectedZ) {
        int center = flex.vCenterNode[0], vx = flex.vVxNode[0], vy = flex.vVyNode[0];
        double ux = nodes.baseX[vx] - nodes.baseX[center];
        double uy = nodes.baseY[vx] - nodes.baseY[center];
        double uz = nodes.baseZ[vx] - nodes.baseZ[center];
        double vxv = nodes.baseX[vy] - nodes.baseX[center];
        double vyv = nodes.baseY[vy] - nodes.baseY[center];
        double vzv = nodes.baseZ[vy] - nodes.baseZ[center];
        double nx, ny, nz;
        if (flex.vUseCrossZ[0]) {
            nx = uy * vzv - uz * vyv;
            ny = uz * vxv - ux * vzv;
            nz = ux * vyv - uy * vxv;
            double inverseNormalLength = 1.0 / Math.sqrt(nx * nx + ny * ny + nz * nz);
            nx *= inverseNormalLength;
            ny *= inverseNormalLength;
            nz *= inverseNormalLength;
        } else {
            int vzNode = flex.vVzNode[0];
            nx = nodes.baseX[vzNode] - nodes.baseX[center];
            ny = nodes.baseY[vzNode] - nodes.baseY[center];
            nz = nodes.baseZ[vzNode] - nodes.baseZ[center];
        }

        assertEquals(expectedX, nodes.baseX[center] + ux * flex.vWeightX[0]
                + vxv * flex.vWeightY[0] + nx * flex.vWeightZ[0], 1.0e-6);
        assertEquals(expectedY, nodes.baseY[center] + uy * flex.vWeightX[0]
                + vyv * flex.vWeightY[0] + ny * flex.vWeightZ[0], 1.0e-6);
        assertEquals(expectedZ, nodes.baseZ[center] + uz * flex.vWeightX[0]
                + vzv * flex.vWeightY[0] + nz * flex.vWeightZ[0], 1.0e-6);
    }
}
