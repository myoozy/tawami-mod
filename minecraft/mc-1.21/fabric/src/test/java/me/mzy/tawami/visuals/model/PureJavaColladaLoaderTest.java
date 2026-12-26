package me.mzy.tawami.visuals.model;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class PureJavaColladaLoaderTest {
    @Test
    void resolvesDecimalDimensionsDirectlyFromNodeName(@TempDir Path tempDir) throws Exception {
        String dae = SAMPLE_DAE.replace("zzq_canopy.001", "ring_12x4.5_26")
                .replace("zzq_canopy", "ring_12x4_5_26");
        Path file = Files.writeString(tempDir.resolve("ring.dae"), dae);
        DaeMeshLoader.MESH_CACHE.clear();
        DaeMeshLoader.loadMeshUsingPureJava(file, "decimal_ns");
        var geometry = DaeMeshLoader.MESH_CACHE.get("decimal_ns:ring_12x4.5_26");
        assertNotNull(geometry);
        assertSame(geometry, DaeMeshLoader.resolveMesh("decimal_ns", "ring_12x4.5_26"));
        assertNull(DaeMeshLoader.MESH_CACHE.get("decimal_ns:ring_12x4_5_26"),
                "Pure-Java loader keys by authored node name rather than sanitized COLLADA id");
    }


    private static final String SAMPLE_DAE = """
            <?xml version="1.0" encoding="utf-8"?>
            <COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
              <asset>
                <unit name="meter" meter="1"/>
                <up_axis>Z_UP</up_axis>
              </asset>
              <library_effects>
                <effect id="mat_paint-effect">
                  <profile_COMMON>
                    <technique sid="common"><lambert/></technique>
                  </profile_COMMON>
                </effect>
                <effect id="mat_glass-effect">
                  <profile_COMMON>
                    <technique sid="common"><lambert/></technique>
                  </profile_COMMON>
                </effect>
              </library_effects>
              <library_materials>
                <material id="mat_paint-material" name="zzq_surface">
                  <instance_effect url="#mat_paint-effect"/>
                </material>
                <material id="mat_glass-material" name="zzq_clear">
                  <instance_effect url="#mat_glass-effect"/>
                </material>
              </library_materials>
              <library_geometries>
                <geometry id="panel-mesh" name="panel">
                  <mesh>
                    <source id="panel-positions">
                      <float_array id="panel-positions-array" count="12">
                        0 0 0  2 0 0  2 3 0  0 3 0
                      </float_array>
                      <technique_common>
                        <accessor source="#panel-positions-array" count="4" stride="3">
                          <param name="X" type="float"/>
                          <param name="Y" type="float"/>
                          <param name="Z" type="float"/>
                        </accessor>
                      </technique_common>
                    </source>
                    <source id="panel-normals">
                      <float_array id="panel-normals-array" count="3">0 0 1</float_array>
                      <technique_common>
                        <accessor source="#panel-normals-array" count="1" stride="3">
                          <param name="X" type="float"/>
                          <param name="Y" type="float"/>
                          <param name="Z" type="float"/>
                        </accessor>
                      </technique_common>
                    </source>
                    <source id="panel-uvs">
                      <float_array id="panel-uvs-array" count="8">
                        0 0  1 0  1 0.25  0 0.25
                      </float_array>
                      <technique_common>
                        <accessor source="#panel-uvs-array" count="4" stride="2">
                          <param name="S" type="float"/>
                          <param name="T" type="float"/>
                        </accessor>
                      </technique_common>
                    </source>
                    <vertices id="panel-vertices">
                      <input semantic="POSITION" source="#panel-positions"/>
                    </vertices>
                    <triangles material="paint_sym" count="1">
                      <input semantic="VERTEX" source="#panel-vertices" offset="0"/>
                      <input semantic="NORMAL" source="#panel-normals" offset="1"/>
                      <input semantic="TEXCOORD" source="#panel-uvs" offset="2" set="0"/>
                      <p>0 0 0  1 0 1  2 0 2</p>
                    </triangles>
                    <polylist material="glass_sym" count="1">
                      <input semantic="VERTEX" source="#panel-vertices" offset="0"/>
                      <input semantic="NORMAL" source="#panel-normals" offset="1"/>
                      <input semantic="TEXCOORD" source="#panel-uvs" offset="2" set="0"/>
                      <vcount>4</vcount>
                      <p>0 0 0  1 0 1  2 0 2  3 0 3</p>
                    </polylist>
                  </mesh>
                </geometry>
              </library_geometries>
              <library_visual_scenes>
                <visual_scene id="Scene" name="Scene">
                  <node id="Root" name="Root" type="NODE">
                    <translate>1 2 3</translate>
                    <node id="zzq_canopy" name="zzq_canopy.001" type="NODE">
                      <matrix>
                        0 -1 0 10
                        1  0 0 20
                        0  0 1 30
                        0  0 0  1
                      </matrix>
                      <instance_geometry url="#panel-mesh">
                        <bind_material>
                          <technique_common>
                            <instance_material symbol="paint_sym" target="#mat_paint-material"/>
                            <instance_material symbol="glass_sym" target="#mat_glass-material"/>
                          </technique_common>
                        </bind_material>
                      </instance_geometry>
                    </node>
                  </node>
                </visual_scene>
              </library_visual_scenes>
              <scene>
                <instance_visual_scene url="#Scene"/>
              </scene>
            </COLLADA>
            """;

    @Test
    void bakesTransformsMaterialsPolylistAndUvFlip(@TempDir Path tempDir) throws Exception {
        Path daeFile = tempDir.resolve("sample.dae");
        Files.writeString(daeFile, SAMPLE_DAE, StandardCharsets.UTF_8);

        Map<String, DaeMeshLoader.RawGeometry> pureMap = PureJavaColladaLoader.parse(daeFile, "pure_ns");
        DaeMeshLoader.RawGeometry actual = pureMap.get("pure_ns:zzq_canopy");
        assertNotNull(actual, "PureJavaColladaLoader should load zzq_canopy");
        assertSame(actual, pureMap.get("pure_ns:zzq_canopy.001"), "Raw node name alias should also be registered");

        assertEquals(9, actual.indexCount, "Triangle + quad polylist should triangulate to 3 triangles (9 indices)");
        assertEquals(2, actual.subMeshes.size(), "SubMesh count should match");
        assertEquals("zzq_surface", actual.subMeshes.get(0).materialName);
        assertEquals(3, actual.subMeshes.get(0).indexCount);
        assertEquals("zzq_clear", actual.subMeshes.get(1).materialName);
        assertEquals(6, actual.subMeshes.get(1).indexCount);

        // Root translate(1,2,3) * node translate(10,20,30) + rotateZ(+90 deg)
        assertEquals(11.0f, actual.originX, 1e-4f);
        assertEquals(22.0f, actual.originY, 1e-4f);
        assertEquals(33.0f, actual.originZ, 1e-4f);
        assertEquals(0.0f, actual.axisXX, 1e-4f);
        assertEquals(1.0f, actual.axisXY, 1e-4f);
        assertEquals(0.0f, actual.axisXZ, 1e-4f);
        assertEquals(-1.0f, actual.axisYX, 1e-4f);
        assertEquals(0.0f, actual.axisYY, 1e-4f);
        assertEquals(0.0f, actual.axisYZ, 1e-4f);
        assertEquals(0.0f, actual.axisZX, 1e-4f);
        assertEquals(0.0f, actual.axisZY, 1e-4f);
        assertEquals(1.0f, actual.axisZZ, 1e-4f);

        float[][] expectedPos = {
                {11.0f, 22.0f, 33.0f}, {11.0f, 24.0f, 33.0f}, {8.0f, 24.0f, 33.0f},
                {11.0f, 22.0f, 33.0f}, {11.0f, 24.0f, 33.0f}, {8.0f, 24.0f, 33.0f},
                {11.0f, 22.0f, 33.0f}, {8.0f, 24.0f, 33.0f}, {8.0f, 22.0f, 33.0f}
        };
        float[][] expectedUv = {
                {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.75f},
                {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.75f},
                {0.0f, 1.0f}, {1.0f, 0.75f}, {0.0f, 0.75f}
        };
        for (int idx = 0; idx < actual.indexCount; idx++) {
            int av = actual.indices[idx];
            assertEquals(expectedPos[idx][0], actual.positions[av * 3], 1e-4f, "posX@" + idx);
            assertEquals(expectedPos[idx][1], actual.positions[av * 3 + 1], 1e-4f, "posY@" + idx);
            assertEquals(expectedPos[idx][2], actual.positions[av * 3 + 2], 1e-4f, "posZ@" + idx);
            assertEquals(0.0f, actual.normals[av * 3], 1e-4f, "normX@" + idx);
            assertEquals(0.0f, actual.normals[av * 3 + 1], 1e-4f, "normY@" + idx);
            assertEquals(1.0f, actual.normals[av * 3 + 2], 1e-4f, "normZ@" + idx);
            assertEquals(expectedUv[idx][0], actual.uvs[av * 2], 1e-4f, "u@" + idx);
            assertEquals(expectedUv[idx][1], actual.uvs[av * 2 + 1], 1e-4f, "v@" + idx);
        }
    }

    @Test
    void generatesSmoothNormalsAndAppliesUnitScaleAndPolygons() throws Exception {
        String dae = """
                <?xml version="1.0" encoding="utf-8"?>
                <COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
                  <asset>
                    <unit name="centimeter" meter="0.01"/>
                  </asset>
                  <library_geometries>
                    <geometry id="quad-mesh">
                      <mesh>
                        <source id="quad-pos">
                          <float_array id="quad-pos-arr" count="12">
                            0 0 0  100 0 0  100 100 0  0 100 0
                          </float_array>
                          <technique_common>
                            <accessor source="#quad-pos-arr" count="4" stride="3"/>
                          </technique_common>
                        </source>
                        <vertices id="quad-verts">
                          <input semantic="POSITION" source="#quad-pos"/>
                        </vertices>
                        <polygons count="1" material="raw_mat">
                          <input semantic="VERTEX" source="#quad-verts" offset="0"/>
                          <p>0 1 2 3</p>
                        </polygons>
                      </mesh>
                    </geometry>
                  </library_geometries>
                  <library_visual_scenes>
                    <visual_scene id="Scene">
                      <node id="quad_part" name="quad_part">
                        <rotate>0 0 1 90</rotate>
                        <scale>2 2 2</scale>
                        <instance_geometry url="#quad-mesh"/>
                      </node>
                    </visual_scene>
                  </library_visual_scenes>
                  <scene>
                    <instance_visual_scene url="#Scene"/>
                  </scene>
                </COLLADA>
                """;

        Map<String, DaeMeshLoader.RawGeometry> parsed = PureJavaColladaLoader.parse(
                new ByteArrayInputStream(dae.getBytes(StandardCharsets.UTF_8)), "test_ns");
        DaeMeshLoader.RawGeometry geom = parsed.get("test_ns:quad_part");
        assertNotNull(geom);
        assertEquals(6, geom.indexCount, "Quad polygon should triangulate to 2 triangles (6 indices)");
        assertEquals(4, geom.vertexCount, "Quad corners should be deduplicated to 4 vertices");
        assertEquals("raw_mat", geom.subMeshes.get(0).materialName);

        // Vertex 1: (100, 0, 0) * scale(2) * rotZ(90) * unit(0.01) = (0, 2, 0)
        int v1 = geom.indices[1];
        assertEquals(0.0f, geom.positions[v1 * 3], 1e-4f);
        assertEquals(2.0f, geom.positions[v1 * 3 + 1], 1e-4f);
        assertEquals(0.0f, geom.positions[v1 * 3 + 2], 1e-4f);

        // Generated smooth normal should point along +Z
        for (int v = 0; v < geom.vertexCount; v++) {
            assertEquals(0.0f, geom.normals[v * 3], 1e-4f);
            assertEquals(0.0f, geom.normals[v * 3 + 1], 1e-4f);
            assertEquals(1.0f, geom.normals[v * 3 + 2], 1e-4f);
        }
    }

    @Test
    void deduplicatesVerticesByAttributeValuesAndPreservesDecimalDimensions() throws Exception {
        assertEquals("orbital_07q_246_18.5", DaeMeshLoader.cleanIdentifier("orbital_07q_246_18.5"));
        assertEquals("halo_14x6.25", DaeMeshLoader.cleanIdentifier("halo_14x6.25"));
        assertEquals("zzq_canopy", DaeMeshLoader.cleanIdentifier("zzq_canopy.001"));

        String dae = """
                <?xml version="1.0" encoding="utf-8"?>
                <COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
                  <library_geometries>
                    <geometry id="split-mesh">
                      <mesh>
                        <source id="split-pos">
                          <float_array id="split-pos-arr" count="12">
                            0 0 0  1 0 0  1 1 0  0 1 0
                          </float_array>
                          <technique_common>
                            <accessor source="#split-pos-arr" count="4" stride="3"/>
                          </technique_common>
                        </source>
                        <source id="split-norm">
                          <float_array id="split-norm-arr" count="18">
                            0 0 1  0 0 1  0 0 1  0 0 1  0 0 1  0 0 1
                          </float_array>
                          <technique_common>
                            <accessor source="#split-norm-arr" count="6" stride="3"/>
                          </technique_common>
                        </source>
                        <vertices id="split-verts">
                          <input semantic="POSITION" source="#split-pos"/>
                        </vertices>
                        <triangles count="2" material="mat">
                          <input semantic="VERTEX" source="#split-verts" offset="0"/>
                          <input semantic="NORMAL" source="#split-norm" offset="1"/>
                          <p>0 0  1 1  2 2  0 3  2 4  3 5</p>
                        </triangles>
                      </mesh>
                    </geometry>
                  </library_geometries>
                  <library_visual_scenes>
                    <visual_scene id="Scene">
                      <node id="orbital_07q_246_18_5" name="orbital_07q_246_18.5">
                        <instance_geometry url="#split-mesh"/>
                      </node>
                    </visual_scene>
                  </library_visual_scenes>
                  <scene>
                    <instance_visual_scene url="#Scene"/>
                  </scene>
                </COLLADA>
                """;

        Map<String, DaeMeshLoader.RawGeometry> parsed = PureJavaColladaLoader.parse(
                new ByteArrayInputStream(dae.getBytes(StandardCharsets.UTF_8)), "dedup_ns");
        DaeMeshLoader.RawGeometry geom = parsed.get("dedup_ns:orbital_07q_246_18.5");
        assertNotNull(geom, "Decimal dimension name must be preserved");
        assertFalse(parsed.containsKey("dedup_ns:orbital_07q_246_18"),
                "Decimal dimension suffix must not be stripped as a Blender duplicate suffix");
        assertEquals(6, geom.indexCount);
        assertEquals(4, geom.vertexCount,
                "Corners with different normal indices but identical float attributes must be deduplicated");
    }
}
