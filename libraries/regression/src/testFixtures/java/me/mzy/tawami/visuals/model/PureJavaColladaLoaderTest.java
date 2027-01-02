package me.mzy.tawami.visuals.model;

import org.junit.jupiter.api.Test;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

class PureJavaColladaLoaderTest {

    @Test
    void suffixedDuplicateNodeDoesNotOverwriteExactNodeName() throws Exception {
        String dae = """
                <?xml version="1.0" encoding="utf-8"?>
                <COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
                  <library_geometries>
                    <geometry id="big-mesh">
                      <mesh>
                        <source id="big-pos">
                          <float_array id="big-pos-array" count="12">0 0 0 1 0 0 0 1 0 1 1 0</float_array>
                          <technique_common>
                            <accessor source="#big-pos-array" count="4" stride="3">
                              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
                            </accessor>
                          </technique_common>
                        </source>
                        <vertices id="big-verts"><input semantic="POSITION" source="#big-pos"/></vertices>
                        <triangles material="primary_mat" count="2">
                          <input semantic="VERTEX" source="#big-verts" offset="0"/>
                          <p>0 1 2 1 3 2</p>
                        </triangles>
                      </mesh>
                    </geometry>
                    <geometry id="small-mesh">
                      <mesh>
                        <source id="small-pos">
                          <float_array id="small-pos-array" count="9">0 0 0 1 0 0 0 1 0</float_array>
                          <technique_common>
                            <accessor source="#small-pos-array" count="3" stride="3">
                              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
                            </accessor>
                          </technique_common>
                        </source>
                        <vertices id="small-verts"><input semantic="POSITION" source="#small-pos"/></vertices>
                        <triangles material="clip_mat" count="1">
                          <input semantic="VERTEX" source="#small-verts" offset="0"/>
                          <p>0 1 2</p>
                        </triangles>
                      </mesh>
                    </geometry>
                  </library_geometries>
                  <library_visual_scenes>
                    <visual_scene id="Scene">
                      <node id="panel_front" name="panel_front" type="NODE">
                        <instance_geometry url="#big-mesh"/>
                      </node>
                      <node id="panel_front_003" name="panel_front.003" type="NODE">
                        <instance_geometry url="#small-mesh"/>
                      </node>
                      <node id="trim_clip_002" name="trim_clip.002" type="NODE">
                        <instance_geometry url="#small-mesh"/>
                      </node>
                    </visual_scene>
                  </library_visual_scenes>
                  <scene><instance_visual_scene url="#Scene"/></scene>
                </COLLADA>
                """;

        Map<String, DaeMeshLoader.RawGeometry> parsed = PureJavaColladaLoader.parse(
                new ByteArrayInputStream(dae.getBytes(StandardCharsets.UTF_8)), "synthetic_ns");

        DaeMeshLoader.RawGeometry exact = parsed.get("synthetic_ns:panel_front");
        DaeMeshLoader.RawGeometry suffixed = parsed.get("synthetic_ns:panel_front.003");
        DaeMeshLoader.RawGeometry standaloneAlias = parsed.get("synthetic_ns:trim_clip");

        assertNotNull(exact);
        assertEquals(6, exact.indexCount, "Exact-named mesh must not be clobbered by a later .003 node");
        assertEquals("primary_mat", exact.subMeshes.getFirst().materialName);

        assertNotNull(suffixed);
        assertEquals(3, suffixed.indexCount, "Suffixed node remains addressable by its raw name");
        assertEquals("clip_mat", suffixed.subMeshes.getFirst().materialName);

        assertNotNull(standaloneAlias);
        assertEquals(3, standaloneAlias.indexCount, "Standalone suffixed node still aliases to its cleaned name");
    }
}
