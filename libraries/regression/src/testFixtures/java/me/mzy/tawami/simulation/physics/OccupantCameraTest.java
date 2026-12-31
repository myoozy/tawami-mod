package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class OccupantCameraTest {
    @Test
    void excludesOccupantBodiesAndSelectsNestedRightHandDriver() {
        SoftBodyVehicle vehicle = assemble(true, true);
        assertEquals(4, vehicle.nodes.count); // three seat nodes plus the old hood camera
        assertEquals(0, vehicle.normalBeams.count);
        assertEquals(0, vehicle.triangles.count);
        assertEquals(0, vehicle.flexbodies.meshCount);
        assertEquals(0, vehicle.props.count);
        assertFalse(vehicle.nodes.nameToIndex.containsKey("dummy"));
        assertNotNull(vehicle.cameras.seatDriver());
        float[] eye = new float[3];
        assertTrue(vehicle.resolveRiderAnchor(eye));
        // Seat's local (0,0,1) rotated 90 degrees around X, then moved (2,3,4),
        // then converted from JBeam (x,y,z) to Minecraft (x,z,-y).
        assertArrayEquals(new float[]{2, 4, -2}, eye, 1e-5f);

        // A rigid quarter turn around world Y plus translation follows the real seat.
        for (int n = 0; n < 3; n++) {
            float x = vehicle.nodes.posX[n], z = vehicle.nodes.posZ[n];
            vehicle.nodes.posX[n] = -z + 10;
            vehicle.nodes.posZ[n] = x + 20;
            vehicle.nodes.posY[n] += 5;
        }
        assertTrue(vehicle.resolveRiderAnchor(eye));
        assertArrayEquals(new float[]{12, 9, 22}, eye, 1e-5f);

        // Degenerate seat geometry falls back to an authored legacy driver node.
        vehicle.cameras.addInternal("driver", 3, 55);
        vehicle.nodes.posX[1] = vehicle.nodes.posX[0];
        vehicle.nodes.posY[1] = vehicle.nodes.posY[0];
        vehicle.nodes.posZ[1] = vehicle.nodes.posZ[0];
        assertTrue(vehicle.resolveRiderAnchor(eye));
        assertArrayEquals(new float[]{0, 1, 0}, eye, 1e-5f);
        vehicle.clear();
        assertNull(vehicle.cameras.seatDriver());
    }

    @Test
    void missingSupportsOrAbsentOccupantKeepLegacyCamera() {
        for (SoftBodyVehicle vehicle : List.of(assemble(false, true), assemble(true, false))) {
            assertNull(vehicle.cameras.seatDriver());
            assertEquals("hood", vehicle.cameras.preferredInternal().type());
            assertEquals(4, vehicle.nodes.count);
        }
    }

    @Test
    void numberedSlotFramesReplaceMatchingParentOperations() {
        JsonObject root = json("""
                {"nodes":[["id","posX","posY","posZ"],["a",0,0,0],["b",1,0,0],["c",0,1,0]],
                 "slots2":[["name","default"],["seatSlot","seat",{
                   "nodeMove":{"x":100},"nodeRotate1":{"z":90}}]]}
                """);
        JsonObject seat = json("""
                {"slots2":[["name","default"],["personSlot","person",{
                  "nodeMove":{"x":2},"nodeMove2":{"y":3},
                  "variables":{"$isDriver":"LHD","$occupant_attachnodeFL":"a",
                   "$occupant_attachnodeFR":"b","$occupant_attachnodeRL":"c"}}]]}
                """);
        JsonObject person = json("""
                {"slotType":"seat_occupant","camerasInternal":[
                 ["type","x","y","z","fov"],["occupant.test",1,0,0,55]]}
                """);
        var vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(),
                Map.of("root", root, "seat", seat, "person", person), vehicle));
        float[] eye = new float[3];
        assertTrue(vehicle.resolveRiderAnchor(eye));
        // The child's x=2 replaces x=100. The rotated local y=3 contributes -3 on world X.
        assertArrayEquals(new float[]{-1, 0, -1}, eye, 1e-5f);
    }



    private static SoftBodyVehicle assemble(boolean supports, boolean occupant) {
        JsonObject root = json("""
                {"nodes":[["id","posX","posY","posZ"],["a",0,0,0],["b",1,0,0],["c",0,1,0]],
                 "camerasInternal":[["type","x","y","z","fov"],["hood",0,0,1,65]],
                 "slots2":[["name","allowTypes","denyTypes","default","description"],
                  ["passenger",[],[],"seat","Passenger",{"variables":{"$isDriver":"", "$seatID":"FL"}}],
                  ["driver",[],[],"seat","Driver",{"variables":{"$isDriver":"RHD", "$seatID":"FR"}}]]}
                """);
        JsonObject seat = json("""
                {"slots2":[["name","default"],["occupant","person",{
                 "nodeMove":{"x":2,"y":3,"z":4},"nodeRotate1":{"x":90},
                 "variables":{"$occupant_attachnodeFL":"a","$occupant_attachnodeFR":"b","$occupant_attachnodeRL":"c"}}]]}
                """);
        if (!supports) seat.getAsJsonArray("slots2").get(1).getAsJsonArray().get(2).getAsJsonObject()
                .getAsJsonObject("variables").addProperty("$occupant_attachnodeFL", "missing");
        JsonObject person = json("""
                {"slotType":"seat_occupant",
                 "nodes":[["id","posX","posY","posZ"],["dummy",0,0,0]],
                 "beams":[["id1:","id2:"],["dummy","a"]],
                 "triangles":[["id1:","id2:","id3:"],["a","b","dummy"]],
                 "flexbodies":[["mesh","[group]:"],["dummy_mesh",[]]],
                 "props":[["func","mesh"],["nop","dummy_head"]],
                 "camerasInternal":[["type","x","y","z","fov"],["$='occupant.'..$seatID",0,0,1,55]]}
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", occupant ? Map.of() : Map.of("occupant", "none"),
                Map.of("root", root, "seat", seat, "person", person), vehicle));
        return vehicle;
    }

    @Test
    void sharedSeatNamesAreLocalToEachSlot() {
        JsonObject root = json("""
                {"slots":[["type","default"],
                  ["left","seat",{"variables":{"$seatID":"L"}}],
                  ["right","seat",{"variables":{"$seatID":"R"}}]]}
                """);
        JsonObject seat = json("""
                {"nodes":[["id","posX","posY","posZ"],{"group":"$='seat_'..$seatID"},
                          ["$='base_'..$seatID",0,0,0],["$='top_'..$seatID",0,0,1]],
                 "beams":[["id1:","id2:"],["$='base_'..$seatID","$='top_'..$seatID"]],
                 "flexbodies":[["mesh","[group]:"],["bucket",["$='seat_'..$seatID"]]]}
                """);
        JsonObject original = seat.deepCopy();
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(),
                Map.of("root", root, "seat", seat), vehicle));
        assertEquals(original, seat);
        assertEquals(2, vehicle.normalBeams.count);
        for (String side : List.of("L", "R")) {
            assertTrue(vehicle.nodes.nameToIndex.containsKey("base_" + side));
            assertTrue(java.util.Arrays.asList(vehicle.flexbodies.targetGroups).contains(List.of("seat_" + side)));
        }
    }



    private static JsonObject json(String text) { return JsonParser.parseString(text).getAsJsonObject(); }
}
