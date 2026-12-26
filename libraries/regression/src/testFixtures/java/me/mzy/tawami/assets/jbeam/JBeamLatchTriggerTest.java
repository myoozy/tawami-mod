package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.simulation.physics.CouplerContainer;
import me.mzy.tawami.simulation.physics.LatchTrigger;
import me.mzy.tawami.simulation.physics.PhysicsWorld;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class JBeamLatchTriggerTest {
    @Test
    void triggerTablesResolveActionsAndFollowTheMovingFrame(@TempDir Path assets) throws IOException {
        JsonObject root = JsonParser.parseString("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["bodyLatch", 0, 0, 0], ["flapLatch", 0, 0, 0],
                    ["ref", 0, 0, 1], ["side", 1, 0, 1], ["up", 0, 0, 2]
                  ],
                  "controller": [
                    ["fileName"], ["advancedCouplerControl", {"name":"door"}]
                  ],
                  "door": {
                    "couplerNodes": [
                      ["cid1", "cid2", "couplingStartRadius"], ["bodyLatch", "flapLatch", 0.1]
                    ]
                  },
                  "triggers": [
                    ["id", "idRef:", "idX:", "idY:", "type", "size", "baseTranslation"],
                    ["handle", "ref", "side", "up", "box", {"x":0.2,"y":-0.1,"z":0.05}, {"x":0.2}],
                    ["other", "ref", "side", "up", "sphere", 0.2, {}],
                    ["disabled", "ref", "side", "up", "box", {"x":0.2,"y":0.1,"z":0.1}, {}],
                    ["disabled", "ref", "side", "up", "box", {"x":0,"y":0,"z":0}, {}]
                  ],
                  "triggerEventLinks": [
                    ["triggerId:triggers", "action", "targetEventId:events"],
                    ["handle", "action0", "toggle"], ["other", "action0", "other"],
                    ["disabled", "action0", "toggle"]
                  ],
                  "triggers2": [
                    ["id", "idRef:", "idX:", "idY:", "type", "size"],
                    ["newHandle", "ref", "side", "up", "sphere", 0.1],
                    ["unsupportedHandle", "ref", "side", "up", "sphere", 0.1]
                  ],
                  "triggerEventLinks2": [
                    ["triggerId:triggers2", "triggerInput", "inputAction"],
                    ["newHandle", "action0", "toggle"], ["unsupportedHandle", "action0", "unsupported"]
                  ],
                  "events": [
                    ["id", "title", "desc"],
                    ["toggle", "", "", {"onDown":"controller.getControllerSafe('door').toggleGroup()"}],
                    ["other", "", "", {"onDown":"controller.getControllerSafe('door').toggleGroup(); other()"}]
                  ]
                }
                """).getAsJsonObject();
        Path common = Files.createDirectories(assets.resolve("vehicles/common"));
        Files.writeString(common.resolve("common.interaction.json"), """
                {"fileversion":2,"actions":{
                  "toggle":{"onDown":"controller.getControllerSafe('door').toggleGroup()"},
                  "unsupported":{"onDown":"controller.getControllerSafe('door').toggleGroup()"}
                }}
                """);
        Path model = Files.createDirectories(assets.resolve("vehicles/root"));
        Files.writeString(model.resolve("root.interaction.json"), """
                {"fileversion":2,"actions":{"unsupported":{"onDown":"other()"}}}
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(List.of(assets.toFile()))
                .assembleVehicle("root", Map.of(), Map.of("root", root), vehicle));
        assertEquals(2, vehicle.latchTriggers().size());
        LatchTrigger trigger = vehicle.latchTriggers().getFirst();
        assertEquals("door", trigger.handle().latchGroup());
        assertTrue(vehicle.latchTriggers().getLast().sphere());

        var ref = new Vector3d(5, 6, 7);
        var x = new Vector3d(5, 7, 7);
        var y = new Vector3d(4, 6, 7);
        var start = new Vector3d(4.95, 6.3, 8);
        var ray = new Vector3d(0, 0, -1);
        var volume = trigger.volume(ref, x, y);
        assertEquals(0.875, volume.hitDistance(start, ray, 2.0), 1e-6);
        assertEquals(6.975, volume.corner(6).z(), 1e-6);
        assertEquals(Double.POSITIVE_INFINITY, volume.hitDistance(start, ray, 0.8));
        assertEquals(Double.POSITIVE_INFINITY, volume.hitDistance(new Vector3d(4.95, 6.7, 8), ray, 2.0));

        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        vehicle.queueLatchToggle(trigger);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[0]);
    }

}
