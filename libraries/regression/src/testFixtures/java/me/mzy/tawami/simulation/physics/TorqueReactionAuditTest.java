package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

class TorqueReactionAuditTest {
    @Test
    void reactionNodesFollowEachDeviceInConfiguredOrder() {
        var first = Map.<String, Object>of("torqueReactionNodes:", List.of("west", "east", "upper"));
        var second = Map.<String, Object>of("torqueReactionNodes:", List.of("east", "west", "lower"));
        var result = reactionNodes(List.of(
                new Device("shaft", "ignored", "input", 1, first),
                new Device("torsionReactor", "alpha", "input", 1, first),
                new Device("torsionReactor", "unset", "input", 1, Map.of()),
                new Device("torsionReactor", "beta", "input", 1, second)));
        assertEquals(2, result.size());
        assertArrayEquals(new String[]{"alpha", "west", "east", "upper"}, result.get(0));
        assertArrayEquals(new String[]{"beta", "east", "west", "lower"}, result.get(1));
    }

    private static List<String[]> reactionNodes(List<Device> devices) {
        List<String[]> reactors = new ArrayList<>();
        for (Device device : devices) {
            if (!"torsionReactor".equals(device.type())) continue;
            Object configuredNodes = device.parameters().get("torqueReactionNodes:");
            if (configuredNodes == null) continue;
            if (!(configuredNodes instanceof List<?> names) || names.size() != 3
                    || names.stream().anyMatch(name -> !(name instanceof String))) {
                throw new AssertionError("Invalid reaction nodes on " + device.name());
            }
            reactors.add(new String[]{device.name(), (String) names.get(0),
                    (String) names.get(1), (String) names.get(2)});
        }
        return reactors;
    }
}
