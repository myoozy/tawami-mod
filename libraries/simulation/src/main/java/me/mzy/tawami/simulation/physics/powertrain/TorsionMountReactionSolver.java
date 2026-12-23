// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.DriveReactionResponse;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.TorqueReactionSolver;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.ReactionLink;
import java.util.List;

/**
 * Independent torque routing, not a translation of a BeamNG reactor implementation.
 * Wheel counter moments already balance hub actuation. Move the input-side shaft moment
 * from their mounts to the reactor mount with an equal/opposite pair. Consequently the
 * downstream housing retains T_input_vector - T_wheel_vector, including reduction and
 * changes of axis, without creating an additional unbalanced torque on the vehicle.
 * Tawami reactionAxisNodes: supplies an ordered pair of direction locators separately
 * from the three force supports. Without it, retain second mount node minus first as a
 * reported local convention; reactionDirection is an optional sign override, default +1.
 */
public final class TorsionMountReactionSolver {
    private final int rangeDepth;
    public int rangeDepth() { return rangeDepth; }
    private final String deviceName;
    public String deviceName() { return deviceName; }
    private final int[] mount;
    private final int[] axis;
    private final int[][] returns;
    private final double[] fractions;
    private final double clutchInputFactor, direction, couplingInputFactor;

    private TorsionMountReactionSolver(int[] mount, int[] axis, int[][] returns, double[] fractions,
                                      ReactionLink link, double direction) {
        rangeDepth = link.rangeDepth();
        deviceName = link.device().name();
        this.mount = mount; this.axis = axis; this.returns = returns; this.fractions = fractions;
        clutchInputFactor = link.clutchInputFactor(); this.direction = direction;
        couplingInputFactor = link.couplingInputFactor();
    }

    public static TorsionMountReactionSolver build(ReactionLink link, SoftBodyVehicle vehicle, List<String> diagnostics) {
        return build(link, List.of(link), vehicle, diagnostics);
    }

    /** Links are compiler postorder: descendant mounts precede their ancestors. */
    public static TorsionMountReactionSolver build(ReactionLink link, List<ReactionLink> all,
                                                   SoftBodyVehicle vehicle, List<String> diagnostics) {
        Object value = link.device().parameters().get("torqueReactionNodes:");
        if (value == null) return null; // The compiler reports the omitted mount.
        String failure = "reactor '" + link.device().name() + "' mount reaction disabled: ";
        if (!(value instanceof List<?> names) || names.size() != 3) {
            diagnostics.add(failure + "torqueReactionNodes: requires three distinct node names"); return null;
        }
        int[] mount = new int[3];
        for (int i = 0; i < 3; i++) {
            Integer node = vehicle.nodes.nameToIndex.get(names.get(i));
            mount[i] = node == null ? -1 : node;
        }
        Object sign = link.device().parameters().getOrDefault("reactionDirection", 1);
        if (!(sign instanceof Number n) || Math.abs(n.doubleValue()) != 1) {
            diagnostics.add(failure + "reactionDirection requires +1 or -1"); return null;
        }
        if (!usable(vehicle.nodes, mount)) {
            diagnostics.add(failure + "unresolved, duplicate, massless or collinear mount nodes"); return null;
        }
        int[] axis = {mount[0], mount[1]};
        boolean explicitAxis = link.device().parameters().containsKey("reactionAxisNodes:");
        if (explicitAxis) {
            Object axisValue = link.device().parameters().get("reactionAxisNodes:");
            if (!(axisValue instanceof List<?> axisNames) || axisNames.size() != 2) {
                diagnostics.add(failure + "reactionAxisNodes: requires two distinct node names"); return null;
            }
            for (int i = 0; i < 2; i++)
                axis[i] = vehicle.nodes.nameToIndex.getOrDefault(axisNames.get(i), -1);
            if (!usableAxis(vehicle.nodes, axis)) {
                diagnostics.add(failure + "reactionAxisNodes: requires resolved distinct nodes with a finite nonzero direction");
                return null;
            }
        }
        int[][] returns = new int[link.wheels().size()][3];
        double[] fractions = new double[returns.length];
        for (int i = 0; i < returns.length; i++) {
            var wheel = link.wheels().get(i);
            int w = wheel.wheelIndex();
            returns[i][0] = vehicle.wheels.torqueCouplingNode[w];
            returns[i][1] = vehicle.wheels.torqueArmNode[w];
            returns[i][2] = vehicle.wheels.torqueArm2Node[w] >= 0
                    ? vehicle.wheels.torqueArm2Node[w] : vehicle.wheels.node2[w];
            // End this shaft reaction at the nearest downstream reactor, if present.
            // Sending every nested reactor's return to wheels would repeat shaft twist.
            ReactionLink next = null;
            for (ReactionLink candidate : all) {
                if (candidate == link) break;
                if (candidate.device().parameters().containsKey("torqueReactionNodes:")
                        && candidate.wheels().stream().anyMatch(path -> path.wheelIndex() == w)) next = candidate;
            }
            if (next != null) {
                Object target = next.device().parameters().get("torqueReactionNodes:");
                if (!(target instanceof List<?> targetNames) || targetNames.size() != 3) {
                    diagnostics.add(failure + "downstream reactor has invalid mounting nodes"); return null;
                }
                for (int j = 0; j < 3; j++)
                    returns[i][j] = vehicle.nodes.nameToIndex.getOrDefault(targetNames.get(j), -1);
            }
            fractions[i] = wheel.share() / link.inputShare();
            if (!usable(vehicle.nodes, returns[i])) {
                diagnostics.add(failure + "path to wheel '" + vehicle.wheels.name[w] + "' has no usable return support; balanced routing unavailable");
                return null;
            }
        }
        if (!explicitAxis) diagnostics.add("reactor '" + link.device().name()
                + "' uses Tawami inferred reaction axis (first to second torqueReactionNodes: node);"
                + " author reactionAxisNodes: to specify the direction independently");
        return new TorsionMountReactionSolver(mount, axis, returns, fractions, link, n.doubleValue());
    }

    public void apply(NodeContainer nodes, double gearboxRatio, double clutchTorque) {
        apply(nodes, gearboxRatio, clutchTorque, 0);
    }

    public void apply(NodeContainer nodes, double gearboxRatio, double clutchTorque, double couplingTorque) {
        applyInputTorque(nodes, clutchTorque * gearboxRatio * clutchInputFactor + couplingTorque * couplingInputFactor);
    }

    /** Local input moment already assembled from all compiled coupling channels. */
    public void applyInputTorque(NodeContainer nodes, double inputTorque) {
        route(nodes, inputTorque, null, null);
    }

    void predict(NodeContainer nodes, DriveReactionResponse response, double[] row) {
        route(nodes, 1, response, row);
    }

    private void route(NodeContainer nodes, double inputTorque, DriveReactionResponse response, double[] row) {
        // Validate every support before applying either half of the reaction pair.
        if (!usable(nodes, mount) || !usableAxis(nodes, axis)) return;
        for (int[] support : returns) if (!usable(nodes, support)) return;
        double x = (double) nodes.posX[axis[1]] - nodes.posX[axis[0]];
        double y = (double) nodes.posY[axis[1]] - nodes.posY[axis[0]];
        double z = (double) nodes.posZ[axis[1]] - nodes.posZ[axis[0]];
        double length = Math.sqrt(x*x + y*y + z*z);
        // Deliberately excludes this reactor's own reduction and all downstream gearing.
        double torque = inputTorque * direction;
        if (!Float.isFinite((float) torque) || torque == 0) return;
        float tx = (float)(torque*x/length), ty = (float)(torque*y/length), tz = (float)(torque*z/length);
        moment(nodes, mount, -tx, -ty, -tz, response, row);
        for (int i = 0; i < returns.length; i++)
            moment(nodes, returns[i], (float)(tx*fractions[i]), (float)(ty*fractions[i]),
                    (float)(tz*fractions[i]), response, row);
    }

    private static void moment(NodeContainer nodes, int[] support, float x, float y, float z,
                               DriveReactionResponse response, double[] row) {
        if (response == null) TorqueReactionSolver.apply(nodes, support, 0, 3, x, y, z);
        else response.includeMoment(nodes, support, x, y, z, row);
    }

    private static boolean usableAxis(NodeContainer nodes, int[] axis) {
        if (axis[0] == axis[1]) return false;
        for (int node : axis)
            if (node < 0 || node >= nodes.count || !Float.isFinite(nodes.posX[node])
                    || !Float.isFinite(nodes.posY[node]) || !Float.isFinite(nodes.posZ[node])) return false;
        double x = (double) nodes.posX[axis[1]] - nodes.posX[axis[0]];
        double y = (double) nodes.posY[axis[1]] - nodes.posY[axis[0]];
        double z = (double) nodes.posZ[axis[1]] - nodes.posZ[axis[0]];
        return x*x + y*y + z*z > 1e-12;
    }

    private static boolean usable(NodeContainer nodes, int[] support) {
        for (int i = 0; i < 3; i++) {
            int n = support[i];
            if (n < 0 || n >= nodes.count || !(nodes.mass[n] > 0) || !Float.isFinite(nodes.mass[n])
                    || !Float.isFinite(nodes.posX[n]) || !Float.isFinite(nodes.posY[n]) || !Float.isFinite(nodes.posZ[n])) return false;
            for (int j = 0; j < i; j++) if (support[j] == n) return false;
        }
        double ax = nodes.posX[support[1]] - nodes.posX[support[0]],
               ay = nodes.posY[support[1]] - nodes.posY[support[0]],
               az = nodes.posZ[support[1]] - nodes.posZ[support[0]];
        double bx = nodes.posX[support[2]] - nodes.posX[support[0]],
               by = nodes.posY[support[2]] - nodes.posY[support[0]],
               bz = nodes.posZ[support[2]] - nodes.posZ[support[0]];
        double cx = ay*bz-az*by, cy = az*bx-ax*bz, cz = ax*by-ay*bx;
        double a2 = ax*ax+ay*ay+az*az, b2 = bx*bx+by*by+bz*bz;
        return a2 > 1e-12 && b2 > 1e-12 && cx*cx+cy*cy+cz*cz > 1e-8*a2*b2;
    }
}
