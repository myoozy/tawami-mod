// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.List;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;

/** Setup-only local coordinates shared by dry and hydraulic compiled networks.
 * The same map defines slip and negative-transpose wheel torque; mounts use the
 * compiler's input-side coordinate, excluding downstream gearing. */
record LocalCouplingMap(Device device, CouplingLink coupling, LsdLink axle, boolean central, boolean split,
                        double ratedRatio, double[] wheels) {
    static List<LocalCouplingMap> compile(Drive drive) {
        var result = new ArrayList<LocalCouplingMap>();
        var wheels = drive.wheels();
        for (var c : drive.couplings()) {
            double[] map = new double[wheels.size()];
            for (int i = c.firstStart(); i < c.end(); i++) {
                var wheel = wheels.get(i);
                boolean first = i < c.secondStart();
                if (c.split()) {
                    map[i] = LocalDifferentialMap.split(wheel.ratio(), wheel.share(),
                            c.carrierRatio() * c.carrierShare(), first);
                } else if (c.leafAxle() && c.end() - c.firstStart() == 2 && c.firstWeight() == 0.5) {
                    map[i] = LocalDifferentialMap.axle(wheel.ratio() / c.carrierRatio(), first);
                } else {
                    double weight = first ? c.firstWeight() : 1 - c.firstWeight();
                    map[i] = LocalDifferentialMap.branch(wheel.ratio(), wheel.share(),
                            c.carrierRatio() * c.carrierShare(), weight, first);
                }
            }
            LsdLink matchingAxle = null;
            if (c.leafAxle()) {
                for (var a : drive.axles()) {
                    if (a.device() == c.device()) { matchingAxle = a; break; }
                }
            }
            boolean central = !c.split() && !c.leafAxle();
            result.add(new LocalCouplingMap(c.device(), c, matchingAxle, central, c.split(),
                    c.carrierRatio(), map));
        }
        return result;
    }

    double reactionFactor(ReactionLink reaction, List<WheelLink> endpoints) {
        boolean hasFirst = false, hasSecond = false;
        for (int i = coupling.firstStart(); i < coupling.end(); i++) {
            int wheelIndex = endpoints.get(i).wheelIndex();
            boolean present = false;
            for (var rw : reaction.coveredWheels()) {
                if (rw.wheelIndex() == wheelIndex) { present = true; break; }
            }
            if (present) {
                if (i < coupling.secondStart()) hasFirst = true;
                else hasSecond = true;
            }
        }
        if (hasFirst == hasSecond) return 0;
        double branchWeight = coupling.split() ? 1.0 : (hasFirst ? coupling.firstWeight() : 1.0 - coupling.firstWeight());
        double sign = hasFirst ? -1.0 : 1.0;
        return sign * reaction.inputRatio() * reaction.inputShare()
                / (coupling.carrierRatio() * coupling.carrierShare() * branchWeight);
    }
}
