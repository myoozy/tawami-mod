// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/** Independently authored replacement data model; no certification of clean-room provenance. */
public final class BaselinePowertrainConfig {
    private BaselinePowertrainConfig() {}

    public record Device(String type, String name, String inputName, int inputIndex,
                         Map<String, Object> parameters, List<String> inputNotices) {
        public Device {
            parameters = java.util.Collections.unmodifiableMap(new java.util.LinkedHashMap<>(parameters));
            inputNotices = List.copyOf(inputNotices);
        }
        public Device(String type, String name, String inputName, int inputIndex, Map<String, Object> parameters) {
            this(type, name, inputName, inputIndex, parameters, List.of());
        }
    }

    public record Build(List<Drive> drives, List<String> diagnostics, List<String> fallbacks) {
        public Build {
            drives = List.copyOf(drives);
            diagnostics = List.copyOf(diagnostics);
            fallbacks = List.copyOf(fallbacks);
        }
        public Build(List<Drive> drives, List<String> diagnostics) {
            this(drives, diagnostics, List.of());
        }
    }

    public record Drive(Device engine, Device clutch, Device gearbox, List<WheelLink> wheels,
                        List<ReactionLink> reactions, LsdLink lsd, SplitLink split, CenterLink center,
                        List<Device> ranges, List<LsdLink> axles, BranchCarrierLink branchCarrier,
                        List<CouplingLink> couplings) {
        public Drive {
            wheels = List.copyOf(wheels);
            reactions = List.copyOf(reactions);
            ranges = List.copyOf(ranges);
            axles = List.copyOf(axles);
            couplings = List.copyOf(couplings);
        }
        public Drive(Device engine, Device clutch, Device gearbox, List<WheelLink> wheels,
                     List<ReactionLink> reactions, LsdLink lsd, SplitLink split, CenterLink center,
                     List<Device> ranges, List<LsdLink> axles, BranchCarrierLink branchCarrier) {
            this(engine, clutch, gearbox, wheels, reactions, lsd, split, center, ranges, axles, branchCarrier,
                    synthesizeCouplings(wheels, split, center, axles));
        }
        public Drive(Device engine, Device clutch, Device gearbox, List<WheelLink> wheels,
                     List<ReactionLink> reactions, LsdLink lsd, SplitLink split, CenterLink center,
                     List<Device> ranges, List<LsdLink> axles) {
            this(engine, clutch, gearbox, wheels, reactions, lsd, split, center, ranges, axles, null);
        }
        /** Compatibility constructor for the previous canonical record shape. */
        public Drive(Device engine, Device clutch, Device gearbox, List<WheelLink> wheels,
                     List<ReactionLink> reactions, LsdLink lsd, SplitLink split, CenterLink center,
                     List<Device> ranges) {
            this(engine, clutch, gearbox, wheels, reactions, lsd, split, center, ranges,
                    lsd == null ? List.of() : List.of(lsd), null);
        }
        public Drive(Device engine, Device clutch, Device gearbox, List<WheelLink> wheels,
                     List<ReactionLink> reactions, LsdLink lsd, SplitLink split, CenterLink center) {
            this(engine, clutch, gearbox, wheels, reactions, lsd, split, center, List.of());
        }
        public Drive(Device engine, Device clutch, Device gearbox, List<WheelLink> wheels,
                     List<ReactionLink> reactions, LsdLink lsd, SplitLink split) {
            this(engine, clutch, gearbox, wheels, reactions, lsd, split, null, List.of());
        }
        public Drive(Device engine, Device clutch, Device gearbox, List<WheelLink> wheels,
                     List<ReactionLink> reactions, LsdLink lsd) {
            this(engine, clutch, gearbox, wheels, reactions, lsd, null);
        }

        private static List<CouplingLink> synthesizeCouplings(List<WheelLink> wheels, SplitLink split,
                                                              CenterLink center, List<LsdLink> axles) {
            var list = new ArrayList<CouplingLink>();
            if (split != null) {
                list.add(new CouplingLink(split.device(), split.inputRatio(), 1.0,
                        split.firstPrimary(), split.firstSecondary(), wheels.size(), 0.5, true, false));
            } else if (center != null) {
                list.add(new CouplingLink(center.device(), center.carrierRatio(), 1.0,
                        center.firstLeft(), center.firstRight(), wheels.size(), center.leftShare(), false, false));
            }
            for (LsdLink axle : axles) {
                double share = axle.leftLink() < wheels.size() && axle.rightLink() < wheels.size()
                        ? wheels.get(axle.leftLink()).share() + wheels.get(axle.rightLink()).share() : 1.0;
                list.add(new CouplingLink(axle.device(), axle.carrierRatio(), share,
                        axle.leftLink(), axle.rightLink(), axle.rightLink() + 1, 0.5, false, true));
            }
            return list;
        }
    }

    public record WheelLink(int wheelIndex, double ratio, double share, boolean primaryPath) {
        public WheelLink(int wheelIndex, double ratio, double share) {
            this(wheelIndex, ratio, share, true);
        }
    }

    /** General local coupling anywhere in a single-engine driveline tree.
     * Covers two-wheel leaf axles, central/inter-axle differentials, and splitshafts. */
    public record CouplingLink(Device device, double carrierRatio, double carrierShare,
                               int firstStart, int secondStart, int end,
                               double firstWeight, boolean split, boolean leafAxle) {}

    /** Local two-wheel coupling (historical name, also used for viscous axles).
     * Carrier ratio excludes the gearbox; output ratios exclude the carrier reduction. */
    public record LsdLink(Device device, double carrierRatio, int leftLink, int rightLink,
                          double leftRatio, double rightRatio) {}

    /** Primary paths come first; each branch has one symmetric axle and two endpoints.
     * Input ratio excludes the gearbox. Endpoint ratio/share divided by it is the local speed map. */
    public record SplitLink(Device device, double inputRatio, int firstPrimary, int firstSecondary) {}

    /** Weighted carrier coordinate; branch 1 precedes branch 2, each has one symmetric axle. */
    public record CenterLink(Device device, double carrierRatio, int firstLeft, int firstRight,
                             double leftShare) {}

    /** Structural two-branch carrier, including open carriers which have no coupling channel. */
    public record BranchCarrierLink(Device device, double carrierRatio, int firstBranch, int secondBranch,
                                    double firstShare) {}

    /** All torque factors refer to the input side, before this reactor's own reduction.
     * Return shares stay geometric; clutch/coupling factors select the actual branch torque.
     * coveredWheels retains all downstream wheels before splitshaft return-path trimming. */
    public record ReactionLink(Device device, double inputRatio, double inputShare, List<WheelLink> wheels,
                               double couplingInputFactor, double clutchInputFactor, int rangeDepth,
                               List<WheelLink> coveredWheels) {
        public ReactionLink {
            wheels = List.copyOf(wheels);
            coveredWheels = List.copyOf(coveredWheels);
        }
        public ReactionLink(Device device, double inputRatio, double inputShare, List<WheelLink> wheels,
                            double couplingInputFactor, double clutchInputFactor, int rangeDepth) {
            this(device, inputRatio, inputShare, wheels, couplingInputFactor, clutchInputFactor, rangeDepth, wheels);
        }
        public ReactionLink(Device device, double inputRatio, double inputShare, List<WheelLink> wheels,
                            double couplingInputFactor, double clutchInputFactor) {
            this(device, inputRatio, inputShare, wheels, couplingInputFactor, clutchInputFactor, 0, wheels);
        }
        public ReactionLink(Device device, double inputRatio, double inputShare, List<WheelLink> wheels,
                            double couplingInputFactor) {
            this(device, inputRatio, inputShare, wheels, couplingInputFactor, inputRatio * inputShare, 0, wheels);
        }
        public ReactionLink(Device device, double inputRatio, double inputShare, List<WheelLink> wheels) {
            this(device, inputRatio, inputShare, wheels, 0);
        }
    }
}
