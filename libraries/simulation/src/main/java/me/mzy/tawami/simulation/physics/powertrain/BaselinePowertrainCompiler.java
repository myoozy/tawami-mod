// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

import me.mzy.tawami.simulation.physics.WheelContainer;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;

/**
 * Independently authored replacement using ordinary adjacency traversal.
 * Supported subset: one combustion engine, input coupling and gearbox per drive,
 * followed by ideal shafts and differential couplings, one symmetric axle or a
 * primary-through splitshaft / central differential with two symmetric axles and four wheels.
 * Central coupling uses a weighted carrier, not primary-through input.
 * Engine inputName="dummy" on port 0
 * is an assumed root convention; shaft connectedWheel is an assumed wheelName alias.
 * An omitted differentialType means open
 * in this implementation. Ratios multiply; each of two differential ports receives half
 * the input torque. This is an explicit approximation, not complete JBeam compatibility.
 * Supplemental fields are preserved and reported as unmodeled. Unsupported core devices,
 * drive modes, malformed values and unresolved modifiers still disable their drive.
 */
public final class BaselinePowertrainCompiler {
    private BaselinePowertrainCompiler() {}

    /**
     * Controls whether non-fatal unmodeled features reject the drive (STRICT) or apply
     * explicit, non-silent project fallbacks (DIAGNOSED_FALLBACK).
     * Malformed numbers, cycles, missing wheels, port conflicts, and broken structure
     * are always rejected under both policies.
     */
    public enum CompilePolicy {
        STRICT,
        DIAGNOSED_FALLBACK
    }

    /** Project fallback rotor inertia (kg*m^2) when an electricMotor omits inertia under DIAGNOSED_FALLBACK. */
    static final double FALLBACK_MOTOR_INERTIA = 0.1;

    private static final Map<String, Set<String>> FIELDS = Map.ofEntries(
            Map.entry("electricMotor", Set.of("inertia", "maxRPM", "torque", "friction", "dynamicFriction")),
            Map.entry("combustionEngine", Set.of("inertia", "idleRPM", "maxRPM", "torque", "friction",
                    "dynamicFriction", "starterTorque", "starterMaxRPM", "starterSpinupTime", "crankingRPM", "revLimiterType", "numberOfOutputPorts")),
            Map.entry("compressor", Set.of("energyStorage", "pumpDisplacement")),
            Map.entry("hydraulicPump", Set.of("pumpLoopEvent", "pumpSoundVolume", "pumpLoopNode", "pumpType",
                    "pumpMaxDisplacement", "pumpWorkingPressure", "reliefOpeningPressure", "reliefPressureRange",
                    "gearRatio", "accumulatorMaxVolume", "reliefValveArea", "hydraulicPTOConsumerCouplerNodeNames")),
            Map.entry("frictionClutch", Set.of("clutchTorque", "clutchStiffness", "clutchDampingRatio")),
            Map.entry("manualGearbox", Set.of("gearRatios")),
            Map.entry("sequentialGearbox", Set.of("gearRatios")),
            Map.entry("dctGearbox", Set.of("gearRatios", "additionalEngineInertia", "tawamiClutchTime", "clutchTorque", "clutchStiffness", "clutchDampingRatio")),
            Map.entry("automaticGearbox", Set.of("gearRatios")),
            Map.entry("cvtGearbox", Set.of("gearRatios", "minGearRatio", "maxGearRatio", "tawamiCvtAutomatic", "tawamiCvtLowRPM", "tawamiCvtHighRPM", "tawamiRatioIncreaseRate", "tawamiRatioDecreaseRate")),
            Map.entry("centrifugalClutch", Set.of("engageRPMStart", "engageRPMEnd", "lockTorque", "clutchStiffness", "clutchDampingRatio", "additionalEngineInertia")),
            Map.entry("torqueConverter", Set.of("converterDiameter", "converterStiffness", "stallTorqueRatio", "couplingAVRatio", "converterTorque", "lockupClutchTorque", "additionalEngineInertia")),
            Map.entry("rangeBox", Set.of("gearRatios")),
            Map.entry("shaft", Set.of("gearRatio", "wheelName", "connectedWheel", "outputPortOverride")),
            Map.entry("multiShaft", Set.of("gearRatio", "numberOfOutputPorts")),
            Map.entry("torsionReactor", Set.of("gearRatio", "torqueReactionNodes:", "reactionAxisNodes:", "reactionDirection", "outputPortOverride")),
            Map.entry("differential", Set.of("gearRatio", "differentialType", "diffType", "diffTorqueSplit", "lsdPreload", "lsdLockCoef", "lsdRevLockCoef", "viscousCoef", "viscousTorque", "viscousExponent", "lockTorque", "activeLockTorque", "tawamiLockTorque")),
            Map.entry("splitShaft", Set.of("splitType", "primaryOutputID", "lockTorque", "viscousCoef", "viscousTorque", "defaultClutchRatio")),
            Map.entry("wheel", Set.of("wheelName")));

    public static Build compile(List<Device> devices, WheelContainer wheels) {
        return compile(devices, wheels, CompilePolicy.STRICT);
    }

    public static Build compile(List<Device> devices, WheelContainer wheels, CompilePolicy policy) {
        CompilePolicy effectivePolicy = policy == null ? CompilePolicy.STRICT : policy;
        List<String> fallbacks = new ArrayList<>();
        if (effectivePolicy == CompilePolicy.DIAGNOSED_FALLBACK) {
            devices = applyDeviceFallbacks(devices, fallbacks);
        }
        Build build = compileStrict(devices, wheels, effectivePolicy, fallbacks);
        if (effectivePolicy == CompilePolicy.DIAGNOSED_FALLBACK && !fallbacks.isEmpty()) {
            List<String> combined = new ArrayList<>(fallbacks);
            combined.addAll(build.diagnostics());
            return new Build(build.drives(), combined, fallbacks);
        }
        return build;
    }

    private static List<Device> applyDeviceFallbacks(List<Device> input, List<String> fallbacks) {
        List<Device> adjusted = new ArrayList<>(input.size());
        for (Device device : input) {
            Map<String, Object> params = device.parameters();
            boolean hasError = params.keySet().stream().anyMatch(k -> k.startsWith("!"));
            if ("hydrodynamicRetarder".equals(device.type()) && !hasError) {
                Map<String, Object> shaftParams = new LinkedHashMap<>();
                Object rawRatio = params.get("gearRatio");
                if (rawRatio instanceof Number n && Double.isFinite(n.doubleValue()) && n.doubleValue() > 0) {
                    shaftParams.put("gearRatio", n.doubleValue());
                } else {
                    shaftParams.put("gearRatio", 1.0);
                }
                fallbacks.add("[fallback] " + device.name()
                        + ": unsupported hydrodynamicRetarder downgraded to pass-through shaft (retarder braking not modeled)");
                adjusted.add(new Device("shaft", device.name(), device.inputName(), device.inputIndex(),
                        shaftParams, device.inputNotices()));
                continue;
            }
            Map<String, Object> next = null;
            if ("electricMotor".equals(device.type()) && !params.containsKey("inertia")) {
                next = new LinkedHashMap<>(params);
                next.put("inertia", FALLBACK_MOTOR_INERTIA);
                fallbacks.add("[fallback] " + device.name()
                        + ": omitted electricMotor inertia defaulted to " + FALLBACK_MOTOR_INERTIA + " kg*m^2 (Tawami fallback policy)");
            }
            if ("differential".equals(device.type())) {
                for (String key : List.of("diffType", "differentialType")) {
                    Object raw = params.get(key);
                    if (raw instanceof String mode && modeName(mode) == null) {
                        if (next == null) next = new LinkedHashMap<>(params);
                        next.put(key, "open");
                        fallbacks.add("[fallback] " + device.name()
                                + ": unsupported differential mode '" + mode + "' downgraded to open");
                    }
                }
            }
            adjusted.add(next == null ? device : new Device(device.type(), device.name(),
                    device.inputName(), device.inputIndex(), next, device.inputNotices()));
        }
        return adjusted;
    }

    private static Build compileStrict(List<Device> devices, WheelContainer wheels,
                                       CompilePolicy policy, List<String> fallbacks) {
        devices = devices.stream().map(d -> EngineAuxiliaryPolicy.naturallyAspirated(d).device()).toList();
        List<String> diagnostics = new ArrayList<>();
        if (policy == CompilePolicy.DIAGNOSED_FALLBACK) {
            devices = resolveDuplicateDevicesByConnectivity(devices, fallbacks);
        }
        Set<String> declaredNames = new HashSet<>();
        for (Device d : devices) if (d.name() != null && !d.name().isBlank()) declaredNames.add(d.name());
        Map<String, Device> names = new LinkedHashMap<>();
        // Ambiguous identifiers prevent any trustworthy connectivity reconstruction.
        for (Device device : devices) {
            if (device.name() == null || device.name().isBlank()) {
                diagnostics.add("Powertrain disabled: missing or duplicate device name '" + device.name() + "'. Give every device a unique name.");
            } else {
                Device existing = names.putIfAbsent(device.name(), device);
                if (existing != null) {
                    String extra = "";
                    if (!existing.inputNotices().isEmpty() || !device.inputNotices().isEmpty()) {
                        extra = " notices=[existing:" + existing.inputNotices() + "; duplicate:" + device.inputNotices() + "]";
                    }
                    String present = " inputPresent=[existing=" + (rootInput(existing) || declaredNames.contains(existing.inputName()))
                            + ", duplicate=" + (rootInput(device) || declaredNames.contains(device.inputName())) + "]";
                    diagnostics.add("Powertrain disabled: missing or duplicate device name '" + device.name()
                            + "'. Give every device a unique name. [existing: " + existing.type() + "<-"
                            + existing.inputName() + "#" + existing.inputIndex()
                            + "; duplicate: " + device.type() + "<-" + device.inputName() + "#" + device.inputIndex() + "]"
                            + present + extra);
                }
            }
        }
        if (!diagnostics.isEmpty()) return new Build(List.of(), diagnostics, fallbacks);
        Map<Device, List<Device>> children = new HashMap<>();
        Map<Device, List<Device>> neighbors = new HashMap<>();
        Map<Device, List<String>> errors = new HashMap<>();
        for (Device device : devices) {
            children.put(device, new ArrayList<>());
            neighbors.put(device, new ArrayList<>());
            errors.put(device, validate(device));
        }
        for (Device device : devices) {
            if (!rootInput(device)) {
                Device parent = names.get(device.inputName());
                if (parent == null) errors.get(device).add("missing input '" + device.inputName() + "'");
                else {
                    children.get(parent).add(device);
                    neighbors.get(parent).add(device);
                    neighbors.get(device).add(parent);
                }
            } else if (!isPrimeMover(device)) errors.get(device).add("only combustionEngine or electricMotor may be an input root");
            if (device.inputIndex() < 0) errors.get(device).add("inputIndex must be a nonnegative integer");
        }
        Set<Device> isolatedAuxiliaries = new HashSet<>();
        for (Device device : devices) {
            boolean knownAux = Set.of("compressor", "hydraulicPump").contains(device.type());
            boolean unknownAuxCandidate = !knownAux && policy == CompilePolicy.DIAGNOSED_FALLBACK
                    && !FIELDS.containsKey(device.type())
                    && device.parameters().keySet().stream().noneMatch(k -> k.startsWith("!"));
            if (!knownAux && !unknownAuxCandidate) continue;
            Device parent = names.get(device.inputName());
            List<Device> siblings = parent == null ? List.of() : children.get(parent);
            long portUses = siblings.stream().filter(s -> s.inputIndex() == device.inputIndex()).count();
            double declaredPorts = parent == null ? 1 : number(parent, "numberOfOutputPorts", 1);
            int ports = Double.isFinite(declaredPorts) && declaredPorts >= 1 && declaredPorts <= Integer.MAX_VALUE
                    && declaredPorts == Math.rint(declaredPorts) ? (int) declaredPorts : 0;
            boolean valid = parent != null && "combustionEngine".equals(parent.type())
                    && device.inputIndex() > 1 && device.inputIndex() <= ports && portUses == 1
                    && children.get(device).isEmpty()
                    && (knownAux ? errors.get(device).isEmpty() : true);
            boolean fallbackAux = !valid && knownAux && policy == CompilePolicy.DIAGNOSED_FALLBACK
                    && parent != null && children.get(device).isEmpty()
                    && device.parameters().keySet().stream().noneMatch(k -> k.startsWith("!"));
            if (valid || fallbackAux) {
                children.get(parent).remove(device);
                neighbors.get(parent).remove(device);
                neighbors.get(device).remove(parent);
                isolatedAuxiliaries.add(device);
                if (fallbackAux) {
                    fallbacks.add("[fallback] " + device.name() + ": terminal " + device.type()
                            + " accessory on '" + parent.name() + "' port " + device.inputIndex()
                            + " isolated (not simulated)");
                } else if ("compressor".equals(device.type()))
                    diagnostics.add(device.name() + ": compressor attachment retained but not simulated; compressor load, compressed-air pressure and pneumatic brakes are not modeled");
                else if ("hydraulicPump".equals(device.type()))
                    diagnostics.add(device.name() + ": hydraulic pump attachment retained but not simulated; pump load, hydraulic pressure and connected actuators are not modeled");
                else {
                    String note = "[fallback] " + device.name() + ": unrecognized terminal engine accessory type '"
                            + device.type() + "' isolated (not simulated)";
                    fallbacks.add(note);
                }
                for (String notice : device.inputNotices()) diagnostics.add(device.name() + ": " + notice);
                if (knownAux) {
                    List<String> unmodeled = new ArrayList<>();
                    collectUnmodeled(device, children, unmodeled);
                    if (!unmodeled.isEmpty())
                        diagnostics.add(device.name() + ": unmodeled accessory configuration retained: " + String.join("; ", unmodeled));
                }
            } else if (knownAux) {
                errors.get(device).add(device.type() + " attachment must be a valid terminal engine accessory on a uniquely occupied declared port >=2; unknown attachment topology disables the drive");
            }
        }
        List<Device> workingDevices = new ArrayList<>(devices);
        if (policy == CompilePolicy.DIAGNOSED_FALLBACK) {
            normalizeFallbackTopology(workingDevices, names, children, neighbors, errors, isolatedAuxiliaries, wheels, fallbacks);
        }
        List<Drive> candidates = new ArrayList<>();
        Set<Device> seen = new HashSet<>();
        for (Device seed : workingDevices) {
            if (seen.contains(seed) || isolatedAuxiliaries.contains(seed)) { seen.add(seed); continue; }
            List<Device> component = new ArrayList<>();
            collect(seed, neighbors, seen, component);
            List<String> failures = new ArrayList<>();
            for (Device device : component)
                for (String error : errors.get(device)) failures.add(device.name() + ": " + error);
            List<Device> engines = component.stream().filter(BaselinePowertrainCompiler::isPrimeMover).toList();
            if (engines.size() != 1) failures.add("connected drive requires exactly one combustionEngine or electricMotor");
            Device engine = engines.size() == 1 ? engines.getFirst() : null;
            List<WheelLink> links = new ArrayList<>();
            List<ReactionLink> reactions = new ArrayList<>();
            List<LsdLink> lsds = new ArrayList<>();
            List<SplitLink> splits = new ArrayList<>();
            List<CenterLink> centers = new ArrayList<>();
            List<BranchCarrierLink> branchCarriers = new ArrayList<>();
            List<CouplingLink> couplings = new ArrayList<>();
            List<Device> ranges = new ArrayList<>();
            Device clutch = null;
            Device gearbox = null;
            if (engine != null && failures.isEmpty()) {
                if (!rootInput(engine)) failures.add("engine must be a root (cycle or shared engine input)");
                List<Device> engineOutputs = children.get(engine);
                boolean electric = "electricMotor".equals(engine.type());
                if (electric) {
                    // Internal R/N/D selector and finite coupling, outside the authored graph.
                    clutch = new Device("motorCoupling", engine.name(), engine.name(), 1, Map.of());
                    gearbox = new Device("motorSelector", engine.name(), engine.name(), 1,
                            Map.of("gearRatios", List.of(-1, 0, 1)));
                } else if (engineOutputs.size() == 1 && "dctGearbox".equals(engineOutputs.getFirst().type())
                        && engineOutputs.getFirst().inputIndex() == 1) {
                    gearbox = engineOutputs.getFirst(); clutch = gearbox;
                } else {
                    if (engineOutputs.size() == 1 && Set.of("frictionClutch","centrifugalClutch","torqueConverter").contains(engineOutputs.getFirst().type())
                            && engineOutputs.getFirst().inputIndex() == 1) clutch = engineOutputs.getFirst();
                    else failures.add("engine requires a supported input coupling or direct dctGearbox on port 1");
                }
                if (clutch != null && gearbox == null) {
                    List<Device> boxes = children.get(clutch);
                    if (boxes.size() == 1 && Set.of("manualGearbox", "sequentialGearbox", "automaticGearbox", "cvtGearbox").contains(boxes.getFirst().type())
                            && boxes.getFirst().inputIndex() == 1) gearbox = boxes.getFirst();
                    else failures.add("input coupling requires one supported gearbox on port 1");
                }
                if (gearbox != null) {
                    List<Device> outputs = electric ? engineOutputs : children.get(gearbox);
                    if (outputs.size() != 1) failures.add("manualGearbox requires exactly one output on port 1");
                    else if (outputs.getFirst().inputIndex() != 1) failures.add("manualGearbox output must use port 1");
                    else {
                        Device cursor = outputs.getFirst();
                        Set<Device> trunk = new HashSet<>();
                        while (trunk.add(cursor) && Set.of("shaft", "torsionReactor", "rangeBox").contains(cursor.type())) {
                            if ("rangeBox".equals(cursor.type())) ranges.add(cursor);
                            List<Device> next = children.get(cursor);
                            if (next.size() != 1) break;
                            cursor = next.getFirst();
                        }
                        for (Device part : component) if ("rangeBox".equals(part.type()) && !ranges.contains(part))
                            failures.add(part.name() + " rangeBox must be on the common trunk before axle branching");
                        walk(outputs.getFirst(), 1, 1, true, children, wheels, new HashSet<>(), links, reactions,
                                lsds, splits, centers, branchCarriers, couplings, failures);
                    }
                }
            }
            if (failures.isEmpty() && links.isEmpty()) failures.add("drive has no wheel outputs");
            boolean classicLayout = links.size() <= 4 && splits.size() <= 1 && centers.size() <= 1
                    && branchCarriers.size() <= 1 && !(splits.size() == 1 && centers.size() == 1)
                    && couplings.size() == splits.size() + centers.size() + lsds.size();
            LsdLink lsd = classicLayout && centers.isEmpty() && splits.isEmpty() && branchCarriers.isEmpty() && lsds.size() == 1 ? lsds.getFirst() : null;
            SplitLink split = classicLayout && splits.size() == 1 ? splits.getFirst() : null;
            CenterLink center = classicLayout && centers.size() == 1 ? centers.getFirst() : null;
            BranchCarrierLink branchCarrier = classicLayout && branchCarriers.size() == 1 ? branchCarriers.getFirst() : null;

            int mainChannels = gearbox != null && "dctGearbox".equals(gearbox.type()) ? 2
                    : clutch != null && "torqueConverter".equals(clutch.type()) ? 2 : 1;
            if (mainChannels + couplings.size() > JointCouplingSolver.MAX_CHANNELS)
                failures.add("driveline requires " + (mainChannels + couplings.size())
                        + " coupled channels (maximum " + JointCouplingSolver.MAX_CHANNELS + ")");
            boolean hasBranchLsd = couplings.stream().anyMatch(c -> !c.split() && !c.leafAxle()
                    && "lsd".equals(differentialMode(c.device())));
            boolean allDryBranch = !couplings.isEmpty() && couplings.stream().allMatch(c -> c.split()
                    ? "locked".equals(c.device().parameters().get("splitType"))
                    : Set.of("dually", "locked", "activeLock").contains(differentialMode(c.device())));
            boolean hydraulicNonDryMulti = clutch != null && "torqueConverter".equals(clutch.type())
                    && ((couplings.size() > 1 && !allDryBranch) || hasBranchLsd);
            boolean hasNonlinearBranchViscous = couplings.stream().anyMatch(c -> !c.split() && !c.leafAxle()
                    && "viscous".equals(differentialMode(c.device()))
                    && number(c.device(), "viscousExponent", 1) != 1);
            boolean hasAxleViscous = couplings.stream().anyMatch(c -> c.leafAxle()
                    && "viscous".equals(differentialMode(c.device())));

            if (failures.isEmpty() && policy == CompilePolicy.DIAGNOSED_FALLBACK
                    && (hydraulicNonDryMulti || (hasNonlinearBranchViscous && couplings.size() > 1)
                    || (hasAxleViscous && couplings.size() > 1))) {
                List<Device> downgraded = downgradeUnsupportedCouplings(component, couplings,
                        hydraulicNonDryMulti, hasNonlinearBranchViscous && couplings.size() > 1,
                        hasAxleViscous && couplings.size() > 1, fallbacks);
                if (downgraded != null) {
                    Build retry = compileStrict(downgraded, wheels, CompilePolicy.STRICT, fallbacks);
                    candidates.addAll(retry.drives());
                    diagnostics.addAll(retry.diagnostics());
                    continue;
                }
            }
            if (clutch != null && "torqueConverter".equals(clutch.type()) && couplings.size() > 1 && !allDryBranch)
                failures.add("torqueConverter multi-coupling requires an open/locked carrier or locked splitshaft with finite dry axle locks");
            if (clutch != null && "torqueConverter".equals(clutch.type()) && hasBranchLsd)
                failures.add("torqueConverter with central LSD is not integrated into the hydraulic solve");
            if (hasNonlinearBranchViscous && couplings.size() > 1)
                failures.add("nonlinear central viscosity with axle couplings is not supported by the current joint solver");
            if (hasAxleViscous && couplings.size() > 1)
                failures.add("axle viscous differential is supported only as one standalone local coupling");
            if (lsd != null && failures.isEmpty()) {
                for (int i = 0; i < reactions.size(); i++) {
                    ReactionLink link = reactions.get(i);
                    boolean left = link.wheels().contains(links.get(lsd.leftLink()));
                    boolean right = link.wheels().contains(links.get(lsd.rightLink()));
                    double factor = (left ? -1 : 0) + (right ? 1 : 0);
                    reactions.set(i, new ReactionLink(link.device(), link.inputRatio(), link.inputShare(),
                            link.wheels(), factor * link.inputRatio() / lsd.carrierRatio()));
                }
            }
            if (split != null && failures.isEmpty()) {
                List<WheelLink> primary = links.subList(split.firstPrimary(), split.firstSecondary());
                for (int i = 0; i < reactions.size(); i++) {
                    ReactionLink link = reactions.get(i);
                    boolean p = link.wheels().stream().anyMatch(primary::contains);
                    boolean s = link.wheels().stream().anyMatch(w -> !primary.contains(w));
                    // A mount upstream of the split returns its input moment along the direct
                    // primary path. Secondary branch mounts carry lambda, never a fixed torque share.
                    List<WheelLink> returns = p && s ? link.wheels().stream().filter(primary::contains).toList() : link.wheels();
                    double coupling = p && s ? 0 : (p ? -1 : 1) * link.inputRatio() * link.inputShare() / split.inputRatio();
                    reactions.set(i, new ReactionLink(link.device(), link.inputRatio(), link.inputShare(), returns,
                            coupling, p ? link.inputRatio() * link.inputShare() : 0, link.rangeDepth(), link.coveredWheels()));
                }
            } else if (split == null && couplings.stream().anyMatch(CouplingLink::split) && failures.isEmpty()) {
                for (int i = 0; i < reactions.size(); i++) {
                    ReactionLink link = reactions.get(i);
                    boolean p = link.wheels().stream().anyMatch(WheelLink::primaryPath);
                    boolean s = link.wheels().stream().anyMatch(w -> !w.primaryPath());
                    List<WheelLink> returns = p && s ? link.wheels().stream().filter(WheelLink::primaryPath).toList() : link.wheels();
                    reactions.set(i, new ReactionLink(link.device(), link.inputRatio(), link.inputShare(), returns,
                            0, p ? link.inputRatio() * link.inputShare() : 0, link.rangeDepth(), link.coveredWheels()));
                }
            }
            if (center != null && failures.isEmpty()) {
                List<WheelLink> left = links.subList(center.firstLeft(), center.firstRight());
                for (int i = 0; i < reactions.size(); i++) {
                    ReactionLink link = reactions.get(i);
                    boolean l = link.wheels().stream().anyMatch(left::contains);
                    boolean r = link.wheels().stream().anyMatch(w -> !left.contains(w));
                    double weight = l ? center.leftShare() : 1 - center.leftShare();
                    double factor = l && r ? 0 : (l ? -1 : 1) * link.inputRatio() * link.inputShare()
                            / (center.carrierRatio() * weight);
                    reactions.set(i, new ReactionLink(link.device(), link.inputRatio(), link.inputShare(),
                            link.wheels(), factor));
                }
            }
            if (failures.isEmpty()) {
                double maxRange = 1, minRange = 1;
                for (Device range : ranges) {
                    List<?> values = (List<?>)range.parameters().get("gearRatios");
                    double a = ((Number)values.get(0)).doubleValue(), b = ((Number)values.get(1)).doubleValue();
                    maxRange *= Math.max(a,b); minRange *= Math.min(a,b);
                }
                List<?> gearValues = (List<?>)gearbox.parameters().getOrDefault("gearRatios",List.of(0,1));
                double maximumGear = 0, minimumGear = Double.POSITIVE_INFINITY;
                for (Object value : gearValues) {
                    double magnitude = Math.abs(((Number)value).doubleValue());
                    maximumGear = Math.max(maximumGear,magnitude);
                    if (magnitude != 0) minimumGear = Math.min(minimumGear,magnitude);
                }
                if ("cvtGearbox".equals(gearbox.type())) {
                    maximumGear *= number(gearbox,"maxGearRatio",1);
                    minimumGear *= number(gearbox,"minGearRatio",1);
                }
                maxRange *= maximumGear; minRange *= minimumGear;
                for (WheelLink link : links) if (!Float.isFinite((float)(maxRange * link.ratio()))
                        || (float)(minRange * link.ratio()) == 0) failures.add("transmission ratio product exceeds representable wheel gearing");
            }
            if (failures.isEmpty()) {
                for (int i = 0; i < reactions.size(); i++) {
                    ReactionLink link = reactions.get(i);
                    int depth = 0;
                    Device ancestor = names.get(link.device().inputName());
                    Set<Device> visited = new HashSet<>();
                    while (ancestor != null && visited.add(ancestor)) {
                        if (ranges.contains(ancestor)) depth++;
                        ancestor = names.get(ancestor.inputName());
                    }
                    reactions.set(i, new ReactionLink(link.device(), link.inputRatio(), link.inputShare(),
                            link.wheels(), link.couplingInputFactor(), link.clutchInputFactor(), depth, link.coveredWheels()));
                }
                candidates.add(new Drive(engine, clutch, gearbox, links, reactions, lsd, split, center, ranges, lsds,
                        branchCarrier, couplings));
            }
            else {
                diagnostics.add("Drive '" + seed.name() + "' disabled: " + String.join("; ", failures) + ". Supply the documented baseline subset.");
                // Rejected core values still need their expression failure reason in the setup log.
                for (Device device : component) for (String notice : device.inputNotices())
                    diagnostics.add(device.name() + " input configuration: " + notice);
            }
        }
        // Reject both owners, never let encounter order decide who drives a shared wheel.
        Map<Integer, Integer> owners = new HashMap<>();
        for (Drive drive : candidates) for (WheelLink link : drive.wheels()) owners.merge(link.wheelIndex(), 1, Integer::sum);
        List<Drive> result = new ArrayList<>();
        for (Drive drive : candidates) {
            List<String> sharedWheels = drive.wheels().stream()
                    .filter(link -> owners.get(link.wheelIndex()) > 1)
                    .map(link -> wheels.name[link.wheelIndex()])
                    .distinct()
                    .toList();
            if (!sharedWheels.isEmpty())
                diagnostics.add("Drive '" + drive.engine().name() + "' disabled: a wheel has multiple powertrain paths ("
                        + String.join(", ", sharedWheels) + "). Give each wheel one owner.");
            else result.add(drive);
        }
        for (Drive drive : result) {
            if (!drive.ranges().isEmpty()) diagnostics.add(drive.engine().name()
                    + ": Tawami rangeBox [high,low], initial high; explicit physics-thread setRange command, electricsName controller not integrated");
            if ("sequentialGearbox".equals(drive.gearbox().type())) diagnostics.add(drive.gearbox().name()
                    + ": sequential mechanical ratios; driver controls can use the manual shift assists with a friction clutch");
            if ("dctGearbox".equals(drive.gearbox().type())) diagnostics.add(drive.gearbox().name()
                    + ": Tawami DCT with alternating channels and linear handoff; sport automatic or explicit driver selection;"
                    + " Kelvin/plastic joint model, additionalEngineInertia added at crank");
            if ("automaticGearbox".equals(drive.gearbox().type())) diagnostics.add(drive.gearbox().name()
                    + ": automatic gearbox with sport automatic or explicit driver selection and simplified shift torque reduction");
            if ("cvtGearbox".equals(drive.gearbox().type())) diagnostics.add(drive.gearbox().name()
                    + ": Tawami ideal CVT; own RPM target defaults idle/max engine RPM, ratio slew defaults one authored interval/second;"
                    + " tawamiCvtAutomatic=false enables explicit ratio command; absent direction ratios use [N,D], no inferred reverse");
            if ("centrifugalClutch".equals(drive.clutch().type())) diagnostics.add(drive.clutch().name()
                    + ": Tawami squared-RPM normal-force engagement, explicit start/end thresholds; additionalEngineInertia added at crank; thermal/wear fields not modeled");
            if ("torqueConverter".equals(drive.clutch().type())) diagnostics.add(drive.clutch().name()
                    + ": Tawami passive hydraulic surrogate with documented capacity calibration; distinct pump/turbine/stator moments;"
                    + " driver AT lockup uses turbine speed; explicit setConverterLockup can override; neutral input unloaded (no independent turbine rotor);"
                    + " stator housing moment tracked but body mounting not modeled without a dedicated mount contract");
            if (drive.center() != null && !DifferentialLockPolicy.applies(drive.center().device().parameters())) {
                String mode=differentialMode(drive.center().device());
                diagnostics.add(drive.center().device().name()+": Tawami weighted central "+mode
                        +" differential, diffTorqueSplit is port 1 share (default 0.5);"
                        +("lsd".equals(mode)?" preload/drive/coast friction uses the local joint solve;"
                        :" bounded end-step power-law viscosity, exponent default 1;")
                        +" no upstream numerical compatibility claim");
            }
            if (drive.split() != null) {
                Device d = drive.split().device();
                diagnostics.add(d.name() + ": Tawami primary-through splitshaft; bounded " + d.parameters().get("splitType")
                        + " coupling, no automatic controller or upstream numerical compatibility claim");
                if ("viscous".equals(d.parameters().get("splitType"))) diagnostics.add(d.name()
                        + ": viscousCoef interpreted as N*m/(rad/s), viscousTorque as N*m in local splitshaft coordinates (Tawami policy)");
                if (!d.parameters().containsKey("primaryOutputID")) diagnostics.add(d.name() + ": missing primaryOutputID defaults to 1 (Tawami policy)");
                if (!d.parameters().containsKey("defaultClutchRatio")) diagnostics.add(d.name() + ": missing defaultClutchRatio defaults to 1 (Tawami policy)");
                diagnostics.add(d.name() + ": initial coupling command=" + number(d,"defaultClutchRatio",1)
                        + "; authored zero leaves the secondary axle disconnected until explicitly commanded");
            }
            for (LsdLink axle : drive.axles()) {
                Device device = axle.device();
                if ("dually".equals(differentialMode(device))) diagnostics.add(device.name()
                        + ": dually is modeled by the project as an initially engaged finite Coulomb local lock using lockTorque; the public field does not define this numerical behavior");
                else if (DifferentialLockPolicy.applies(device.parameters())) diagnostics.add(device.name()
                        + ": Tawami finite Coulomb axle lock, activeLock initial release / locked initial full; explicit setDifferentialLockRatio only;"
                        + " missing capacity calibrated from rated base-engine carrier moment, not an upstream default; spring/automatic DSE control not modeled");
                else if ("lsd".equals(differentialMode(device))) diagnostics.add(device.name()
                        + ": symmetric LSD uses Tawami single-transfer capacity, carrier torque and power-sign policy;"
                        + " missing preload/drive coefficient default to zero, missing coast coefficient defaults to drive");
                else if ("viscous".equals(differentialMode(device))) diagnostics.add(device.name()
                        + ": standalone axle power-law viscosity solved in the local joint map; viscousCoef units follow viscousExponent, bounded by viscousTorque");
            }
            if (drive.center() != null && DifferentialLockPolicy.applies(drive.center().device().parameters())) {
                Device device = drive.center().device();
                diagnostics.add(device.name() + ": Tawami finite Coulomb central lock, activeLock initial release / locked initial full; explicit setDifferentialLockRatio only;"
                        + " missing capacity calibrated from rated base-engine carrier moment, not an upstream default; spring/automatic DSE control not modeled");
            }
            if(drive.branchCarrier()!=null) diagnostics.add(drive.branchCarrier().device().name()
                    +": Tawami two-way open branch carrier; its two branch speed maps distribute the ratio/share without an active coupling torque");
            List<String> inputNotices = new ArrayList<>();
            collectInputNotices(drive.engine(), children, inputNotices);
            collectModeNotices(drive.engine(),children,inputNotices);
            if (!inputNotices.isEmpty()) diagnostics.add("Drive '" + drive.engine().name()
                    + "' input configuration: " + String.join("; ", inputNotices));
            List<String> unmodeled = new ArrayList<>();
            collectUnmodeled(drive.engine(), children, unmodeled);
            if (!unmodeled.isEmpty()) diagnostics.add("Drive '" + drive.engine().name()
                    + "' simplified; unmodeled configuration retained: " + String.join("; ", unmodeled));
            if (Set.of("frictionClutch","dctGearbox").contains(drive.clutch().type()) && !drive.clutch().parameters().containsKey("clutchTorque")) diagnostics.add("Drive '"
                    + drive.engine().name() + "': clutch capacity inferred from the authored peak engine torque (Tawami policy)");
        }
        return new Build(result, diagnostics, fallbacks);
    }

    private static List<Device> downgradeUnsupportedCouplings(List<Device> component, List<CouplingLink> couplings,
                                                              boolean hydraulicNonDryMulti, boolean nonlinearBranchMulti,
                                                              boolean axleViscousMulti, List<String> fallbacks) {
        Map<Device, Device> replacements = new HashMap<>();
        for (CouplingLink c : couplings) {
            Device d = c.device();
            String mode = c.split() ? String.valueOf(d.parameters().get("splitType")) : differentialMode(d);
            if (hydraulicNonDryMulti && !c.split() && Set.of("lsd", "viscous").contains(mode)) {
                replacements.put(d, withOpenDiff(d));
                fallbacks.add("[fallback] " + d.name()
                        + ": torqueConverter downstream " + mode + " differential downgraded to open");
            } else if (nonlinearBranchMulti && !c.split() && !c.leafAxle()
                    && "viscous".equals(mode) && number(d, "viscousExponent", 1) != 1) {
                Map<String, Object> next = new LinkedHashMap<>(d.parameters());
                double exp = number(d, "viscousExponent", 1);
                next.put("viscousExponent", 1.0);
                replacements.put(d, new Device(d.type(), d.name(), d.inputName(), d.inputIndex(), next, d.inputNotices()));
                fallbacks.add("[fallback] " + d.name()
                        + ": nonlinear viscousExponent=" + exp + " downgraded to linear (1.0) for multi-channel coupling");
            } else if (axleViscousMulti && c.leafAxle() && "viscous".equals(mode)) {
                replacements.put(d, withOpenDiff(d));
                fallbacks.add("[fallback] " + d.name()
                        + ": viscous axle differential combined with other couplings downgraded to open");
            }
        }
        if (replacements.isEmpty()) return null;
        List<Device> rebuilt = new ArrayList<>(component.size());
        for (Device d : component) rebuilt.add(replacements.getOrDefault(d, d));
        return rebuilt;
    }

    private static Device withOpenDiff(Device d) {
        Map<String, Object> next = new LinkedHashMap<>(d.parameters());
        if (next.containsKey("diffType") || !next.containsKey("differentialType")) next.put("diffType", "open");
        if (next.containsKey("differentialType")) next.put("differentialType", "open");
        return new Device(d.type(), d.name(), d.inputName(), d.inputIndex(), next, d.inputNotices());
    }

    private static void collectInputNotices(Device device, Map<Device, List<Device>> children, List<String> result) {
        for (String notice : device.inputNotices()) result.add(device.name() + ": " + notice);
        for (Device child : children.get(device)) collectInputNotices(child, children, result);
    }
    private static void collectModeNotices(Device device, Map<Device,List<Device>> children, List<String> result) {
        if("combustionEngine".equals(device.type()) && device.parameters().containsKey("revLimiterType")
                && !"soft".equals(device.parameters().get("revLimiterType")) && !"hard".equals(device.parameters().get("revLimiterType")))
            result.add(device.name()+": unsupported revLimiterType="+limiterValueLabel(device.parameters().get("revLimiterType"))+" retained; using project hard limiter fallback");
        for (String key:List.of("diffType","differentialType")) {
            if ("differential".equals(device.type()) && device.parameters().get(key) instanceof List<?> modes && modes.size()>1)
                result.add(device.name()+": authored "+key+" mode list uses first entry as initial static mode (Tawami policy); runtime switching not integrated");
        }
        if ("differential".equals(device.type()) && "open".equals(differentialMode(device))
                && device.parameters().containsKey("diffTorqueSplit")
                && finite(device.parameters().get("diffTorqueSplit"))
                && number(device, "diffTorqueSplit", .5) != .5) {
            result.add(device.name() + ": Tawami weighted open differential, diffTorqueSplit is port 1 share (default 0.5)");
        }
        for (Device child:children.get(device)) collectModeNotices(child,children,result);
    }

    private static void collectUnmodeled(Device device, Map<Device,List<Device>> children, List<String> result) {
        Set<String> modeled = FIELDS.get(device.type());
        List<String> keys = device.parameters().keySet().stream().filter(key -> !modeled.contains(key)
                || (key.startsWith("viscous") && "differential".equals(device.type()) && !"viscous".equals(differentialMode(device)))
                || (key.startsWith("lsd") && "differential".equals(device.type()) && !"lsd".equals(differentialMode(device)))
                || (Set.of("lockTorque","activeLockTorque","tawamiLockTorque").contains(key) && "differential".equals(device.type()) && !DifferentialLockPolicy.applies(device.parameters()))
                || ("splitShaft".equals(device.type()) && ("locked".equals(device.parameters().get("splitType"))
                    ? key.startsWith("viscous") : key.equals("lockTorque"))))
                .sorted().toList();
        if (!keys.isEmpty()) result.add(device.name() + "[" + String.join(",", keys) + "]");
        if ("torsionReactor".equals(device.type()) && !device.parameters().containsKey("torqueReactionNodes:"))
            result.add(device.name() + "[mount reaction not simulated: missing torqueReactionNodes:]");
        for (Device child : children.get(device)) collectUnmodeled(child,children,result);
    }
    private static String limiterValueLabel(Object value) {
        if(value instanceof String s)return "'"+s.substring(0,Math.min(s.length(),80))+"'";
        return value==null?"null":value.getClass().getSimpleName();
    }

    private static void collect(Device device, Map<Device, List<Device>> neighbors, Set<Device> seen, List<Device> result) {
        if (!seen.add(device)) return;
        result.add(device);
        for (Device adjacent : neighbors.get(device)) collect(adjacent, neighbors, seen, result);
    }

    private static Device single(Device parent, String type, Map<Device, List<Device>> children, List<String> failures) {
        List<Device> outputs = children.get(parent);
        if (outputs.size() != 1 || !type.equals(outputs.getFirst().type()) || outputs.getFirst().inputIndex() != 1) {
            failures.add(parent.name() + " requires exactly one " + type + " output on port 1");
            return null;
        }
        return outputs.getFirst();
    }

    private static void walk(Device device, double ratio, double share, boolean primaryPath, Map<Device, List<Device>> children,
                             WheelContainer wheels, Set<Device> seen, List<WheelLink> links,
                             List<ReactionLink> reactions, List<LsdLink> lsds, List<SplitLink> splits,
                             List<CenterLink> centers, List<BranchCarrierLink> branchCarriers,
                             List<CouplingLink> couplings, List<String> failures) {
        if (!seen.add(device)) { failures.add("cycle or shared output at " + device.name()); return; }
        List<Device> outputs = children.get(device);
        double inputRatio = ratio;
        int firstWheel = links.size();
        if (Set.of("shaft","multiShaft","differential","torsionReactor").contains(device.type())) ratio *= number(device, "gearRatio", 1);
        if (!Double.isFinite(ratio) || ratio == 0 || !Float.isFinite((float) ratio) || (float) ratio == 0
                || !Double.isFinite(share) || share <= 0) {
            failures.add("invalid accumulated ratio/share at " + device.name()); return;
        }
        if ("wheel".equals(device.type()) || ("shaft".equals(device.type())
                && (device.parameters().containsKey("wheelName") || device.parameters().containsKey("connectedWheel")))) {
            if (!outputs.isEmpty()) failures.add(device.name() + " wheel endpoint must not have children");
            String name = (String) device.parameters().getOrDefault("wheelName",
                    device.parameters().getOrDefault("connectedWheel", device.name()));
            int found = -1;
            Integer mapped = wheels.nameToIndex.get(name);
            if (mapped != null && mapped >= 0 && mapped < wheels.count) found = mapped;
            for (int index = 0; index < wheels.count; index++) {
                if (name.equals(wheels.name[index])) {
                    if (found != -1 && found != index) { failures.add("ambiguous wheel name '" + name + "'"); return; }
                    found = index;
                }
            }
            if (found == -1) failures.add(device.name() + ": missing wheel '" + name + "' [available: " + formatAvailableWheels(wheels) + "]");
            else links.add(new WheelLink(found, ratio, share, primaryPath));
        } else if (Set.of("shaft", "torsionReactor", "rangeBox").contains(device.type())) {
            int port = outputPort(device);
            if (outputs.size() != 1 || outputs.getFirst().inputIndex() != port) failures.add(device.name() + " ideal connector requires one output on port " + port + " or a wheel endpoint");
            else walk(outputs.getFirst(), ratio, share, primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
        } else if ("multiShaft".equals(device.type())) {
            if (outputs.isEmpty()) { failures.add(device.name() + " multiShaft requires at least one output"); return; }
            int declaredPorts = device.parameters().containsKey("numberOfOutputPorts")
                    ? (int) number(device, "numberOfOutputPorts", 0) : Integer.MAX_VALUE;
            Set<Integer> usedPorts = new HashSet<>();
            for (Device child : outputs) {
                if (child.inputIndex() < 1 || child.inputIndex() > declaredPorts || !usedPorts.add(child.inputIndex())) {
                    failures.add(device.name() + " multiShaft requires distinct positive output ports");
                    return;
                }
            }
            List<Device> sorted = new ArrayList<>(outputs);
            sorted.sort(java.util.Comparator.comparingInt(Device::inputIndex));
            double childShare = share / sorted.size();
            for (Device child : sorted) {
                walk(child, ratio, childShare, primaryPath, children, wheels, seen, links, reactions,
                        lsds, splits, centers, branchCarriers, couplings, failures);
            }
        } else if ("splitShaft".equals(device.type())) {
            if (outputs.size() != 2 || outputs.stream().filter(d -> d.inputIndex() == 1).count() != 1
                    || outputs.stream().filter(d -> d.inputIndex() == 2).count() != 1) {
                failures.add(device.name() + " splitshaft requires exactly ports 1 and 2 (found outputs: " + formatOutputs(outputs) + ")");
                return;
            }
            int primaryPort = (int) number(device, "primaryOutputID", 1);
            Device primary = outputs.stream().filter(d -> d.inputIndex() == primaryPort).findFirst().orElseThrow();
            Device secondary = outputs.stream().filter(d -> d != primary).findFirst().orElseThrow();
            int start = links.size();
            int couplingSlot = couplings.size();
            walk(primary, ratio, share, primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
            int secondaryStart = links.size();
            walk(secondary, ratio, share, false, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
            int end = links.size();
            if (secondaryStart == start || end == secondaryStart) {
                failures.add(device.name() + " splitshaft requires wheel endpoints on both branches");
            } else {
                couplings.add(couplingSlot, new CouplingLink(device, ratio, share, start, secondaryStart, end, 0.5, true, false));
                if (share == 1 && symmetricAxleBranch(primary, children) && symmetricAxleBranch(secondary, children)
                        && secondaryStart == start + 2 && end == start + 4) {
                    splits.add(new SplitLink(device, ratio, start, secondaryStart));
                }
            }
        } else if ("differential".equals(device.type())) {
            if (outputs.size() != 2 || outputs.get(0).inputIndex() + outputs.get(1).inputIndex() != 3
                    || outputs.get(0).inputIndex() == outputs.get(1).inputIndex()
                    || outputs.stream().anyMatch(d -> d.inputIndex() < 1 || d.inputIndex() > 2))
                failures.add(device.name() + " differential requires exactly ports 1 and 2 (found outputs: " + formatOutputs(outputs) + ")");
            else {
                Device left = outputs.get(0).inputIndex() == 1 ? outputs.get(0) : outputs.get(1);
                Device right = outputs.get(0).inputIndex() == 2 ? outputs.get(0) : outputs.get(1);
                String mode = differentialMode(device);
                DifferentialRole role = differentialRole(outputs, children);
                if ("open".equals(mode)) {
                    if (role == DifferentialRole.AXLE) {
                        if (device.parameters().containsKey("diffTorqueSplit")
                                && (!finite(device.parameters().get("diffTorqueSplit")) || number(device, "diffTorqueSplit", 0) != .5)) {
                            failures.add(device.name() + " axle differential supports only symmetric diffTorqueSplit=0.5");
                            return;
                        }
                    } else if (device.parameters().containsKey("diffTorqueSplit")
                            && (!finite(device.parameters().get("diffTorqueSplit"))
                            || number(device, "diffTorqueSplit", 0) <= 0 || number(device, "diffTorqueSplit", 1) >= 1)) {
                        failures.add(device.name() + " central diffTorqueSplit must be finite strictly between 0 and 1");
                        return;
                    }
                    double weight = role == DifferentialRole.AXLE ? .5 : number(device, "diffTorqueSplit", .5);
                    int localCouplings = lsds.size();
                    int start = links.size();
                    walk(left, ratio, share * weight, primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
                    int second = links.size();
                    walk(right, ratio, share * (1 - weight), primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
                    int leftCount = second - start, rightCount = links.size() - second;
                    if (lsds.size() > localCouplings && (leftCount < 2 || rightCount < 2)) {
                        failures.add(device.name() + " open carrier with nested LSD requires at least two wheels per branch");
                    }
                    // Pure open trees already flatten to the ordinary wheel map, at any depth.
                    // A branch descriptor is needed only to admit/route its local couplings.
                    if (role == DifferentialRole.CENTRAL && lsds.size() > localCouplings && second == start + 2 && links.size() == second + 2)
                        branchCarriers.add(new BranchCarrierLink(device, ratio, start, second, weight));
                    return;
                }
                if (role == DifferentialRole.AXLE) {
                    if (device.parameters().containsKey("diffTorqueSplit")
                            && (!finite(device.parameters().get("diffTorqueSplit")) || number(device, "diffTorqueSplit", 0) != .5)) {
                        failures.add(device.name() + " axle differential supports only symmetric diffTorqueSplit=0.5");
                        return;
                    }
                    int leftIndex = links.size();
                    walk(left, ratio, share * .5, primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
                    int rightIndex = links.size();
                    walk(right, ratio, share * .5, primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
                    if (rightIndex != leftIndex + 1 || links.size() != rightIndex + 1)
                        failures.add(device.name() + " LSD requires one wheel per output and no nested differential");
                    else {
                        lsds.add(new LsdLink(device, ratio, leftIndex, rightIndex,
                                links.get(leftIndex).ratio() / ratio, links.get(rightIndex).ratio() / ratio));
                        couplings.add(new CouplingLink(device, ratio, share, leftIndex, rightIndex, rightIndex + 1, 0.5, false, true));
                    }
                } else {
                    String leftErr = wheelSubtreeError(left, children, new HashSet<>());
                    String rightErr = leftErr == null ? wheelSubtreeError(right, children, new HashSet<>()) : null;
                    if (leftErr != null || rightErr != null) {
                        failures.add(device.name() + " differential has unsupported topology for mode " + mode
                                + " (" + (leftErr != null ? "port 1: " + leftErr : "port 2: " + rightErr) + ")");
                        return;
                    }
                    if ("dually".equals(mode)) {
                        failures.add(device.name() + " dually mode is a local two-wheel lock, not a branch-carrier mode");
                        return;
                    }
                    if (device.parameters().containsKey("diffTorqueSplit")
                            && (!finite(device.parameters().get("diffTorqueSplit"))
                            || number(device, "diffTorqueSplit", 0) <= 0 || number(device, "diffTorqueSplit", 1) >= 1)) {
                        failures.add(device.name() + " central diffTorqueSplit must be finite strictly between 0 and 1");
                        return;
                    }
                    if (DifferentialLockPolicy.applies(device.parameters())
                            && device.parameters().containsKey("diffTorqueSplit") && number(device, "diffTorqueSplit", .5) != .5) {
                        failures.add(device.name() + " central lock supports only symmetric diffTorqueSplit=0.5");
                        return;
                    }
                    double weight = number(device, "diffTorqueSplit", .5);
                    int start = links.size();
                    int couplingSlot = couplings.size();
                    walk(left, ratio, share * weight, primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
                    int second = links.size();
                    walk(right, ratio, share * (1 - weight), primaryPath, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, couplings, failures);
                    int end = links.size();
                    if (second == start || end == second) {
                        failures.add(device.name() + " differential has unsupported topology for mode " + mode);
                    } else {
                        couplings.add(couplingSlot, new CouplingLink(device, ratio, share, start, second, end, weight, false, false));
                        if (role == DifferentialRole.CENTRAL && share == 1
                                && symmetricAxleBranch(left, children) && symmetricAxleBranch(right, children)
                                && second == start + 2 && end == start + 4) {
                            centers.add(new CenterLink(device, ratio, start, second, weight));
                        }
                    }
                }
            }
        } else failures.add("unsupported downstream topology at " + device.name());
        if ("torsionReactor".equals(device.type()) && links.size() > firstWheel)
            reactions.add(new ReactionLink(device, inputRatio, share, links.subList(firstWheel, links.size())));
    }

    /** Checks structural port integrity of a downstream wheel subtree before admitting a branch coupling. */
    private static String wheelSubtreeError(Device node, Map<Device, List<Device>> children, Set<Device> seen) {
        if (!seen.add(node)) return "cycle at " + node.name();
        List<Device> outputs = children.get(node);
        if ("wheel".equals(node.type()) || ("shaft".equals(node.type())
                && (node.parameters().containsKey("wheelName") || node.parameters().containsKey("connectedWheel")))) {
            return outputs.isEmpty() ? null : node.name() + " wheel endpoint has downstream outputs [" + formatOutputs(outputs) + "]";
        }
        if (Set.of("shaft", "torsionReactor", "rangeBox").contains(node.type())) {
            int port = outputPort(node);
            if (port < 1 || outputs.size() != 1 || outputs.getFirst().inputIndex() != port) {
                return node.name() + " (" + node.type() + ") expected 1 output on port " + port + " but found [" + formatOutputs(outputs) + "]";
            }
            return wheelSubtreeError(outputs.getFirst(), children, seen);
        }
        if ("multiShaft".equals(node.type())) {
            if (outputs.isEmpty()) return node.name() + " multiShaft has no outputs";
            Set<Integer> ports = new HashSet<>();
            for (Device c : outputs) {
                if (c.inputIndex() < 1 || !ports.add(c.inputIndex()))
                    return node.name() + " multiShaft port conflict [" + formatOutputs(outputs) + "]";
                String err = wheelSubtreeError(c, children, seen);
                if (err != null) return err;
            }
            return null;
        }
        if ("differential".equals(node.type()) || "splitShaft".equals(node.type())) {
            if (outputs.size() != 2 || outputs.get(0).inputIndex() + outputs.get(1).inputIndex() != 3
                    || outputs.get(0).inputIndex() == outputs.get(1).inputIndex()) {
                return node.name() + " (" + node.type() + ") expected ports 1 and 2 but found [" + formatOutputs(outputs) + "]";
            }
            String leftErr = wheelSubtreeError(outputs.get(0), children, seen);
            if (leftErr != null) return leftErr;
            return wheelSubtreeError(outputs.get(1), children, seen);
        }
        return node.name() + " has unsupported downstream type '" + node.type() + "'";
    }

    /**
     * In DIAGNOSED_FALLBACK mode, if a device name is declared multiple times (e.g. variant
     * rows in the same part targeting alternative upstream assemblies) and exactly one
     * declaration is reachable from a prime mover (while all other declarations cannot reach
     * any prime mover even through unresolved duplicates), keep that unique reachable
     * declaration and drop the disconnected variant row(s) with an explicit fallback notice.
     */
    private static List<Device> resolveDuplicateDevicesByConnectivity(List<Device> devices, List<String> fallbacks) {
        Map<String, List<Device>> byName = new LinkedHashMap<>();
        for (Device d : devices) {
            if (d.name() != null && !d.name().isBlank()) {
                byName.computeIfAbsent(d.name(), ignored -> new ArrayList<>()).add(d);
            }
        }
        Set<String> reachable = new HashSet<>();
        for (List<Device> group : byName.values()) {
            if (group.size() == 1) {
                Device d = group.getFirst();
                if (isPrimeMover(d) && rootInput(d) && !hasErrorParameter(d)) {
                    reachable.add(d.name());
                }
            }
        }
        Map<String, Device> resolvedWinners = new HashMap<>();
        boolean progress;
        do {
            progress = false;
            // Propagate confirmed reachability through unique and already-resolved devices.
            boolean grown;
            do {
                grown = false;
                for (Map.Entry<String, List<Device>> entry : byName.entrySet()) {
                    if (reachable.contains(entry.getKey())) continue;
                    List<Device> group = entry.getValue();
                    Device active = group.size() == 1 ? group.getFirst() : resolvedWinners.get(entry.getKey());
                    if (active != null && !hasErrorParameter(active) && reachable.contains(active.inputName())) {
                        reachable.add(entry.getKey());
                        grown = true;
                    }
                }
            } while (grown);

            // Compute optimistic reachability allowing any candidate in still-unresolved groups.
            Set<String> potentiallyReachable = new HashSet<>(reachable);
            boolean potGrown;
            do {
                potGrown = false;
                for (Map.Entry<String, List<Device>> entry : byName.entrySet()) {
                    if (potentiallyReachable.contains(entry.getKey())) continue;
                    Device resolved = resolvedWinners.get(entry.getKey());
                    List<Device> candidates = resolved != null ? List.of(resolved) : entry.getValue();
                    for (Device d : candidates) {
                        if (!hasErrorParameter(d) && (rootInput(d) || potentiallyReachable.contains(d.inputName()))) {
                            potentiallyReachable.add(entry.getKey());
                            potGrown = true;
                            break;
                        }
                    }
                }
            } while (potGrown);

            for (Map.Entry<String, List<Device>> entry : byName.entrySet()) {
                List<Device> group = entry.getValue();
                if (group.size() < 2 || resolvedWinners.containsKey(entry.getKey())) continue;
                if (group.stream().anyMatch(BaselinePowertrainCompiler::hasErrorParameter)) continue;
                List<Device> confirmed = group.stream()
                        .filter(d -> rootInput(d) || reachable.contains(d.inputName()))
                        .toList();
                List<Device> potential = group.stream()
                        .filter(d -> rootInput(d) || potentiallyReachable.contains(d.inputName()))
                        .toList();
                if (confirmed.size() == 1 && potential.size() == 1) {
                    Device winner = confirmed.getFirst();
                    resolvedWinners.put(entry.getKey(), winner);
                    reachable.add(entry.getKey());
                    String droppedInputs = group.stream()
                            .filter(d -> d != winner)
                            .map(Device::inputName)
                            .collect(java.util.stream.Collectors.joining(", "));
                    fallbacks.add("[fallback] " + entry.getKey() + ": duplicate declaration(s) referencing unreachable/absent input(s) ["
                            + droppedInputs + "] dropped; keeping connected declaration from '" + winner.inputName() + "'");
                    progress = true;
                }
            }
        } while (progress);

        if (resolvedWinners.isEmpty()) return devices;
        List<Device> filtered = new ArrayList<>(devices.size());
        for (Device d : devices) {
            Device winner = d.name() == null ? null : resolvedWinners.get(d.name());
            if (winner == null || winner == d) filtered.add(d);
        }
        return filtered;
    }

    private static boolean hasErrorParameter(Device device) {
        return device.parameters().keySet().stream().anyMatch(k -> k.startsWith("!"));
    }

    /**
     * DIAGNOSED_FALLBACK topology normalization:
     * 1) Prune unconnected off-port branches on single-output ideal connectors (shaft/torsionReactor/rangeBox)
     *    when the active output port has a wheel-bearing branch.
     * 2) Prune unloaded dead-end branches on multi-output carriers or shared ports when a wheel sibling exists.
     * 3) Prune redundant shared-port branches whose existing wheel set is already covered by a sibling on the same port.
     * 4) Couple multiple wheel-bearing outputs sharing one downstream port via synthetic 1:1 locked coaxial differentials.
     * 5) Downgrade single-output differentials/splitShafts (e.g. after pruning an unloaded PTO branch) to pass-through shafts.
     */
    private static void normalizeFallbackTopology(List<Device> workingDevices, Map<String, Device> names,
                                                  Map<Device, List<Device>> children, Map<Device, List<Device>> neighbors,
                                                  Map<Device, List<String>> errors, Set<Device> isolatedAuxiliaries,
                                                  WheelContainer wheels, List<String> fallbacks) {
        // Pass A0: Prune unconnected off-port branches on single-output ideal connectors
        // (e.g. an AWD rear driveline left mounted on port 1 of a FWD shaft with outputPortOverride=[2])
        // whenever the active output port has a wheel-bearing branch.
        for (Device parent : List.copyOf(workingDevices)) {
            if (isolatedAuxiliaries.contains(parent) || isPrimeMover(parent)) continue;
            if (!Set.of("shaft", "torsionReactor", "rangeBox").contains(parent.type())) continue;
            if (isWheelEndpointDevice(parent) || !errors.get(parent).isEmpty()) continue;
            int activePort = outputPort(parent);
            if (activePort < 1) continue;
            List<Device> outs = children.get(parent);
            if (outs == null || outs.size() < 2) continue;
            boolean hasActiveWheel = outs.stream()
                    .anyMatch(c -> c.inputIndex() == activePort && containsWheelReference(c, children, new HashSet<>()));
            if (!hasActiveWheel) continue;
            for (Device child : List.copyOf(outs)) {
                if (child.inputIndex() == activePort) continue;
                if (!containsPrimeMover(child, children, new HashSet<>())
                        && !hasSubtreeError(child, children, errors, new HashSet<>())) {
                    pruneSubtree(parent, child, children, neighbors, isolatedAuxiliaries);
                    fallbacks.add("[fallback] " + child.name() + ": unconnected off-port branch on '"
                            + parent.name() + "' port " + child.inputIndex()
                            + " pruned (active output port is " + activePort + ")");
                }
            }
        }

        // Pass A: Fixed-point pruning of unloaded dead-end branches on multi-output/shared-port parents.
        boolean pruned;
        do {
            pruned = false;
            for (Device parent : List.copyOf(workingDevices)) {
                if (isolatedAuxiliaries.contains(parent) || isPrimeMover(parent)) continue;
                List<Device> outs = children.get(parent);
                if (outs == null || outs.size() < 2) continue;
                boolean multiCarrier = Set.of("differential", "splitShaft", "multiShaft").contains(parent.type());
                Map<Integer, Long> portCounts = new HashMap<>();
                for (Device c : outs) portCounts.merge(c.inputIndex(), 1L, Long::sum);
                boolean hasWheelSibling = outs.stream().anyMatch(c -> containsWheelReference(c, children, new HashSet<>()));
                if (!hasWheelSibling) continue;
                for (Device child : List.copyOf(outs)) {
                    boolean sharedPort = portCounts.getOrDefault(child.inputIndex(), 0L) > 1;
                    if (!multiCarrier && !sharedPort) continue;
                    if (!containsWheelReference(child, children, new HashSet<>())
                            && !containsPrimeMover(child, children, new HashSet<>())
                            && !hasSubtreeError(child, children, errors, new HashSet<>())) {
                        pruneSubtree(parent, child, children, neighbors, isolatedAuxiliaries);
                        fallbacks.add("[fallback] " + child.name() + ": unloaded dead-end branch on '"
                                + parent.name() + "' port " + child.inputIndex() + " pruned");
                        pruned = true;
                    }
                }
            }
        } while (pruned);

        // Pass B0: On shared ports, prune any branch whose resolved wheel set is already covered
        // by a more specific sibling on the same port (e.g. single-tire axle alongside a dually sub-diff).
        for (Device parent : List.copyOf(workingDevices)) {
            if (isolatedAuxiliaries.contains(parent) || isPrimeMover(parent)) continue;
            List<Device> outs = children.get(parent);
            if (outs == null || outs.size() < 2) continue;
            Map<Integer, List<Device>> byPort = new LinkedHashMap<>();
            for (Device child : outs) {
                if (child.inputIndex() >= 1) byPort.computeIfAbsent(child.inputIndex(), ignored -> new ArrayList<>()).add(child);
            }
            for (Map.Entry<Integer, List<Device>> group : byPort.entrySet()) {
                int port = group.getKey();
                List<Device> shared = group.getValue();
                if (shared.size() < 2) continue;
                Map<Device, Set<String>> wheelSets = new HashMap<>();
                for (Device c : shared) {
                    Set<String> set = new HashSet<>();
                    collectExistingWheelNames(c, children, wheels, new HashSet<>(), set);
                    wheelSets.put(c, set);
                }
                for (Device candidate : List.copyOf(shared)) {
                    Set<String> cWheels = wheelSets.get(candidate);
                    if (cWheels.isEmpty() || hasSubtreeError(candidate, children, errors, new HashSet<>())) continue;
                    Device cover = null;
                    for (Device other : shared) {
                        if (other == candidate || isolatedAuxiliaries.contains(other)) continue;
                        Set<String> oWheels = wheelSets.get(other);
                        if (oWheels.containsAll(cWheels) && (oWheels.size() > cWheels.size()
                                || (oWheels.size() == cWheels.size() && children.get(other).size() > children.get(candidate).size()))) {
                            cover = other;
                            break;
                        }
                    }
                    if (cover != null) {
                        pruneSubtree(parent, candidate, children, neighbors, isolatedAuxiliaries);
                        fallbacks.add("[fallback] " + candidate.name() + ": redundant shared-port branch on '"
                                + parent.name() + "' port " + port + " covered by '" + cover.name() + "' pruned");
                    }
                }
            }
        }

        // Pass B: Couple multiple wheel-bearing children sharing one output port on a non-prime-mover device.
        int syntheticCounter = 0;
        for (Device parent : List.copyOf(workingDevices)) {
            if (isolatedAuxiliaries.contains(parent) || isPrimeMover(parent)) continue;
            List<Device> outs = children.get(parent);
            if (outs == null || outs.size() < 2) continue;
            Map<Integer, List<Device>> byPort = new LinkedHashMap<>();
            for (Device child : outs) {
                if (child.inputIndex() >= 1) byPort.computeIfAbsent(child.inputIndex(), ignored -> new ArrayList<>()).add(child);
            }
            for (Map.Entry<Integer, List<Device>> group : byPort.entrySet()) {
                int port = group.getKey();
                List<Device> shared = group.getValue();
                if (shared.size() < 2) continue;
                if (shared.stream().anyMatch(c -> !containsWheelReference(c, children, new HashSet<>())
                        || containsPrimeMover(c, children, new HashSet<>())
                        || hasSubtreeError(c, children, errors, new HashSet<>()))) {
                    continue;
                }
                String childList = shared.stream().map(Device::name)
                        .collect(java.util.stream.Collectors.joining(", "));
                // Detach all shared children from parent and chain them through (m - 1) 1:1 locked coaxial differentials.
                for (Device c : shared) {
                    children.get(parent).remove(c);
                    neighbors.get(parent).remove(c);
                    neighbors.get(c).remove(parent);
                }
                Device attachParent = parent;
                int attachPort = port;
                for (int i = 0; i < shared.size() - 1; i++) {
                    String synName;
                    do {
                        synName = "__tawami_coaxial_" + parent.name() + "_p" + port + "_" + (++syntheticCounter);
                    } while (names.containsKey(synName));
                    Device syn = new Device("differential", synName, attachParent.name(), attachPort,
                            Map.of("gearRatio", 1.0, "diffType", "locked"));
                    workingDevices.add(syn);
                    names.put(synName, syn);
                    children.put(syn, new ArrayList<>());
                    neighbors.put(syn, new ArrayList<>());
                    errors.put(syn, new ArrayList<>());
                    children.get(attachParent).add(syn);
                    neighbors.get(attachParent).add(syn);
                    neighbors.get(syn).add(attachParent);

                    Device first = shared.get(i);
                    Device updatedFirst = new Device(first.type(), first.name(), synName, 1,
                            first.parameters(), first.inputNotices());
                    replaceDeviceInGraph(first, updatedFirst, workingDevices, names, children, neighbors, errors);
                    children.get(syn).add(updatedFirst);
                    neighbors.get(syn).add(updatedFirst);
                    neighbors.get(updatedFirst).add(syn);

                    if (i == shared.size() - 2) {
                        Device last = shared.get(i + 1);
                        Device updatedLast = new Device(last.type(), last.name(), synName, 2,
                                last.parameters(), last.inputNotices());
                        replaceDeviceInGraph(last, updatedLast, workingDevices, names, children, neighbors, errors);
                        children.get(syn).add(updatedLast);
                        neighbors.get(syn).add(updatedLast);
                        neighbors.get(updatedLast).add(syn);
                    } else {
                        attachParent = syn;
                        attachPort = 2;
                    }
                }
                fallbacks.add("[fallback] " + parent.name() + " port " + port + ": " + shared.size()
                        + " shared-port outputs [" + childList + "] coupled via synthetic 1:1 locked coaxial differential");
            }
        }

        // Pass C: Downgrade single-output differentials/splitShafts to pass-through shafts.
        for (Device device : List.copyOf(workingDevices)) {
            if (isolatedAuxiliaries.contains(device)) continue;
            if (!"differential".equals(device.type()) && !"splitShaft".equals(device.type())) continue;
            if (!errors.get(device).isEmpty()) continue;
            List<Device> outs = children.get(device);
            if (outs == null || outs.size() != 1) continue;
            Device sole = outs.getFirst();
            if (sole.inputIndex() != 1 && sole.inputIndex() != 2) continue;
            if (!containsWheelReference(sole, children, new HashSet<>())) continue;
            int oldPort = sole.inputIndex();
            double ratio = "differential".equals(device.type()) ? number(device, "gearRatio", 1.0) : 1.0;
            if (!Double.isFinite(ratio) || ratio <= 0) ratio = 1.0;
            Device passthrough = new Device("shaft", device.name(), device.inputName(), device.inputIndex(),
                    Map.of("gearRatio", ratio), device.inputNotices());
            replaceDeviceInGraph(device, passthrough, workingDevices, names, children, neighbors, errors);
            if (oldPort != 1) {
                Device updatedSole = new Device(sole.type(), sole.name(), passthrough.name(), 1,
                        sole.parameters(), sole.inputNotices());
                replaceDeviceInGraph(sole, updatedSole, workingDevices, names, children, neighbors, errors);
            }
            fallbacks.add("[fallback] " + device.name() + ": single-output " + device.type()
                    + " (remaining output '" + sole.name() + "'@" + oldPort + ") downgraded to pass-through shaft");
        }
    }

    private static boolean isWheelEndpointDevice(Device node) {
        return "wheel".equals(node.type()) || ("shaft".equals(node.type())
                && (node.parameters().containsKey("wheelName") || node.parameters().containsKey("connectedWheel")));
    }

    private static void collectExistingWheelNames(Device node, Map<Device, List<Device>> children,
                                                  WheelContainer wheels, Set<Device> seen, Set<String> out) {
        if (!seen.add(node)) return;
        if ("wheel".equals(node.type()) || ("shaft".equals(node.type())
                && (node.parameters().containsKey("wheelName") || node.parameters().containsKey("connectedWheel")))) {
            Object raw = node.parameters().getOrDefault("wheelName", node.parameters().get("connectedWheel"));
            if (raw instanceof String wheelName && wheels != null && wheels.nameToIndex.containsKey(wheelName)) {
                out.add(wheelName);
            }
            return;
        }
        List<Device> outs = children.get(node);
        if (outs != null) {
            for (Device c : outs) collectExistingWheelNames(c, children, wheels, seen, out);
        }
    }

    private static boolean containsWheelReference(Device node, Map<Device, List<Device>> children, Set<Device> seen) {
        if (!seen.add(node)) return false;
        if ("wheel".equals(node.type()) || ("shaft".equals(node.type())
                && (node.parameters().containsKey("wheelName") || node.parameters().containsKey("connectedWheel")))) {
            return true;
        }
        List<Device> outs = children.get(node);
        if (outs != null) {
            for (Device c : outs) if (containsWheelReference(c, children, seen)) return true;
        }
        return false;
    }

    private static boolean containsPrimeMover(Device node, Map<Device, List<Device>> children, Set<Device> seen) {
        if (!seen.add(node)) return false;
        if (isPrimeMover(node)) return true;
        List<Device> outs = children.get(node);
        if (outs != null) {
            for (Device c : outs) if (containsPrimeMover(c, children, seen)) return true;
        }
        return false;
    }

    private static boolean hasSubtreeError(Device node, Map<Device, List<Device>> children,
                                           Map<Device, List<String>> errors, Set<Device> seen) {
        if (!seen.add(node)) return false;
        List<String> errs = errors.get(node);
        if (errs != null && !errs.isEmpty()) return true;
        List<Device> outs = children.get(node);
        if (outs != null) {
            for (Device c : outs) if (hasSubtreeError(c, children, errors, seen)) return true;
        }
        return false;
    }

    private static void pruneSubtree(Device parent, Device child, Map<Device, List<Device>> children,
                                     Map<Device, List<Device>> neighbors, Set<Device> isolatedAuxiliaries) {
        children.get(parent).remove(child);
        neighbors.get(parent).remove(child);
        neighbors.get(child).remove(parent);
        List<Device> queue = new ArrayList<>();
        queue.add(child);
        for (int i = 0; i < queue.size(); i++) {
            Device cur = queue.get(i);
            if (!isolatedAuxiliaries.add(cur)) continue;
            List<Device> outs = children.get(cur);
            if (outs != null) queue.addAll(outs);
        }
    }

    private static void replaceDeviceInGraph(Device oldDev, Device newDev, List<Device> workingDevices,
                                             Map<String, Device> names, Map<Device, List<Device>> children,
                                             Map<Device, List<Device>> neighbors, Map<Device, List<String>> errors) {
        int idx = workingDevices.indexOf(oldDev);
        if (idx >= 0) workingDevices.set(idx, newDev);
        names.put(newDev.name(), newDev);
        List<Device> oldChildren = children.remove(oldDev);
        if (oldChildren != null) children.put(newDev, oldChildren);
        List<Device> oldNeighbors = neighbors.remove(oldDev);
        if (oldNeighbors != null) {
            neighbors.put(newDev, oldNeighbors);
            for (Device neighbor : oldNeighbors) {
                List<Device> nList = neighbors.get(neighbor);
                if (nList != null) {
                    int nIdx = nList.indexOf(oldDev);
                    if (nIdx >= 0) nList.set(nIdx, newDev);
                }
                List<Device> cList = children.get(neighbor);
                if (cList != null) {
                    int cIdx = cList.indexOf(oldDev);
                    if (cIdx >= 0) cList.set(cIdx, newDev);
                }
            }
        }
        List<String> oldErrors = errors.remove(oldDev);
        if (oldErrors != null) errors.put(newDev, oldErrors);
    }

    private enum DifferentialRole { CENTRAL, AXLE, OTHER }

    /** Classify from the two descendant branches only; constitutive mode is admitted separately. */
    private static DifferentialRole differentialRole(List<Device> outputs, Map<Device,List<Device>> children) {
        if (outputs.size() != 2) return DifferentialRole.OTHER;
        boolean firstAxle = axleShape(outputs.get(0), children);
        boolean secondAxle = axleShape(outputs.get(1), children);
        if (firstAxle && secondAxle) return DifferentialRole.CENTRAL;
        if (wheelEndpoint(outputs.get(0), children) && wheelEndpoint(outputs.get(1), children)) return DifferentialRole.AXLE;
        return DifferentialRole.OTHER;
    }

    private static boolean axleShape(Device root, Map<Device,List<Device>> children) {
        List<Device> branch = new ArrayList<>();
        collect(root, children, new HashSet<>(), branch);
        List<Device> diffs = branch.stream().filter(d -> "differential".equals(d.type())).toList();
        return diffs.size() == 1 && !branch.stream().anyMatch(d -> "splitShaft".equals(d.type()))
                && wheelEndpointPair(diffs.getFirst(), children);
    }

    private static boolean wheelEndpointPair(Device differential, Map<Device,List<Device>> children) {
        List<Device> outputs = children.get(differential);
        return outputs.size() == 2 && outputs.stream().filter(d -> d.inputIndex() == 1).count() == 1
                && outputs.stream().filter(d -> d.inputIndex() == 2).count() == 1
                && outputs.stream().allMatch(d -> wheelBranch(d, children, new HashSet<>()));
    }

    private static boolean wheelEndpoint(Device endpoint, Map<Device,List<Device>> children) {
        return wheelBranch(endpoint, children, new HashSet<>());
    }

    private static boolean wheelBranch(Device endpoint, Map<Device,List<Device>> children, Set<Device> seen) {
        if (!seen.add(endpoint)) return false;
        List<Device> outputs=children.get(endpoint);
        if (outputs.isEmpty()) return "wheel".equals(endpoint.type()) || "shaft".equals(endpoint.type())
                && (endpoint.parameters().containsKey("wheelName") || endpoint.parameters().containsKey("connectedWheel"));
        if (!Set.of("shaft","torsionReactor","rangeBox").contains(endpoint.type()) || outputs.size()!=1
                || outputs.getFirst().inputIndex()!=outputPort(endpoint)) return false;
        return wheelBranch(outputs.getFirst(),children,seen);
    }

    /** Count axles before walking so nested differentials cannot masquerade as a supported leaf axle. */
    private static boolean symmetricAxleBranch(Device root, Map<Device,List<Device>> children) {
        List<Device> branch = new ArrayList<>();
        collect(root, children, new HashSet<>(), branch);
        List<Device> axles = branch.stream().filter(d -> "differential".equals(d.type())).toList();
        if (axles.size() != 1 || branch.stream().anyMatch(d -> "splitShaft".equals(d.type()))) return false;
        Device axle = axles.getFirst();
        return Set.of("open", "lsd", "viscous", "locked", "activeLock", "dually").contains(differentialMode(axle))
                && (!axle.parameters().containsKey("diffTorqueSplit")
                || finite(axle.parameters().get("diffTorqueSplit")) && number(axle,"diffTorqueSplit",0) == .5);
    }

    private static boolean axleCouplingsMatchBranches(List<LsdLink> axles, int firstBoundary,
                                                       int secondBoundary, int end) {
        if (firstBoundary < 0 || secondBoundary < 0 || end < 0 || axles.size() > 2) return false;
        boolean firstCoupling = false, secondCoupling = false;
        for (LsdLink axle : axles) {
            int left = axle.leftLink(), right = axle.rightLink();
            if (left >= firstBoundary && left < secondBoundary && right >= firstBoundary && right < secondBoundary) {
                if (firstCoupling) return false;
                firstCoupling = true;
            } else if (left >= secondBoundary && left < end && right >= secondBoundary && right < end) {
                if (secondCoupling) return false;
                secondCoupling = true;
            } else return false;
        }
        return true;
    }

    private static List<String> validate(Device device) {
        List<String> errors = new ArrayList<>();
        Set<String> allowed = FIELDS.get(device.type());
        if (allowed == null) { errors.add("unsupported device type '" + device.type() + "'"); return errors; }
        for (String key : device.parameters().keySet()) {
            if (key.startsWith("!")) errors.add("invalid configuration: " + device.parameters().get(key));
            if (key.startsWith("$") && (key.length()<3 || allowed.contains(key.substring(2))))
                errors.add("unsupported core modifier '" + key + "'");
            if (Set.of("turbocharger","supercharger","nitrousOxideInjection").contains(key)
                    && enabled(device.parameters().get(key))) errors.add("unsupported induction/additive model '" + key + "'");
        }
        switch (device.type()) {
            case "splitShaft" -> {
                Object type = device.parameters().get("splitType");
                if (!"locked".equals(type) && !"viscous".equals(type)) errors.add("splitType requires explicit scalar locked or viscous");
                if ("locked".equals(type)) nonnegative(device,"lockTorque",true,errors);
                if ("viscous".equals(type)) { nonnegative(device,"viscousCoef",true,errors); nonnegative(device,"viscousTorque",true,errors); }
                if (device.parameters().containsKey("primaryOutputID") && (!finite(device.parameters().get("primaryOutputID"))
                        || (number(device,"primaryOutputID",0) != 1 && number(device,"primaryOutputID",0) != 2))) errors.add("primaryOutputID must be integer 1 or 2");
                if (device.parameters().containsKey("defaultClutchRatio") && (!finite(device.parameters().get("defaultClutchRatio"))
                        || number(device,"defaultClutchRatio",-1) < 0 || number(device,"defaultClutchRatio",2) > 1)) errors.add("defaultClutchRatio must be finite in [0,1]");
                if (device.parameters().containsKey("gearRatio") && (!finite(device.parameters().get("gearRatio"))
                        || number(device,"gearRatio",0) != 1)) errors.add("splitshaft has no own reduction; put gearRatio on an ideal shaft");
                if (device.parameters().containsKey("tawamiClutchRatioSignal")) errors.add("splitshaft signal controller is not integrated; use defaultClutchRatio or explicit runtime command");
            }
            case "electricMotor" -> {
                positive(device, "inertia", true, errors);
                positive(device, "maxRPM", true, errors);
                if (!validTorque(device.parameters().get("torque")))
                    errors.add("motor torque requires a finite nonnegative scalar or increasing [RPM,torque] curve");
                nonnegative(device, "friction", false, errors);
                nonnegative(device, "dynamicFriction", false, errors);
            }
            case "combustionEngine" -> {
                positive(device, "inertia", true, errors);
                positive(device, "idleRPM", true, errors);
                positive(device, "maxRPM", true, errors);
                if (number(device, "maxRPM", 0) <= number(device, "idleRPM", 0)) errors.add("maxRPM must exceed idleRPM");
                if (!validTorque(device.parameters().get("torque"))) errors.add("torque requires a finite nonnegative scalar or increasing [RPM,torque] curve");
                for (String field : List.of("friction", "dynamicFriction", "starterTorque", "starterMaxRPM")) nonnegative(device, field, false, errors);
                positive(device, "crankingRPM", false, errors);
                positive(device, "starterSpinupTime", false, errors);
                if (device.parameters().containsKey("numberOfOutputPorts") && (!finite(device.parameters().get("numberOfOutputPorts"))
                        || number(device,"numberOfOutputPorts",0)<1 || number(device,"numberOfOutputPorts",0)!=Math.rint(number(device,"numberOfOutputPorts",0))))
                    errors.add("numberOfOutputPorts must be a finite positive integer");
            }
            case "compressor" -> {
                Object storage=device.parameters().get("energyStorage");
                if(!(storage instanceof String name) || name.isBlank()) errors.add("compressor requires a nonempty energyStorage name");
                positive(device,"pumpDisplacement",true,errors);
            }
            case "hydraulicPump" -> {
                for (String key : List.of("pumpSoundVolume", "pumpMaxDisplacement", "pumpWorkingPressure",
                        "reliefOpeningPressure", "reliefPressureRange", "gearRatio", "accumulatorMaxVolume", "reliefValveArea"))
                    if (device.parameters().containsKey(key) && !finite(device.parameters().get(key)))
                        errors.add(key + " must be a finite number when present");
                for (String key : List.of("pumpLoopEvent", "pumpLoopNode", "pumpType"))
                    if (device.parameters().containsKey(key) && !(device.parameters().get(key) instanceof String))
                        errors.add(key + " must be a string when present");
            }
            case "frictionClutch" -> {
                positive(device, "clutchTorque", false, errors);
                positive(device, "clutchStiffness", false, errors);
                nonnegative(device, "clutchDampingRatio", false, errors);
            }
            case "rangeBox" -> {
                Object value = device.parameters().get("gearRatios");
                if (!(value instanceof List<?> ratios) || ratios.size() != 2
                        || ratios.stream().anyMatch(r -> !finite(r) || ((Number)r).doubleValue() <= 0))
                    errors.add("rangeBox requires exactly two finite positive gearRatios [high,low] (Tawami policy)");
            }
            case "cvtGearbox" -> {
                positive(device,"minGearRatio",true,errors); positive(device,"maxGearRatio",true,errors);
                if (number(device,"maxGearRatio",0) < number(device,"minGearRatio",0)) errors.add("maxGearRatio must be at least minGearRatio");
                for (String key:List.of("tawamiRatioIncreaseRate","tawamiRatioDecreaseRate")) nonnegative(device,key,false,errors);
                for (String key:List.of("tawamiCvtLowRPM","tawamiCvtHighRPM")) positive(device,key,false,errors);
                if (device.parameters().containsKey("tawamiCvtAutomatic") && !(device.parameters().get("tawamiCvtAutomatic") instanceof Boolean)) errors.add("tawamiCvtAutomatic must be boolean");
                if (device.parameters().containsKey("gearRatios") && !validGearRatios(device.parameters().get("gearRatios"))) errors.add("invalid authored CVT direction ratios");
            }
            case "centrifugalClutch" -> {
                try { CentrifugalClutchPolicy.from(device.parameters(),1); }
                catch (IllegalArgumentException error) { errors.add(error.getMessage()); }
            }
            case "torqueConverter" -> {
                positive(device,"converterDiameter",false,errors);
                for (String key:List.of("converterStiffness","converterTorque","lockupClutchTorque","additionalEngineInertia")) nonnegative(device,key,false,errors);
                if (device.parameters().containsKey("stallTorqueRatio") && (!finite(device.parameters().get("stallTorqueRatio")) || number(device,"stallTorqueRatio",0)<1)) errors.add("stallTorqueRatio must be finite and at least 1");
                if (device.parameters().containsKey("couplingAVRatio") && (!finite(device.parameters().get("couplingAVRatio")) || number(device,"couplingAVRatio",0)<=0 || number(device,"couplingAVRatio",0)>1)) errors.add("couplingAVRatio must be in (0,1]");
            }
            case "manualGearbox", "sequentialGearbox", "dctGearbox", "automaticGearbox" -> {
                Object value = device.parameters().get("gearRatios");
                if (!(value instanceof List<?> ratios) || ratios.isEmpty()
                        || ratios.stream().anyMatch(r -> !finite(r))
                        || ratios.stream().filter(r -> ((Number) r).doubleValue() == 0).count() != 1
                        || ratios.stream().noneMatch(r -> ((Number) r).doubleValue() != 0))
                    errors.add("gearRatios requires finite numbers, exactly one neutral zero and at least one drive ratio");
                if ("dctGearbox".equals(device.type())) {
                    nonnegative(device,"additionalEngineInertia",false,errors);
                    positive(device,"tawamiClutchTime",false,errors);
                    positive(device,"clutchTorque",false,errors);
                    positive(device,"clutchStiffness",false,errors);
                    nonnegative(device,"clutchDampingRatio",false,errors);
                }
            }
            case "multiShaft" -> {
                if (device.parameters().containsKey("gearRatio") && (!finite(device.parameters().get("gearRatio")) || number(device, "gearRatio", 0) == 0))
                    errors.add("gearRatio must be finite and nonzero");
                if (device.parameters().containsKey("numberOfOutputPorts") && (!finite(device.parameters().get("numberOfOutputPorts"))
                        || number(device, "numberOfOutputPorts", 0) < 1 || number(device, "numberOfOutputPorts", 0) != Math.rint(number(device, "numberOfOutputPorts", 0))))
                    errors.add("numberOfOutputPorts must be a finite positive integer");
            }
            case "shaft", "differential", "torsionReactor" -> {
                if (device.parameters().containsKey("gearRatio") && (!finite(device.parameters().get("gearRatio")) || number(device, "gearRatio", 0) == 0))
                    errors.add("gearRatio must be finite and nonzero");
                if ("differential".equals(device.type())) {
                    for (String key : List.of("diffType","differentialType")) {
                        Object mode = device.parameters().getOrDefault(key,"open");
                        if (modeName(mode) == null) errors.add("unsupported initial " + key + "=" + mode + "; requires open, lsd, locked, activeLock, dually or viscous; mode-list switching is not integrated");
                    }
                    if (device.parameters().containsKey("diffType") && device.parameters().containsKey("differentialType")
                            && !java.util.Objects.equals(modeName(device.parameters().get("diffType")),
                            modeName(device.parameters().get("differentialType")))) errors.add("conflicting differential mode aliases");
                    if ("lsd".equals(differentialMode(device)) || DifferentialLockPolicy.applies(device.parameters())) {
                        if ("lsd".equals(differentialMode(device))) for (String key : List.of("lsdPreload", "lsdLockCoef", "lsdRevLockCoef")) nonnegative(device, key, false, errors);
                    }
                    if (DifferentialLockPolicy.applies(device.parameters())) {
                        for (String key:List.of("lockTorque","activeLockTorque","tawamiLockTorque")) nonnegative(device,key,false,errors);
                    }
                    if ("viscous".equals(differentialMode(device))) {
                        nonnegative(device, "viscousCoef", true, errors);
                        nonnegative(device, "viscousTorque", true, errors);
                        positive(device, "viscousExponent", false, errors);
                    }
                    if (device.parameters().containsKey("diffTorqueSplit") && (!finite(device.parameters().get("diffTorqueSplit"))
                            || number(device, "diffTorqueSplit", 0) <= 0 || number(device, "diffTorqueSplit", 1) >= 1))
                        errors.add("diffTorqueSplit must be finite strictly between 0 and 1");
                }
                if (device.parameters().containsKey("outputPortOverride")) {
                    if (outputPort(device) < 1) errors.add("outputPortOverride requires one positive integer port (scalar or singleton list)");
                }
                wheelName(device, errors);
            }
            case "wheel" -> wheelName(device, errors);
            default -> { }
        }
        return errors;
    }
    private static boolean enabled(Object value) {
        return value != null && !Boolean.FALSE.equals(value) && !(value instanceof String text && text.isBlank());
    }
    private static String modeName(Object value) {
        if ("open".equals(value) || "lsd".equals(value) || "viscous".equals(value) || "locked".equals(value) || "activeLock".equals(value) || "dually".equals(value)) return (String) value;
        if (value instanceof List<?> modes && !modes.isEmpty()) {
            Object first = modes.getFirst();
            if (("open".equals(first) || "lsd".equals(first) || "viscous".equals(first) || "locked".equals(first) || "activeLock".equals(first) || "dually".equals(first))
                    && modes.stream().allMatch(v -> Set.of("open","lsd","viscous","locked","activeLock","dually").contains(v))) return (String) first;
        }
        return null;
    }
    private static String differentialMode(Device device) {
        return modeName(device.parameters().getOrDefault("diffType", device.parameters().getOrDefault("differentialType", "open")));
    }
    private static int outputPort(Device device) {
        Object value = device.parameters().getOrDefault("outputPortOverride",1);
        if (value instanceof List<?> ports) value = ports.size() == 1 ? ports.getFirst() : null;
        if (!(value instanceof Number n) || !Double.isFinite(n.doubleValue()) || n.doubleValue() < 1
                || n.doubleValue() != n.intValue()) return -1;
        return n.intValue();
    }
    private static void wheelName(Device d, List<String> errors) {
        if (d.parameters().containsKey("wheelName") && (!(d.parameters().get("wheelName") instanceof String name) || name.isBlank())) errors.add("wheelName must be a nonempty string");
        if (d.parameters().containsKey("connectedWheel") && (!(d.parameters().get("connectedWheel") instanceof String name) || name.isBlank())) errors.add("connectedWheel must be a nonempty string");
        if (d.parameters().containsKey("connectedWheel") && d.parameters().containsKey("wheelName")
                && !java.util.Objects.equals(d.parameters().get("connectedWheel"), d.parameters().get("wheelName"))) errors.add("wheelName and connectedWheel must identify the same endpoint");
    }
    private static boolean isPrimeMover(Device device) {
        return "combustionEngine".equals(device.type()) || "electricMotor".equals(device.type());
    }

    private static String formatOutputs(List<Device> outputs) {
        if (outputs.isEmpty()) return "none";
        return outputs.stream().map(d -> d.name() + "@" + d.inputIndex())
                .collect(java.util.stream.Collectors.joining(", "));
    }

    private static String formatAvailableWheels(WheelContainer wheels) {
        if (wheels == null || wheels.count <= 0) return "none";
        List<String> names = new ArrayList<>(wheels.count);
        for (int i = 0; i < wheels.count; i++) {
            names.add(wheels.name[i]);
        }
        return String.join(", ", names);
    }

    private static boolean rootInput(Device d) {
        return d.inputName() == null || d.inputName().isBlank()
                || (isPrimeMover(d) && "dummy".equals(d.inputName()) && d.inputIndex() == 0);
    }
    private static boolean finite(Object value) { return value instanceof Number n && Double.isFinite(n.doubleValue()) && Float.isFinite(n.floatValue()); }
    private static double number(Device d, String key, double fallback) { Object value = d.parameters().get(key); return finite(value) ? ((Number) value).doubleValue() : fallback; }
    private static void positive(Device d, String key, boolean required, List<String> errors) {
        if (required || d.parameters().containsKey(key)) if (!finite(d.parameters().get(key)) || (float) number(d, key, 0) <= 0) errors.add(key + " must be a finite positive float-representable number");
    }
    private static void nonnegative(Device d, String key, boolean required, List<String> errors) {
        if (required || d.parameters().containsKey(key)) if (!finite(d.parameters().get(key)) || number(d, key, -1) < 0) errors.add(key + " must be a finite nonnegative number");
    }
    private static boolean validGearRatios(Object value) {
        return value instanceof List<?> ratios && !ratios.isEmpty() && ratios.stream().allMatch(BaselinePowertrainCompiler::finite)
                && ratios.stream().filter(r -> ((Number)r).doubleValue() == 0).count() == 1
                && ratios.stream().anyMatch(r -> ((Number)r).doubleValue() != 0);
    }
    private static boolean validTorque(Object value) {
        if (finite(value)) return ((Number) value).doubleValue() >= 0;
        if (!(value instanceof List<?> points)) return false;
        int first = !points.isEmpty() && points.getFirst() instanceof List<?> row && row.size() == 2
                && row.getFirst() instanceof String ? 1 : 0;
        if (points.size() - first < 2) return false;
        double previous = -1;
        for (int index = first; index < points.size(); index++) {
            if (!(points.get(index) instanceof List<?> point) || point.size() != 2 || !finite(point.get(0)) || !finite(point.get(1))) return false;
            double rpm = ((Number) point.get(0)).doubleValue();
            if (rpm < 0 || rpm <= previous || ((Number) point.get(1)).doubleValue() < 0) return false;
            previous = rpm;
        }
        return true;
    }
}
