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

    private static final Map<String, Set<String>> FIELDS = Map.ofEntries(
            Map.entry("combustionEngine", Set.of("inertia", "idleRPM", "maxRPM", "torque", "friction",
                    "dynamicFriction", "starterTorque", "starterMaxRPM", "starterSpinupTime", "crankingRPM", "revLimiterType", "numberOfOutputPorts")),
            Map.entry("electricMotor", Set.of("torque", "maxRPM", "maxRegenTorque", "maxRegenPower",
                    "maximumWantedRegenTorque", "inertia", "friction", "dynamicFriction", "electricalEfficiency",
                    "energyStorage", "gearRatio", "revLimiterType", "numberOfOutputPorts",
                    "tawamiDischargeEfficiency", "tawamiRegenEfficiency")),
            Map.entry("electricBattery", Set.of("energyType", "batteryCapacity", "startingCapacity",
                    "tawamiDischargeEfficiency", "tawamiRegenEfficiency")),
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
            Map.entry("torsionReactor", Set.of("gearRatio", "torqueReactionNodes:", "reactionAxisNodes:", "reactionDirection", "outputPortOverride")),
            Map.entry("differential", Set.of("gearRatio", "differentialType", "diffType", "diffTorqueSplit", "lsdPreload", "lsdLockCoef", "lsdRevLockCoef", "viscousCoef", "viscousTorque", "viscousExponent", "lockTorque", "activeLockTorque", "tawamiLockTorque")),
            Map.entry("splitShaft", Set.of("splitType", "primaryOutputID", "lockTorque", "viscousCoef", "viscousTorque", "defaultClutchRatio")),
            Map.entry("wheel", Set.of("wheelName")));

    public static Build compile(List<Device> devices, WheelContainer wheels) {
        devices = devices.stream().map(d -> EngineAuxiliaryPolicy.naturallyAspirated(d).device()).toList();
        List<String> diagnostics = new ArrayList<>();
        List<String> batteryNotices = new ArrayList<>();
        List<Device> batteries = new ArrayList<>();
        List<Device> powertrainDevices = new ArrayList<>();
        for (Device candidate : devices) {
            if ("electricBattery".equals(candidate.type())) {
                List<String> batteryErrors = validate(candidate);
                for (String notice : candidate.inputNotices())
                    batteryNotices.add("Battery '" + candidate.name() + "': " + notice);
                if (batteryErrors.isEmpty()) {
                    batteries.add(candidate);
                    if (candidate.parameters().containsKey("energyType")
                            && !"electricEnergy".equals(candidate.parameters().get("energyType")))
                        batteryNotices.add("Battery '" + candidate.name() + "': energyType="
                                + candidate.parameters().get("energyType")
                                + " retained; treated as electricEnergy (Tawami policy)");
                } else {
                    batteryNotices.add("Battery '" + candidate.name() + "' disabled: "
                            + String.join("; ", batteryErrors));
                }
            } else {
                powertrainDevices.add(candidate);
            }
        }
        devices = powertrainDevices;
        Map<String, Device> names = new LinkedHashMap<>();
        // Ambiguous identifiers prevent any trustworthy connectivity reconstruction.
        for (Device device : devices) {
            if (device.name() == null || device.name().isBlank() || names.putIfAbsent(device.name(), device) != null)
                diagnostics.add("Powertrain disabled: missing or duplicate device name '" + device.name() + "'. Give every device a unique name.");
        }
        if (batteries.stream().map(Device::name).distinct().count() != batteries.size())
            diagnostics.add("Powertrain disabled: duplicate electricBattery device name. Give every battery a unique name.");
        if (!diagnostics.isEmpty()) {
            diagnostics.addAll(batteryNotices);
            return new Build(List.of(), diagnostics, batteries);
        }
        diagnostics.addAll(batteryNotices);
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
            } else if (!"combustionEngine".equals(device.type()) && !"electricMotor".equals(device.type()))
                errors.get(device).add("only combustionEngine or electricMotor may be an input root");
            if (device.inputIndex() < 0) errors.get(device).add("inputIndex must be a nonnegative integer");
        }
        Set<Device> isolatedAuxiliaries = new HashSet<>();
        for (Device device : devices) if (Set.of("compressor", "hydraulicPump").contains(device.type())) {
            Device parent=names.get(device.inputName());
            List<Device> siblings=parent==null?List.of():children.get(parent);
            long portUses=siblings.stream().filter(s->s.inputIndex()==device.inputIndex()).count();
            double declaredPorts=parent==null?1:number(parent,"numberOfOutputPorts",1);
            int ports=Double.isFinite(declaredPorts)&&declaredPorts>=1&&declaredPorts<=Integer.MAX_VALUE
                    && declaredPorts==Math.rint(declaredPorts)?(int)declaredPorts:0;
            boolean valid=parent!=null && "combustionEngine".equals(parent.type())
                    && device.inputIndex()>1 && device.inputIndex()<=ports && portUses==1
                    && children.get(device).isEmpty() && errors.get(device).isEmpty();
            if(valid) {
                children.get(parent).remove(device);
                neighbors.get(parent).remove(device); neighbors.get(device).remove(parent);
                isolatedAuxiliaries.add(device);
                if ("compressor".equals(device.type()))
                    diagnostics.add(device.name()+": compressor attachment retained but not simulated; compressor load, compressed-air pressure and pneumatic brakes are not modeled");
                else
                    diagnostics.add(device.name()+": hydraulic pump attachment retained but not simulated; pump load, hydraulic pressure and connected actuators are not modeled");
                for(String notice:device.inputNotices()) diagnostics.add(device.name()+": "+notice);
                List<String> unmodeled=new ArrayList<>(); collectUnmodeled(device,children,unmodeled);
                if(!unmodeled.isEmpty()) diagnostics.add(device.name()+": unmodeled accessory configuration retained: "+String.join("; ",unmodeled));
            } else errors.get(device).add(device.type()+" attachment must be a valid terminal engine accessory on a uniquely occupied declared port >=2; unknown attachment topology disables the drive");
        }
        List<Drive> candidates = new ArrayList<>();
        Set<Device> seen = new HashSet<>();
        for (Device seed : devices) {
            if (seen.contains(seed) || isolatedAuxiliaries.contains(seed)) { seen.add(seed); continue; }
            List<Device> component = new ArrayList<>();
            collect(seed, neighbors, seen, component);
            List<String> failures = new ArrayList<>();
            for (Device device : component)
                for (String error : errors.get(device)) failures.add(device.name() + ": " + error);
            List<Device> engines = component.stream().filter(d -> "combustionEngine".equals(d.type())).toList();
            List<Device> electricMotors = component.stream().filter(d -> "electricMotor".equals(d.type())).toList();
            boolean electricDrive = engines.isEmpty() && electricMotors.size() == 1;
            if (engines.size() + electricMotors.size() != 1)
                failures.add("connected drive requires exactly one combustionEngine or electricMotor");
            Device engine = engines.size() == 1 ? engines.getFirst()
                    : (electricMotors.size() == 1 ? electricMotors.getFirst() : null);
            List<WheelLink> links = new ArrayList<>();
            List<ReactionLink> reactions = new ArrayList<>();
            List<LsdLink> lsds = new ArrayList<>();
            List<SplitLink> splits = new ArrayList<>();
            List<CenterLink> centers = new ArrayList<>();
            List<BranchCarrierLink> branchCarriers = new ArrayList<>();
            List<Device> ranges = new ArrayList<>();
            Device clutch = null;
            Device gearbox = null;
            if (engine != null && failures.isEmpty() && electricDrive) {
                if (!rootInput(engine))
                    failures.add("electricMotor must be a root (cycle or shared motor input)");
                double motorRatio = number(engine, "gearRatio", 1.0);
                if (engine.parameters().containsKey("gearRatio")
                        && (!finite(engine.parameters().get("gearRatio")) || motorRatio == 0.0))
                    failures.add("electricMotor gearRatio must be finite and nonzero");
                List<Device> motorOutputs = children.get(engine);
                if (motorOutputs.isEmpty()) {
                    failures.add("electricMotor requires at least one direct output (differential, shaft, torsionReactor or wheel)");
                } else {
                    for (Device output : motorOutputs)
                        walk(output, motorRatio, 1.0, children, wheels, new HashSet<>(), links, reactions,
                                lsds, splits, centers, branchCarriers, failures);
                }
                double peak = torquePeak(engine.parameters().get("torque"));
                double couplingCapacity = Math.max(1000.0, peak * 10.0);
                clutch = new Device("electricCoupling", engine.name() + "::tawamiCoupling",
                        engine.name(), 1,
                        Map.<String, Object>of("clutchTorque", couplingCapacity,
                                "clutchStiffness", 50000.0, "clutchDampingRatio", 1.0),
                        List.of());
                gearbox = new Device("electricDirectDrive", engine.name() + "::tawamiDirectDrive",
                        clutch.name(), 1,
                        Map.<String, Object>of("gearRatios", List.of(-1.0, 0.0, 1.0)),
                        List.of());
            } else if (engine != null && failures.isEmpty()) {
                if (!rootInput(engine)) failures.add("engine must be a root (cycle or shared engine input)");
                List<Device> engineOutputs = children.get(engine);
                if (engineOutputs.size() == 1 && "dctGearbox".equals(engineOutputs.getFirst().type())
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
                    List<Device> outputs = children.get(gearbox);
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
                        walk(outputs.getFirst(), 1, 1, children, wheels, new HashSet<>(), links, reactions, lsds, splits, centers, branchCarriers, failures);
                    }
                }
            }
            if (failures.isEmpty() && links.isEmpty()) failures.add("drive has no wheel outputs");
            LsdLink lsd = centers.isEmpty() && splits.isEmpty() && branchCarriers.isEmpty() && lsds.size() == 1 ? lsds.getFirst() : null;
            SplitLink split = splits.size() == 1 ? splits.getFirst() : null;
            CenterLink center = centers.size() == 1 ? centers.getFirst() : null;

            if (!centers.isEmpty() && (centers.size() != 1 || !splits.isEmpty() || lsds.size() > 2 || links.size() != 4
                    || component.stream().filter(d -> "differential".equals(d.type())).count() != 3))
                failures.add("central differential subset requires one center, two symmetric axles and four independent wheels");
            if (!centers.isEmpty() && !axleCouplingsMatchBranches(lsds, center == null ? -1 : center.firstLeft(),
                    center == null ? -1 : center.firstRight(), links.size()))
                failures.add("central axle couplings must each stay within one of its two symmetric axle branches");
            if (!splits.isEmpty() && (splits.size() != 1 || lsds.size() > 2 || links.size() != 4
                    || component.stream().filter(d -> "differential".equals(d.type())).count() != 2))
                failures.add("splitshaft subset requires one splitshaft, two symmetric axles and four independent wheels");
            if (!splits.isEmpty() && !axleCouplingsMatchBranches(lsds, split == null ? -1 : split.firstPrimary(),
                    split == null ? -1 : split.firstSecondary(), links.size()))
                failures.add("splitshaft axle couplings must each stay within one of its two symmetric axle branches");
            if (!branchCarriers.isEmpty() && (branchCarriers.size()!=1 || !centers.isEmpty() || !splits.isEmpty()
                    || branchCarriers.getFirst().firstShare()!=.5 || links.size()!=4 || lsds.size()>2
                    || component.stream().filter(d->"differential".equals(d.type())).count()!=3))
                failures.add("open branch carrier subset requires two symmetric two-wheel branches and at most one local coupling per branch");
            if (!branchCarriers.isEmpty() && !axleCouplingsMatchBranches(lsds,branchCarriers.getFirst().firstBranch(),
                    branchCarriers.getFirst().secondBranch(),links.size()))
                failures.add("open branch carrier local couplings must each stay within one two-wheel branch");
            if(!branchCarriers.isEmpty() && lsds.stream().anyMatch(a->!Set.of("dually","locked","activeLock").contains(differentialMode(a.device()))))
                failures.add("open branch carrier local composition currently supports only finite dry dually/locked/activeLock channels");
            if (centers.isEmpty() && splits.isEmpty() && branchCarriers.isEmpty() && !lsds.isEmpty() && (lsds.size() != 1 || links.size() != 2
                    || component.stream().filter(d -> "differential".equals(d.type())).count() != 1))
                failures.add("LSD subset requires one symmetric differential and two independent wheel endpoints");
            int downstreamCouplings = centers.size() + splits.size() + lsds.size();
            boolean splitDryLayout=split!=null && "locked".equals(split.device().parameters().get("splitType"));
            boolean branchLayout=(branchCarriers.size()==1 && centers.isEmpty()) || (centers.size()==1 && branchCarriers.isEmpty()
                    && Set.of("locked","activeLock").contains(differentialMode(centers.getFirst().device())));
            boolean hydraulicDryBranch=(branchLayout || splitDryLayout) && links.size()==4 && lsds.size()<=2
                    && lsds.stream().allMatch(a->Set.of("dually","locked","activeLock").contains(differentialMode(a.device())))
                    && component.stream().filter(d->"differential".equals(d.type())).count()==(splitDryLayout?2:3);
            if (clutch != null && "torqueConverter".equals(clutch.type()) && downstreamCouplings > 1 && !hydraulicDryBranch)
                failures.add("torqueConverter multi-coupling requires an open/locked carrier or locked splitshaft with up to two finite dry axle locks");
            if (clutch != null && "torqueConverter".equals(clutch.type()) && center != null
                    && "lsd".equals(differentialMode(center.device())))
                failures.add("torqueConverter with central LSD is not integrated into the hydraulic solve");
            if (center != null && !lsds.isEmpty() && "viscous".equals(differentialMode(center.device()))
                    && number(center.device(), "viscousExponent", 1) != 1)
                failures.add("nonlinear central viscosity with axle couplings is not supported by the current joint solver");
            if (!lsds.isEmpty() && lsds.stream().anyMatch(a -> "viscous".equals(differentialMode(a.device())))
                    && (center != null || split != null || lsds.size() > 1))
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
                            coupling, p ? link.inputRatio() * link.inputShare() : 0));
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
                            link.wheels(), link.couplingInputFactor(), link.clutchInputFactor(), depth));
                }
                candidates.add(new Drive(engine, clutch, gearbox, links, reactions, lsd, split, center, ranges, lsds,
                        branchCarriers.isEmpty()?null:branchCarriers.getFirst()));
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
            if (drive.wheels().stream().anyMatch(link -> owners.get(link.wheelIndex()) > 1))
                diagnostics.add("Drive '" + drive.engine().name() + "' disabled: a wheel has multiple powertrain paths. Give each wheel one owner.");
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
            if ("electricMotor".equals(drive.engine().type())) {
                diagnostics.add(drive.engine().name()
                        + ": Tawami electric motor model: torque curve * throttle with rotor inertia, friction and direct-drive R/N/D coupling (starts in D; shift down cycles N then R, shift up cycles back to D); battery energy with lift-off/brake regen; electricalEfficiency retained as metadata");
            }
            if (Set.of("frictionClutch","dctGearbox").contains(drive.clutch().type()) && !drive.clutch().parameters().containsKey("clutchTorque")) diagnostics.add("Drive '"
                    + drive.engine().name() + "': clutch capacity inferred from the authored peak engine torque (Tawami policy)");
        }
        return new Build(result, diagnostics, batteries);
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

    private static void walk(Device device, double ratio, double share, Map<Device, List<Device>> children,
                             WheelContainer wheels, Set<Device> seen, List<WheelLink> links,
                             List<ReactionLink> reactions, List<LsdLink> lsds, List<SplitLink> splits,
                             List<CenterLink> centers, List<BranchCarrierLink> branchCarriers, List<String> failures) {
        if (!seen.add(device)) { failures.add("cycle or shared output at " + device.name()); return; }
        List<Device> outputs = children.get(device);
        double inputRatio = ratio;
        int firstWheel = links.size();
        if (Set.of("shaft","differential","torsionReactor").contains(device.type())) ratio *= number(device, "gearRatio", 1);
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
            if (found == -1) failures.add("missing wheel '" + name + "'");
            else links.add(new WheelLink(found, ratio, share));
        } else if (Set.of("shaft", "torsionReactor", "rangeBox").contains(device.type())) {
            int port = outputPort(device);
            if (outputs.size() != 1 || outputs.getFirst().inputIndex() != port) failures.add(device.name() + " ideal connector requires one output on port " + port + " or a wheel endpoint");
            else walk(outputs.getFirst(), ratio, share, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
        } else if ("splitShaft".equals(device.type())) {
            if (share != 1 || outputs.size() != 2 || outputs.stream().filter(d -> d.inputIndex() == 1).count() != 1
                    || outputs.stream().filter(d -> d.inputIndex() == 2).count() != 1) {
                failures.add(device.name() + " splitshaft requires exactly ports 1 and 2 and no upstream differential");
                return;
            }
            int primaryPort = (int) number(device, "primaryOutputID", 1);
            Device primary = outputs.stream().filter(d -> d.inputIndex() == primaryPort).findFirst().orElseThrow();
            Device secondary = outputs.stream().filter(d -> d != primary).findFirst().orElseThrow();
            if (!symmetricAxleBranch(primary, children) || !symmetricAxleBranch(secondary, children)) {
                failures.add(device.name() + " each splitshaft branch requires exactly one symmetric supported axle and two wheel endpoints");
                return;
            }
            int start = links.size();
            walk(primary, ratio, 1, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
            int secondaryStart = links.size();
            walk(secondary, ratio, 1, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
            if (secondaryStart != start + 2 || links.size() != start + 4) failures.add(device.name() + " requires two wheels per axle");
            else splits.add(new SplitLink(device, ratio, start, secondaryStart));
        } else if ("differential".equals(device.type())) {
            if (outputs.size() != 2 || outputs.get(0).inputIndex() + outputs.get(1).inputIndex() != 3
                    || outputs.get(0).inputIndex() == outputs.get(1).inputIndex()
                    || outputs.stream().anyMatch(d -> d.inputIndex() < 1 || d.inputIndex() > 2))
                failures.add(device.name() + " differential requires exactly ports 1 and 2");
            else if (differentialRole(outputs, children) == DifferentialRole.CENTRAL) {
                Device left = outputs.get(0).inputIndex() == 1 ? outputs.get(0) : outputs.get(1);
                Device right = outputs.get(0).inputIndex() == 2 ? outputs.get(0) : outputs.get(1);
                String mode = differentialMode(device);
                if ("open".equals(mode)) {
                    int localCouplings=lsds.size();
                    int start=links.size();
                    walk(left, ratio, share * .5, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
                    int second=links.size();
                    walk(right, ratio, share * .5, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
                    // Pure open trees already flatten to the ordinary wheel map, at any depth.
                    // A branch descriptor is needed only to admit/route its local couplings.
                    if(lsds.size()>localCouplings && second==start+2 && links.size()==second+2)
                        branchCarriers.add(new BranchCarrierLink(device,ratio,start,second,.5));
                    return;
                }
                if (device.parameters().containsKey("diffTorqueSplit")
                        && (!finite(device.parameters().get("diffTorqueSplit"))
                        || number(device,"diffTorqueSplit",0)<=0 || number(device,"diffTorqueSplit",1)>=1)) {
                    failures.add(device.name() + " central diffTorqueSplit must be finite strictly between 0 and 1");
                    return;
                }
                if (!("lsd".equals(mode) || "viscous".equals(mode) || DifferentialLockPolicy.applies(device.parameters()))) {
                    failures.add(device.name() + " central differential mode '" + mode + "' is unsupported");
                    return;
                }
                if("dually".equals(mode)) {
                    failures.add(device.name()+" dually mode is a local two-wheel lock, not a branch-carrier mode"); return;
                }
                if (DifferentialLockPolicy.applies(device.parameters())
                        && device.parameters().containsKey("diffTorqueSplit") && number(device,"diffTorqueSplit",.5)!=.5) {
                    failures.add(device.name() + " central lock supports only symmetric diffTorqueSplit=0.5");
                    return;
                }
                if (share != 1 || !symmetricAxleBranch(left, children) || !symmetricAxleBranch(right, children)) {
                    failures.add(device.name() + " central coupling requires two symmetric supported axles and no upstream differential");
                    return;
                }
                double weight = number(device, "diffTorqueSplit", .5);
                int start = links.size();
                walk(left, ratio, weight, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
                int second = links.size();
                walk(right, ratio, 1 - weight, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
                if (second != start + 2 || links.size() != start + 4) failures.add(device.name() + " requires two wheels per axle");
                else centers.add(new CenterLink(device, ratio, start, second, weight));
            } else if (differentialRole(outputs, children) == DifferentialRole.AXLE) {
                String mode = differentialMode(device);
                if (!("lsd".equals(mode) || "viscous".equals(mode) || DifferentialLockPolicy.applies(device.parameters()))) {
                    for (Device output : outputs) walk(output, ratio, share * .5, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
                    return;
                }
                if (device.parameters().containsKey("diffTorqueSplit")
                        && (!finite(device.parameters().get("diffTorqueSplit")) || number(device,"diffTorqueSplit",0) != .5)) {
                    failures.add(device.name() + " axle differential supports only symmetric diffTorqueSplit=0.5");
                    return;
                }
                Device left = outputs.get(0).inputIndex() == 1 ? outputs.get(0) : outputs.get(1);
                Device right = outputs.get(0).inputIndex() == 2 ? outputs.get(0) : outputs.get(1);
                int leftIndex = links.size();
                walk(left, ratio, share * .5, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
                int rightIndex = links.size();
                walk(right, ratio, share * .5, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
                if (rightIndex != leftIndex + 1 || links.size() != rightIndex + 1)
                    failures.add(device.name() + " LSD requires one wheel per output and no nested differential");
                else lsds.add(new LsdLink(device, ratio, leftIndex, rightIndex,
                        links.get(leftIndex).ratio() / ratio, links.get(rightIndex).ratio() / ratio));
            } else if ("open".equals(differentialMode(device))) {
                for (Device output : outputs) walk(output, ratio, share * .5, children, wheels, seen, links, reactions, lsds, splits, centers, branchCarriers, failures);
            } else failures.add(device.name() + " differential has unsupported topology for mode " + differentialMode(device));
        } else failures.add("unsupported downstream topology at " + device.name());
        if ("torsionReactor".equals(device.type()) && links.size() > firstWheel)
            reactions.add(new ReactionLink(device, inputRatio, share, links.subList(firstWheel, links.size())));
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
            case "electricMotor" -> {
                positive(device, "inertia", true, errors);
                positive(device, "maxRPM", true, errors);
                if (!validTorque(device.parameters().get("torque")))
                    errors.add("torque requires a finite nonnegative scalar or increasing [RPM,torque] curve");
                for (String field : List.of("friction", "dynamicFriction", "maxRegenTorque", "maxRegenPower", "maximumWantedRegenTorque"))
                    nonnegative(device, field, false, errors);
                if (device.parameters().containsKey("gearRatio")
                        && (!finite(device.parameters().get("gearRatio")) || number(device, "gearRatio", 0) == 0))
                    errors.add("gearRatio must be finite and nonzero");
                for (String field : List.of("tawamiDischargeEfficiency", "tawamiRegenEfficiency")) {
                    if (device.parameters().containsKey(field)
                            && (!finite(device.parameters().get(field)) || number(device, field, 0) <= 0
                                || number(device, field, 2) > 1))
                        errors.add(field + " must be finite in (0,1]");
                }
            }
            case "electricBattery" -> {
                positive(device, "batteryCapacity", true, errors);
                nonnegative(device, "startingCapacity", false, errors);
                for (String field : List.of("tawamiDischargeEfficiency", "tawamiRegenEfficiency")) {
                    if (device.parameters().containsKey(field)
                            && (!finite(device.parameters().get(field)) || number(device, field, 0) <= 0
                                || number(device, field, 2) > 1))
                        errors.add(field + " must be finite in (0,1]");
                }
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
                        if (device.parameters().containsKey("diffTorqueSplit") && (!finite(device.parameters().get("diffTorqueSplit"))
                                || number(device, "diffTorqueSplit", 0) <= 0 || number(device, "diffTorqueSplit", 1) >= 1))
                            errors.add("central diffTorqueSplit must be finite strictly between 0 and 1");
                    } else if ("open".equals(differentialMode(device)) && device.parameters().containsKey("diffTorqueSplit")
                            && (!finite(device.parameters().get("diffTorqueSplit")) || number(device,"diffTorqueSplit",0) != .5))
                        errors.add("open differential subset supports only symmetric diffTorqueSplit=0.5");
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
    private static boolean rootInput(Device d) {
        return d.inputName() == null || d.inputName().isBlank()
                || ("combustionEngine".equals(d.type()) || "electricMotor".equals(d.type()))
                && "dummy".equals(d.inputName()) && d.inputIndex() == 0;
    }
    private static double torquePeak(Object value) {
        if (finite(value)) return Math.max(0, ((Number) value).doubleValue());
        if (!(value instanceof List<?> points)) return 0;
        int first = !points.isEmpty() && points.getFirst() instanceof List<?> row
                && !row.isEmpty() && row.getFirst() instanceof String ? 1 : 0;
        double peak = 0;
        for (int index = first; index < points.size(); index++) {
            if (points.get(index) instanceof List<?> point && point.size() >= 2 && finite(point.get(1)))
                peak = Math.max(peak, ((Number) point.get(1)).doubleValue());
        }
        return peak;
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
