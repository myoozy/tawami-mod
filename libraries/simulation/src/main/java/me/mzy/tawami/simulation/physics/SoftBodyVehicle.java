package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.input.DriverInputFilter;
import me.mzy.tawami.simulation.physics.electrics.ElectricBus;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import me.mzy.tawami.simulation.physics.powertrain.PowertrainSystem;
import org.joml.Vector3d;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

public class SoftBodyVehicle {
    public static final float KINDA_SMALL_NUMBER = PhysicsWorld.KINDA_SMALL_NUMBER;
    public static final int MAX_AABB_SIZE = PhysicsWorld.MAX_AABB_SIZE;
    /** Numerical safety ceiling; Minecraft blocks and physics distances are treated as metres. */
    public static final float MAX_NODE_SPEED = 343.0f;
    final int brakeInputSignalId;
    final int parkingBrakeInputSignalId;
    /** The currently tracked Minecraft anchor; null while this soft body is retained asleep. */
    public final float[] localOriginShift = new float[3];
    /** Fixed interaction-box side and rotation-safe visibility cap, derived at assembly time. */
    public double interactionBoundsSide = 1.0;
    public double renderBoundsMaxSpan = 4.0;
    public int vehicleId = -1;
    public int globalNodeOffset = 0;

    public final NodeContainer nodes = new NodeContainer();
    public final ElectricBus electrics = new ElectricBus();
    public final BeamContainer normalBeams = new BeamContainer();
    // Package-local controls for paired research runs, set only before stepping.
    float normalHardeningRatio = 1.0f;
    boolean linearNormalHardening;

    public final CouplerContainer couplers = new CouplerContainer();
    private final ArrayDeque<LatchToggle> pendingLatchToggles = new ArrayDeque<>();
    private final List<ActiveLatchOpening> latchOpenings = new ArrayList<>();
    private List<LatchHandle> latchHandles = List.of();
    private List<LatchTrigger> latchTriggers = List.of();
    public final HydroContainer hydros = new HydroContainer();
    /** Support beams do not honour dampCutoffHz, matching the documented BeamNG beam types. */
    public final BeamContainer supportBeams = new BeamContainer(false);
    public final BoundedBeamContainer boundedBeams = new BoundedBeamContainer();
    public final LBeamContainer lBeams = new LBeamContainer();
    public final AnisotropicBeamContainer anisotropicBeams = new AnisotropicBeamContainer();
    public final TriangleContainer triangles = new TriangleContainer();
    public final TorsionBarContainer torsionbars = new TorsionBarContainer();
    public final TorsionHydroContainer torsionHydros = new TorsionHydroContainer();
    public final SlideNodeContainer slidenodes = new SlideNodeContainer();
    public final WheelContainer wheels = new WheelContainer(this);
    public final PowertrainSystem powertrain = new PowertrainSystem(this);
    /** Standalone BeamNG adaptive damper actuator backend; no drive-mode/electrics dependency. */
    public final AdaptiveDamperActuators adaptiveDampers = new AdaptiveDamperActuators(this);
    public final DriverInputFilter driverInputs = new DriverInputFilter(electrics);
    private final VehicleInternalForceSolver internalForceSolver = new VehicleInternalForceSolver(this);
    private DeformationObserver deformationObserver;

    @FunctionalInterface
    interface DeformationObserver {
        void triggered(BeamContainer beams, int beam, double restLength, float referenceLength, double strain);
    }

    /** Optional read-only observer, configured while this vehicle's physics is idle. */
    void setDeformationObserver(DeformationObserver observer) {
        deformationObserver = observer;
    }
    public final LampCircuit lamps = new LampCircuit();
    public final FlexbodyContainer flexbodies = new FlexbodyContainer();
    public final PropContainer props = new PropContainer();
    public final VehicleCameraData cameras = new VehicleCameraData();
    public final PhysicsRenderTimeline renderTimeline = new PhysicsRenderTimeline();
    /** Invalidates persistent contact sides when this vehicle's geometry is restored. */
    long collisionResetRevision;
    final CollisionChunkIndex collisionChunks = new CollisionChunkIndex(this);
    final SelfCollisionIslandIndex selfCollisionIslands = new SelfCollisionIslandIndex(this);
    private BeamGraph beamGraph;

    private TerrainBounds[] terrainBounds = new TerrainBounds[0];

    SelfContactClearance selfContactClearance = SelfContactClearance.EMPTY;

    /** Adaptive damper controllers parsed during assembly; registered by {@link #finalizePhysicsSetup()}. */
    private List<AdaptiveDamperSpec> adaptiveDamperSpecs = List.of();

    public java.util.Map<String, List<BeamPointer>> breakGroupMap = new java.util.HashMap<>();
    private final java.util.Set<String> triggeredBreakGroups = new java.util.HashSet<>();
    private final Set<String> triggeredDeformGroups = ConcurrentHashMap.newKeySet();
    boolean physicsEventTraceEnabled;
    long physicsEventTraceBreakCommitNanos;
    final InternalForceProfile internalForceProfile = new InternalForceProfile();

    private final float[] riderAnchorScratch = new float[3];

    // Written once by this vehicle's broad-phase task and consumed after the
    // parallel candidate-generation barrier. Primitive fields keep collision
    // diagnostics allocation-free inside the hot loop.
    int collisionCandidateSapHits;
    int collisionCandidateStored;
    int collisionCandidateDropped;
    int collisionChunkPairTests;
    int collisionChunkPairOverlaps;
    int collisionChunkPairProductive;
    long collisionFinePairTests;

    public double entityX = 0.0;
    public double entityY = 0.0;
    public double entityZ = 0.0;

    void publishLights(double seconds) {
        boolean reverse = powertrain.driveCount() > 0
                && powertrain.authoredGearRatio(0, powertrain.selectedGear(0)) < 0;
        lamps.advance(seconds, driverInputs.get(brakeInputSignalId), reverse, powertrain.engineRunning());
    }

    public SoftBodyVehicle(String vehicleNamespace) {
        electrics.register(ElectricSignals.STEERING_INPUT);
        brakeInputSignalId = electrics.register(ElectricSignals.BRAKE_INPUT);
        parkingBrakeInputSignalId = electrics.register(ElectricSignals.PARKING_BRAKE_INPUT);
        flexbodies.vehicleNamespace = vehicleNamespace != null ? vehicleNamespace : "test";
    }

    /** Captured by the host before a step; workers never read a live entity. */
    public void setWorldOrigin(double x, double y, double z) {
        entityX = x;
        entityY = y;
        entityZ = z;
    }

    /** Recentres local nodes; the host publishes the resulting origin shift. */
    public void updateLocalOriginCache() {
        nodes.getMedianPosition(localOriginShift);
        nodes.moveNodes(-localOriginShift[0], -localOriginShift[1], -localOriginShift[2]);
    }

    /*
    Must call updateLocalOriginCache before
     */


    /**
     * Resolves the current local rider anchor.  A real driver camera is an eye
     * anchor; vehicles without one fall back to the robust node median, which
     * is treated as a feet anchor so it cannot place the rider below the body.
     *
     * @param out receives local x/y/z
     * @return true when {@code out} is a driver eye position, false when it is
     *         the median fallback feet position
     */
    public boolean resolveRiderAnchor(float[] out) {
        if (out == null || out.length < 3) {
            throw new IllegalArgumentException("rider anchor output must hold three values");
        }
        if (cameras.sampleDriver(nodes.posX, nodes.posY, nodes.posZ, nodes.count, out)) return true;

        nodes.getMedianPosition(riderAnchorScratch);
        out[0] = riderAnchorScratch[0];
        out[1] = riderAnchorScratch[1];
        out[2] = riderAnchorScratch[2];
        return false;
    }

    /**
     * Body pitch and roll in degrees, measured from the vehicle's authored
     * {@code refNodes} triple. This project's forward axis runs {@code back -> ref}
     * and its left axis runs {@code ref -> left}. Historical convention
     * cross-checks remain recorded in {@code SOURCE_PROVENANCE.md}.
     *
     * <p>Pitch is the angle of the longitudinal axis above horizontal, positive
     * nose-up; roll is the angle of the lateral axis, positive when the left side is
     * up. Each value is the corresponding axis' elevation above the world's
     * horizontal plane, computed from its normalized +Y component. This is a
     * project diagnostic, not a certification of another simulator's readout.
     *
     * @param out receives {@code {pitch, roll}}; must hold at least two elements
     * @return false when the vehicle has no usable ref nodes, leaving {@code out} alone
     */
    public boolean bodyAttitudeDeg(float[] out) {
        VehicleCameraData.RefNodes refs = cameras.refNodes();
        if (!sampleBodyForward(refs)) return false;
        int r = refs.ref(), l = refs.left();
        if (l < 0 || l >= nodes.count) return false;

        double lx = nodes.posX[l] - nodes.posX[r];
        double ly = nodes.posY[l] - nodes.posY[r];
        double lz = nodes.posZ[l] - nodes.posZ[r];
        double leftLength = Math.sqrt(lx * lx + ly * ly + lz * lz);
        if (!Double.isFinite(leftLength) || leftLength < MIN_BODY_AXIS_LENGTH) return false;

        // Minecraft's world up is +Y, so the sine of each axis' elevation above
        // horizontal is just its normalised Y component.
        out[0] = (float) Math.toDegrees(Math.asin(Math.clamp(bodyForwardY, -1.0, 1.0)));
        out[1] = (float) Math.toDegrees(Math.asin(Math.clamp(ly / leftLength, -1.0, 1.0)));
        return true;
    }

    /**
     * Longitudinal acceleration in g, positive accelerating forward, projected onto the
     * body's forward axis ({@code back -> ref} of the same refNodes triple the attitude
     * uses). Sampled once per physics step by {@link #sampleMotion}.
     *
     * <p>It has to be a centre-of-mass velocity difference, not a force sum: the contact
     * phase applies its impulses straight to the node velocities, so those forces never
     * appear in {@code nodes.force*} and a force-based readout misses the traction
     * entirely (it read 0.02 g under full throttle).
     *
     * <p>Pairs with {@link #bodyAttitudeDeg}: if a pitch difference comes with an equal
     * acceleration difference then the longitudinal force is what differs and the torque
     * reaction is innocent; if only the pitch moves, the reaction is confirmed.
     */
    public float longitudinalAccelG;
    /** HUD speed magnitude, from the existing once-per-step COM sample; not wheel speed. */
    public volatile float bodySpeedMps;

    private final float[] previousComVelocity = new float[3];
    private boolean hasPreviousComVelocity;
    private static final double MIN_BODY_AXIS_LENGTH = 1.0e-9;
    private double bodyForwardX, bodyForwardY, bodyForwardZ;
    private double horizontalSpeedMps;
    private double sideslipRadians = Double.NaN;

    public double horizontalSpeedMps() { return horizontalSpeedMps; }
    /** Horizontal COM slip angle, or NaN when the reference axis is unavailable. */
    public double sideslipRadians() { return sideslipRadians; }

    private boolean sampleBodyForward(VehicleCameraData.RefNodes refs) {
        if (refs == null) return false;
        int r = refs.ref(), b = refs.back();
        if (r < 0 || b < 0 || r >= nodes.count || b >= nodes.count) return false;
        double x = nodes.posX[r] - nodes.posX[b];
        double y = nodes.posY[r] - nodes.posY[b];
        double z = nodes.posZ[r] - nodes.posZ[b];
        double length = Math.sqrt(x * x + y * y + z * z);
        if (!Double.isFinite(length) || length < MIN_BODY_AXIS_LENGTH) return false;
        bodyForwardX = x / length;
        bodyForwardY = y / length;
        bodyForwardZ = z / length;
        return true;
    }

    /** Samples the centre-of-mass acceleration for the HUD; once per physics step. */
    public void sampleMotion(double dt) {
        if (dt <= 0.0 || nodes.count == 0) return;

        double totalMass = 0.0;
        double vx = 0.0, vy = 0.0, vz = 0.0;
        for (int i = 0; i < nodes.count; i++) {
            double mass = nodes.mass[i];
            totalMass += mass;
            vx += nodes.velX[i] * mass;
            vy += nodes.velY[i] * mass;
            vz += nodes.velZ[i] * mass;
        }
        if (totalMass < 1.0e-9) return;
        vx /= totalMass; vy /= totalMass; vz /= totalMass;
        bodySpeedMps=(float)Math.sqrt(vx*vx+vy*vy+vz*vz);

        horizontalSpeedMps = Math.hypot(vx, vz);
        boolean hasAxis = sampleBodyForward(cameras.refNodes());
        sideslipRadians = hasAxis && Math.hypot(bodyForwardX, bodyForwardZ) > MIN_BODY_AXIS_LENGTH
                && horizontalSpeedMps > MIN_BODY_AXIS_LENGTH
                ? Math.atan2(bodyForwardX * vz - bodyForwardZ * vx, bodyForwardX * vx + bodyForwardZ * vz)
                : Double.NaN;
        if (!hasPreviousComVelocity) {
            previousComVelocity[0] = (float) vx;
            previousComVelocity[1] = (float) vy;
            previousComVelocity[2] = (float) vz;
            hasPreviousComVelocity = true;
            return;
        }

        double ax = (vx - previousComVelocity[0]) / dt;
        double ay = (vy - previousComVelocity[1]) / dt;
        double az = (vz - previousComVelocity[2]) / dt;
        previousComVelocity[0] = (float) vx;
        previousComVelocity[1] = (float) vy;
        previousComVelocity[2] = (float) vz;

        longitudinalAccelG = hasAxis
                ? (float) ((ax * bodyForwardX + ay * bodyForwardY + az * bodyForwardZ) / 9.80665) : 0;
    }

    /** Clears the motion sampler so a reset does not report a spike across the gap. */
    public void resetMotionSample() {
        hasPreviousComVelocity = false;
        longitudinalAccelG = 0.0f;
        bodySpeedMps=0;
        horizontalSpeedMps = 0;
        sideslipRadians = Double.NaN;
    }

    public void updateBeamPrecompression(double dt) {
        float fDt = (float) dt;
        normalBeams.updatePrecompression(fDt);
        supportBeams.updatePrecompression(fDt);
        boundedBeams.updatePrecompression(fDt);
        lBeams.updatePrecompression(fDt);
        anisotropicBeams.updatePrecompression(fDt);
    }

    public void addNode(PhysicsSpecs.NodeSpec spec) {
        nodes.addNode(spec);
    }

    /**
     * Create physical beam constraint between two existing nodes
     */
    public void addBeam(PhysicsSpecs.BeamSpec spec) {
        addBeam(spec, Float.MAX_VALUE, Float.MAX_VALUE);
    }

    public void addBeam(PhysicsSpecs.BeamSpec spec, float compression, float expansion) {
        addBeamInternal(spec, compression, expansion);
    }

    /** Adds a non-elastic, two-node coupler without changing the beam topology. */
    public boolean addCoupler(PhysicsSpecs.CouplerSpec spec) {
        return addCoupler(spec, null);
    }

    public boolean addCoupler(PhysicsSpecs.CouplerSpec spec, String latchGroup) {
        Integer n1 = nodes.nameToIndex.get(spec.name1());
        Integer n2 = nodes.nameToIndex.get(spec.name2());
        if (n1 == null || n2 == null || n1.equals(n2)) return false;
        couplers.add(spec, n1, n2, latchGroup);
        return true;
    }

    public record LatchHandle(int node, double radius, String latchGroup, int pushFrom, float openSpeed) {}

    private record LatchToggle(LatchHandle handle, boolean assistPanel, String mustReleaseFirst) {}
    private record ActiveLatchOpening(String group, int panelPart, LatchOpeningAssist assist) {}

    public List<LatchHandle> latchHandles() {
        return latchHandles;
    }

    public void setLatchHandles(List<LatchHandle> handles) {
        latchHandles = List.copyOf(handles);
    }

    public List<LatchTrigger> latchTriggers() {
        return latchTriggers;
    }

    public void setLatchTriggers(List<LatchTrigger> triggers) {
        latchTriggers = List.copyOf(triggers);
    }

    /** Enqueue from the host thread. The next prepared step applies each toggle once. */
    public void queueLatchToggle(LatchHandle handle) {
        queueLatchToggle(handle, false);
    }

    public void queueLatchToggle(LatchHandle handle, boolean assistPanel) {
        pendingLatchToggles.addLast(new LatchToggle(handle, assistPanel, null));
    }

    public void queueLatchToggle(LatchTrigger trigger) {
        pendingLatchToggles.addLast(new LatchToggle(
                trigger.handle(), true, trigger.mustReleaseFirst()));
    }

    void applyLatchToggles() {
        LatchToggle toggle;
        while ((toggle = pendingLatchToggles.pollFirst()) != null) {
            LatchHandle handle = toggle.handle();
            String group = handle.latchGroup();
            if (toggle.mustReleaseFirst() != null && couplers.isLatchGroupEngaged(group)
                    && couplers.isLatchGroupEngaged(toggle.mustReleaseFirst())) continue;
            int panelPart = nodes.partId[handle.node()];
            latchOpenings.removeIf(opening -> opening.group().equals(group));
            if (!couplers.toggleLatchGroup(group, toggle.assistPanel())) {
                if (couplers.hasLatchGroup(group)) {
                    // Closing any latch on a panel cancels lingering opening assist on that panel
                    // (e.g. closing a two-stage hood via its primary latch).
                    latchOpenings.removeIf(opening -> opening.panelPart() == panelPart);
                }
                continue;
            }
            if (toggle.assistPanel()) {
                // Only assist full opening once every latch holding this panel has released.
                if (!couplers.hasOtherEngagedLatchOnPart(group, panelPart, nodes)) {
                    var assist = LatchOpeningAssist.find(this, handle.node(), handle.pushFrom());
                    if (assist != null) latchOpenings.add(new ActiveLatchOpening(group, panelPart, assist));
                }
            } else if (handle.pushFrom() >= 0 && handle.openSpeed() > 0.0f) {
                pushLatchOpen(handle);
            }
        }
    }

    void applyLatchOpeningForces(float dt) {
        for (int i = 0; i < latchOpenings.size();) {
            var opening = latchOpenings.get(i);
            if (couplers.canPushLatchOpen(opening.group()) && opening.assist().apply(nodes, boundedBeams, dt)) {
                i++;
            } else {
                latchOpenings.remove(i);
            }
        }
    }

    private void pushLatchOpen(LatchHandle handle) {
        int door = handle.node();
        int body = handle.pushFrom();
        float doorMass = nodes.mass[door];
        float bodyMass = nodes.mass[body];
        if (!(doorMass > KINDA_SMALL_NUMBER) || !(bodyMass > KINDA_SMALL_NUMBER)) return;
        Vector3d normal = new Vector3d(nodes.posX[door] - nodes.posX[body],
                nodes.posY[door] - nodes.posY[body], nodes.posZ[door] - nodes.posZ[body]);
        if (!(normal.lengthSquared() > KINDA_SMALL_NUMBER * KINDA_SMALL_NUMBER)
                || !normal.isFinite()) return;
        normal.normalize();

        float speed = Math.min(handle.openSpeed(), MAX_NODE_SPEED);
        float doorSpeed = speed * (bodyMass / (bodyMass + doorMass));
        float bodySpeed = speed * (doorMass / (bodyMass + doorMass));
        nodes.velX[door] += (float) (normal.x * doorSpeed);
        nodes.velY[door] += (float) (normal.y * doorSpeed);
        nodes.velZ[door] += (float) (normal.z * doorSpeed);
        nodes.velX[body] -= (float) (normal.x * bodySpeed);
        nodes.velY[body] -= (float) (normal.y * bodySpeed);
        nodes.velZ[body] -= (float) (normal.z * bodySpeed);
    }

    public void addHydro(PhysicsSpecs.HydroSpec spec) {
        addHydro(spec, Float.MAX_VALUE, Float.MAX_VALUE);
    }

    public void addHydro(PhysicsSpecs.HydroSpec spec, float compression, float expansion) {
        BeamPointer beam = addBeamInternal(spec.beam(), compression, expansion);
        if (beam != null) {
            hydros.addHydro(spec, beam.index, normalBeams, electrics);
        }
    }

    private BeamPointer addBeamInternal(PhysicsSpecs.BeamSpec spec, float compression, float expansion) {
        beamGraph = null;
        String name1 = spec.name1();
        String name2 = spec.name2();
        if (nodes.nameToIndex.containsKey(name1) && nodes.nameToIndex.containsKey(name2)) {
            int n1 = nodes.nameToIndex.get(name1);
            int n2 = nodes.nameToIndex.get(name2);
            double dx = nodes.posX[n2] - nodes.posX[n1];
            double dy = nodes.posY[n2] - nodes.posY[n1];
            double dz = nodes.posZ[n2] - nodes.posZ[n1];
            double dist = Math.sqrt(dx*dx + dy*dy + dz*dz);

            nodes.degree[n1]++;
            nodes.degree[n2]++;

            BeamContainer container;
            int beamIdx;

            if (spec.type() == BeamContainer.BEAM_SUPPORT) {

                beamIdx = supportBeams.addBeam(spec, n1, n2, (float) dist);
                container = supportBeams;

            } else if (spec.type() == BeamContainer.BEAM_BOUNDED) {

                beamIdx = boundedBeams.addBeam(spec, n1, n2, (float) dist);
                container = boundedBeams;

            } else if (spec.type() == BeamContainer.BEAM_LBEAM && nodes.nameToIndex.containsKey(spec.name3())) {

                int n3 = nodes.nameToIndex.get(spec.name3());
                nodes.degree[n3]++;
                double node12Dist = dist;
                dx = nodes.posX[n3] - nodes.posX[n1];
                dy = nodes.posY[n3] - nodes.posY[n1];
                dz = nodes.posZ[n3] - nodes.posZ[n1];
                double node13Dist = Math.sqrt(dx*dx + dy*dy + dz*dz);
                dx = nodes.posX[n3] - nodes.posX[n2];
                dy = nodes.posY[n3] - nodes.posY[n2];
                dz = nodes.posZ[n3] - nodes.posZ[n2];
                double node23Dist = Math.sqrt(dx*dx + dy*dy + dz*dz);
                beamIdx = lBeams.addBeam(spec, n1, n2, n3,
                        (float) node12Dist, (float) node13Dist, (float) node23Dist);
                container = lBeams;

            } else if (spec.type() == BeamContainer.BEAM_ANISOTROPIC) {

                beamIdx = anisotropicBeams.addBeam(spec, n1, n2, (float) dist);
                container = anisotropicBeams;

            } else {

                beamIdx = normalBeams.addBeam(spec, n1, n2, (float) dist);
                container = normalBeams;

            }

            container.setPlasticLimits(beamIdx, compression, expansion);
            if (spec.breakGroups() != null && !spec.breakGroups().isEmpty()) {
                for (String bg : spec.breakGroups()) {
                    this.breakGroupMap
                            .computeIfAbsent(bg, k -> new java.util.ArrayList<>())
                            .add(new BeamPointer(container, beamIdx));
                }
            }
            return new BeamPointer(container, beamIdx);
        }
        return null;
    }

    /**
     * Register collision triangle face composed of three nodes
     */
    public void addTriangle(PhysicsSpecs.TriangleSpec spec) {
        String name1 = spec.name1();
        String name2 = spec.name2();
        String name3 = spec.name3();
        if (nodes.nameToIndex.containsKey(name1) && nodes.nameToIndex.containsKey(name2) && nodes.nameToIndex.containsKey(name3)) {
            int n1 = nodes.nameToIndex.get(name1);
            int n2 = nodes.nameToIndex.get(name2);
            int n3 = nodes.nameToIndex.get(name3);

            triangles.addTriangle(spec, n1, n2, n3);
        }
    }

    /**
     * Spawn torsion bar joint with four control nodes and physical properties
     */
    public void addTorsionBar(PhysicsSpecs.TorsionBarSpec spec) {
        addTorsionBarInternal(spec);
    }

    public void addTorsionHydro(PhysicsSpecs.TorsionHydroSpec spec) {
        int torsionBarIndex = addTorsionBarInternal(spec.torsionBar());
        if (torsionBarIndex >= 0) {
            torsionHydros.addTorsionHydro(spec, torsionBarIndex, torsionbars, electrics);
        }
    }

    private int addTorsionBarInternal(PhysicsSpecs.TorsionBarSpec spec) {
        String name1 = spec.name1();
        String name2 = spec.name2();
        String name3 = spec.name3();
        String name4 = spec.name4();

        // Verify all node exists
        if (nodes.nameToIndex.containsKey(name1) && nodes.nameToIndex.containsKey(name2) &&
                nodes.nameToIndex.containsKey(name3) && nodes.nameToIndex.containsKey(name4)) {

            int n1 = nodes.nameToIndex.get(name1);
            int n2 = nodes.nameToIndex.get(name2);
            int n3 = nodes.nameToIndex.get(name3);
            int n4 = nodes.nameToIndex.get(name4);

            return torsionbars.addTorsionBar(spec, n1, n2, n3, n4, nodes);
        }
        return -1;
    }

    /**
     * Calculate closest rail segment and add sliding node constraint
     */
    public void addSlideNode(PhysicsSpecs.SlideNodeSpec spec) {
        String node = spec.node();
        String[] railNodes = spec.railNodes();
        if (!nodes.nameToIndex.containsKey(node)) return;
        int nId = nodes.nameToIndex.get(node);

        int bestA = -1;
        int bestB = -1;
        double minDist = Double.MAX_VALUE;
        double bestRestDist = 0;

        // Geometry pre-calculate: find nearest rail segment
        for (int i = 0; i < railNodes.length - 1; i++) {
            if (!nodes.nameToIndex.containsKey(railNodes[i]) || !nodes.nameToIndex.containsKey(railNodes[i+1])) continue;
            int aId = nodes.nameToIndex.get(railNodes[i]);
            int bId = nodes.nameToIndex.get(railNodes[i+1]);

            double nx = nodes.posX[nId], ny = nodes.posY[nId], nz = nodes.posZ[nId];
            double ax = nodes.posX[aId], ay = nodes.posY[aId], az = nodes.posZ[aId];
            double bx = nodes.posX[bId], by = nodes.posY[bId], bz = nodes.posZ[bId];

            double abx = bx - ax, aby = by - ay, abz = bz - az;
            double anx = nx - ax, any = ny - ay, anz = nz - az;
            double ab_sq = abx*abx + aby*aby + abz*abz;
            double dist = 0.0;

            if (ab_sq > 1e-8) {
                double t = (anx*abx + any*aby + anz*abz) / ab_sq;
                if (t < 0.0) t = 0.0;
                if (t > 1.0) t = 1.0;
                double px = ax + t * abx;
                double py = ay + t * aby;
                double pz = az + t * abz;
                double pnx = nx - px, pny = ny - py, pnz = nz - pz;
                dist = Math.sqrt(pnx*pnx + pny*pny + pnz*pnz);
            } else {
                dist = Math.sqrt(anx*anx + any*any + anz*anz);
            }

            if (dist < minDist) {
                minDist = dist;
                bestA = aId;
                bestB = bId;
                bestRestDist = dist;
            }
        }

        // Pass calculated index data to slide node container
        if (bestA != -1 && bestB != -1) {
            slidenodes.addSlideNode(spec, nId, bestA, bestB, (float) bestRestDist);
        }
    }

    /**
     * Hands the parsed adaptive damper controllers to the vehicle. They are
     * registered in {@link #finalizePhysicsSetup()}, once every named beam exists.
     */
    public void setAdaptiveDamperSpecs(List<AdaptiveDamperSpec> specs) {
        this.adaptiveDamperSpecs = specs == null ? List.of() : List.copyOf(specs);
    }

    public void finalizePhysicsSetup() {
        powertrain.finalizeSetup();
        beamGraph = BeamGraph.from(this);
        flexbodies.compileGroupsCSR(nodes);
        triangles.buildBreakIndices();
        selfCollisionIslands.rebuildNow();
        flexbodies.captureRestTopology(nodes);
        collisionChunks.rebuild();

        // Actuators address beams by their authored name, so the lookup must be
        // built only once every beam of every selected part exists.
        boundedBeams.rebuildNameIndex();
        adaptiveDampers.registerAll(adaptiveDamperSpecs);

        selfContactClearance = SelfContactClearance.fromAssembly(this);

        VehicleStabilityAllocator.limit(this, PhysicsWorld.invPhysicsDT, 0.90f);

        // Every channel is now bounded by the cutoff-aware stability ceiling, so the
        // neutral mode (when authored) can be applied without exceeding the budget.
        adaptiveDampers.applyDefaultModes();
    }

    boolean excludesSelfContact(int node, int a, int b, int c) {
        return node == a || node == b || node == c
                || selfCollisionIslands.sameSuperIsland(node, a, b, c);
    }

    /** Immutable authored beam topology, rebuilt after vehicle assembly. */
    public BeamGraph beamGraph() {
        if (beamGraph == null || beamGraph.nodeCount() != nodes.count) {
            beamGraph = BeamGraph.from(this);
        }
        return beamGraph;
    }

    /**
     * Diagnostic only: re-registers and re-solves the stability limiter, then
     * reports how the budget at {@code node} is distributed across its constraints.
     * Writes nothing back to any container, so it is safe to call after assembly.
     */
    List<DirectionalStabilityLimiter.NodePressure> debugBudgetPressureAt(
            int node, float invDt, float safetyFraction) {
        return VehicleStabilityAllocator.debugBudgetPressureAt(this, node, invDt, safetyFraction);
    }

    /**
     * Constraint id of the first bounded beam under the stability allocator's
     * registration order; lets a diagnostic label the ids returned by
     * {@link #debugBudgetPressureAt}.
     */
    int boundedConstraintOffset() {
        return VehicleStabilityAllocator.boundedConstraintOffset(this);
    }

    /**
     * Reset velocity and deformation state.
     */
    public void reset() {
        collisionResetRevision++;
        triggeredBreakGroups.clear();
        triggeredDeformGroups.clear();
        electrics.resetValues();
        lamps.reset();
        nodes.reset();
        normalBeams.reset();
        couplers.reset();
        pendingLatchToggles.clear();
        latchOpenings.clear();
        hydros.reset(normalBeams);
        supportBeams.reset();
        boundedBeams.reset();
        lBeams.reset();
        anisotropicBeams.reset();
        triangles.reset();
        torsionbars.reset();
        torsionHydros.reset(torsionbars);
        wheels.reset();
        powertrain.reset();
        // Preserve the selected mode, clear pending commands, and re-derive
        // damping from authored values without accumulating mode multipliers.
        adaptiveDampers.reset();
        selfCollisionIslands.markAllDirty();
        flexbodies.restoreRenderTopology();
        resetMotionSample();
        System.out.println("Vehicle reset.");
    }

    /**
     * Clear all physics container data and reset simulation world
     */
    public void clear() {
        selfContactClearance = SelfContactClearance.EMPTY;
        collisionResetRevision++;
        beamGraph = null;
        nodes.clear();
        electrics.clear();
        normalBeams.clear();
        couplers.clear();
        latchHandles = List.of();
        latchTriggers = List.of();
        pendingLatchToggles.clear();
        latchOpenings.clear();
        hydros.clear();
        supportBeams.clear();
        boundedBeams.clear();
        lBeams.clear();
        anisotropicBeams.clear();
        triangles.clear();
        torsionbars.clear();
        torsionHydros.clear();
        slidenodes.clear();
        wheels.clear();
        powertrain.clear();
        adaptiveDampers.clear();
        adaptiveDamperSpecs = List.of();
        lamps.clear();
        flexbodies.clear();
        props.clear();
        cameras.clear();
        renderTimeline.clear();
        breakGroupMap.clear();
        triggeredBreakGroups.clear();
        triggeredDeformGroups.clear();
        selfCollisionIslands.markAllDirty();

        System.out.println("Vehicle data cleared and reset");
    }

    public void scanVoxelSnapshot(double dt, VoxelBlockSampler sampler) {
        if (nodes.count == 0) return;
        int count = selfCollisionIslands.prepareTerrainIslands();
        if (terrainBounds.length < count) {
            int oldSize = terrainBounds.length;
            terrainBounds = Arrays.copyOf(terrainBounds, Math.max(count, oldSize * 2));
            for (int i = oldSize; i < terrainBounds.length; i++) terrainBounds[i] = new TerrainBounds();
        }
        for (int i = 0; i < count; i++) terrainBounds[i].reset();
        for (int i = 0; i < nodes.count; i++) {
            TerrainBounds bounds = terrainBounds[selfCollisionIslands.terrainIsland(i)];
            double x = entityX + nodes.posX[i], y = entityY + nodes.posY[i], z = entityZ + nodes.posZ[i];
            bounds.include(x, y, z);
            bounds.include(x + dt * nodes.velX[i], y + dt * nodes.velY[i], z + dt * nodes.velZ[i]);
        }
        boolean split = false;
        for (int i = 0; i < count; i++) {
            TerrainBounds b = terrainBounds[i];
            if (b.oversized()) split = true;
            else b.scan(sampler);
        }
        if (!split) return;

        // A center clamp can drop both ends. Cover only swept paths in large islands.
        for (int i = 0; i < nodes.count; i++) {
            if (!terrainBounds[selfCollisionIslands.terrainIsland(i)].oversized()) continue;
            double x = entityX + nodes.posX[i], y = entityY + nodes.posY[i], z = entityZ + nodes.posZ[i];
            double dx = dt * nodes.velX[i], dy = dt * nodes.velY[i], dz = dt * nodes.velZ[i];
            double span = Math.max(Math.abs(dx), Math.max(Math.abs(dy), Math.abs(dz)));
            if (!Double.isFinite(span)) continue;
            int steps = Math.max(1, (int)Math.ceil(span / MAX_AABB_SIZE));
            for (int j = 0; j < steps; j++) {
                double from = (double)j / steps, to = (double)(j + 1) / steps;
                pathBounds.reset();
                pathBounds.include(x + dx * from, y + dy * from, z + dz * from);
                pathBounds.include(x + dx * to, y + dy * to, z + dz * to);
                pathBounds.scan(sampler);
            }
        }
    }

    private final TerrainBounds pathBounds = new TerrainBounds();

    private static final class TerrainBounds {
        double minX, minY, minZ, maxX, maxY, maxZ;

        void reset() {
            minX = minY = minZ = Double.POSITIVE_INFINITY;
            maxX = maxY = maxZ = Double.NEGATIVE_INFINITY;
        }

        void include(double x, double y, double z) {
            minX = Math.min(minX, x);
            minY = Math.min(minY, y);
            minZ = Math.min(minZ, z);
            maxX = Math.max(maxX, x);
            maxY = Math.max(maxY, y);
            maxZ = Math.max(maxZ, z);
        }

        boolean oversized() {
            return maxX - minX > MAX_AABB_SIZE || maxY - minY > MAX_AABB_SIZE || maxZ - minZ > MAX_AABB_SIZE;
        }

        void scan(VoxelBlockSampler sampler) {
            int endX = (int)Math.ceil(maxX) + 1;
            int endY = (int)Math.ceil(maxY) + 1;
            int endZ = (int)Math.ceil(maxZ) + 1;
            for (int x = (int)Math.floor(minX) - 1; x <= endX; x++) {
                for (int y = (int)Math.floor(minY) - 1; y <= endY; y++) {
                    for (int z = (int)Math.floor(minZ) - 1; z <= endZ; z++) sampler.sampleBlock(x, y, z);
                }
            }
        }
    }

    public interface VoxelBlockSampler {
        void sampleBlock(int x, int y, int z);
    }

    public void triggerBreakGroup(String groupName) {
        if (!triggeredBreakGroups.add(groupName)) {
            return;
        }

        triangles.breakByGroup(groupName);
        couplers.breakByGroup(groupName);

        List<BeamPointer> linkedBeams = breakGroupMap.get(groupName);
        if (linkedBeams == null) return;

        for (BeamPointer ptr : linkedBeams) {
            breakBeamAt(ptr.container, ptr.index);
        }
    }

    /** Latches a deform group until the vehicle is reset. */
    public void triggerDeformGroup(String groupName) {
        if (groupName != null && !groupName.isEmpty()) {
            triggeredDeformGroups.add(groupName);
        }
    }

    public boolean isDeformGroupTriggered(String groupName) {
        return groupName != null && triggeredDeformGroups.contains(groupName);
    }

    public Set<String> triggeredDeformGroups() {
        return Set.copyOf(triggeredDeformGroups);
    }

    int physicsEventTraceBreakGroupCount() {
        return triggeredBreakGroups.size();
    }

    int physicsEventTraceBrokenBeamCount() {
        return brokenCount(normalBeams) + brokenCount(supportBeams) + brokenCount(boundedBeams)
                + brokenCount(lBeams) + brokenCount(anisotropicBeams);
    }

    private static int brokenCount(BeamContainer container) {
        int result = 0;
        for (int beam = 0; beam < container.count; beam++) {
            if (container.broken[beam]) result++;
        }
        return result;
    }

    /** Evaluates permanent deformation only on beams with a finite damage ratio. */
    void updateDeformGroupTriggers() {
        updateDeformGroupTriggers(normalBeams);
        updateDeformGroupTriggers(supportBeams);
        updateDeformGroupTriggers(boundedBeams);
        updateDeformGroupTriggers(lBeams);
        updateDeformGroupTriggers(anisotropicBeams);
    }

    private void updateDeformGroupTriggers(BeamContainer container) {
        for (int trigger = 0; trigger < container.deformTriggerCount(); trigger++) {
            int beam = container.deformTriggerIndex(trigger);
            if (container.broken[beam] || container.deformGroupTriggered[beam]) continue;

            if (physicsEventTraceEnabled) internalForceProfile.increment(InternalForceProfile.Metric.DEFORM_CHECKS);
            if (container == lBeams) {
                float referenceCos = lBeams.precompressionReference(beam,
                        lBeams.baseCosTheta[beam], lBeams.targetCosTheta[beam]);
                float restCos = lBeams.restCosTheta[beam];
                if (restCos == referenceCos) continue;

                // Compare chords with the same authored legs so elastic motion of
                // those legs cannot amplify or create a permanent angle change.
                double leg1 = authoredNodeDistance(lBeams.node1[beam], lBeams.node3[beam]);
                double leg2 = authoredNodeDistance(lBeams.node2[beam], lBeams.node3[beam]);
                double difference = leg1 - leg2;
                double legProduct = 2.0 * leg1 * leg2;
                double referenceLength = Math.sqrt(difference * difference + legProduct * (1.0 - referenceCos));
                double restLength = Math.sqrt(difference * difference + legProduct * (1.0 - restCos));
                triggerPermanentDeformation(container, beam, restLength, referenceLength);
            } else {
                float referenceLength = container.precompressionReference(beam,
                        container.baseRestLength[beam], container.targetRestLength[beam]);
                triggerPermanentDeformation(container, beam, container.restLength[beam], referenceLength);
            }
        }
    }

    private double authoredNodeDistance(int first, int second) {
        double dx = (double) nodes.baseX[first] - nodes.baseX[second];
        double dy = (double) nodes.baseY[first] - nodes.baseY[second];
        double dz = (double) nodes.baseZ[first] - nodes.baseZ[second];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    private void triggerPermanentDeformation(BeamContainer container, int beam, double restLength,
                                             double referenceLength) {
        if (!(referenceLength > KINDA_SMALL_NUMBER) || !Double.isFinite(referenceLength)) return;
        double strain = Math.abs(restLength / referenceLength - 1.0);
        if (!Double.isFinite(strain) || strain <= container.deformationTriggerRatio[beam]) return;

        container.deformGroupTriggered[beam] = true;
        if (deformationObserver != null) {
            deformationObserver.triggered(container, beam, restLength, (float) referenceLength, strain);
        }
        if (physicsEventTraceEnabled) internalForceProfile.increment(InternalForceProfile.Metric.DEFORM_TRIGGERS);
        triggerDeformGroups(container.assignedDeformGroups[beam]);
    }

    private void triggerDeformGroups(List<String> groups) {
        if (groups == null) return;
        for (String group : groups) {
            triggerDeformGroup(group);
        }
    }

    /**
     * Applies direct beam failures detected during the force-accumulation phase.
     * Keeping this as a separate commit phase prevents beam iteration order from
     * deciding whether another member of the same break group contributes force.
     */
    void commitPendingBeamBreaks() {
        commitPendingBeamBreaks(normalBeams);
        commitPendingBeamBreaks(supportBeams);
        commitPendingBeamBreaks(boundedBeams);
        commitPendingBeamBreaks(lBeams);
        commitPendingBeamBreaks(anisotropicBeams);
    }

    private void commitPendingBeamBreaks(BeamContainer container) {
        int pendingCount = container.pendingBreakCount();
        for (int i = 0; i < pendingCount; i++) {
            breakBeamAt(container, container.pendingBreakIndex(i));
        }
        container.clearPendingBreaks();
    }

    void breakBeamAt(BeamContainer container, int idx) {
        if (container.broken[idx]) return;
        container.broken[idx] = true;
        selfCollisionIslands.markBeamBroken(container, idx);
        container.deformGroupTriggered[idx] = true;
        triggerDeformGroups(container.assignedDeformGroups[idx]);
        if (!container.disableTriangleBreaking[idx]) {
            triangles.breakByEdge(container.node1[idx], container.node2[idx]);
        }
        if (container.breakGroupType[idx] == 0) {
            if (container.assignedBreakGroups != null && container.assignedBreakGroups[idx] != null) {
                for (String bg : container.assignedBreakGroups[idx]) {
                    this.triggerBreakGroup(bg);
                }
            }
            int wheelIdx = container.wheelId[idx];
            wheels.deflateWheel(wheelIdx);
        }
    }

    /**
     * Public internal-force entry points. The per-vehicle sub-step implementation now
     * lives in {@link VehicleInternalForceSolver}; these signatures and their call order
     * are unchanged.
     */
    public void solveInternalForces(float dt, float plasticRelaxation){
        solveInternalForces(dt, plasticRelaxation, electrics.snapshot());
    }

    public void solveInternalForces(float dt, float plasticRelaxation, ElectricSnapshot electricSnapshot){
        internalForceSolver.solve(dt, plasticRelaxation, electricSnapshot);
    }

    void solveInternalForces(float dt, float plasticRelaxation, ElectricSnapshot electricSnapshot, float gravityY) {
        internalForceSolver.solve(dt, plasticRelaxation, electricSnapshot, gravityY);
    }

    public void applyPositionAndVelocityDeltaUnSafe(int nodeId, float dPx, float dPy, float dPz,
                                                  float  dVx, float dVy, float dVz) {
        nodes.posX[nodeId] += dPx;
        nodes.posY[nodeId] += dPy;
        nodes.posZ[nodeId] += dPz;
        nodes.velX[nodeId] += dVx;
        nodes.velY[nodeId] += dVy;
        nodes.velZ[nodeId] += dVz;
    }

}
