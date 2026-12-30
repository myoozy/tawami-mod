/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Dimensions;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Face;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Family;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Frame;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Link;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Mesh;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Options;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Point;
import me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.Vertex;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import static me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.AXLE_ONE;
import static me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.AXLE_TWO;
import static me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.STABILIZER;

/** Registers the independent mesh through Tawami's existing container APIs.
 * Public fields, original observations and project interfaces are the inputs;
 * preceding wheel implementations are not retained. See WHEEL_REWRITE_HANDOFF.md.
 */
final class PressureWheelRuntimeBuilder {
    private final WheelContainer wheels;
    private final SoftBodyVehicle vehicle;
    private final Map<Integer, Hub> hubs = new HashMap<>();
    private record Hub(PhysicsSpecs.WheelHubSpec spec, Frame frame, int rays, String prefix, int[] ids) {}
    private record Coefficients(double spring, double damp, double deform, double strength,
                                double expansionSpring, double expansionDamp, double transition) {
        Coefficients(double spring, double damp, double deform, double strength) {
            this(spring,damp,deform,strength,spring,damp,0);
        }
    }

    PressureWheelRuntimeBuilder(WheelContainer wheels, SoftBodyVehicle vehicle) {
        this.wheels=wheels;
        this.vehicle=vehicle;
    }
    void clear() { hubs.clear(); }

    void generateHub(PhysicsSpecs.WheelHubSpec spec) {
        generateHub(spec, true);
    }

    void generateRotatorHub(PhysicsSpecs.WheelHubSpec spec) {
        generateHub(spec, false);
    }

    private void generateHub(PhysicsSpecs.WheelHubSpec spec, boolean collision) {
        if (wheels.nameToIndex.containsKey(spec.wheelName())) return;
        if (spec.wheelName()==null || spec.wheelName().isBlank()) throw new IllegalArgumentException("Unnamed wheel");
        requireNode(spec.node1()); requireNode(spec.node2());
        int rays=effectiveRays(spec.rays());
        Frame frame=frame(spec.node1(),spec.node2());
        boolean stabilizer=spec.nodeS()!=null && spec.nodeS()!=9999;
        if (stabilizer) requireNode(spec.nodeS());
        Mesh mesh=PressureWheelMesh.generate(frame,new Dimensions(rays,spec.radius(),0,spec.width(),0,spec.offset(),false),
                new Options(false,false,false,false,false,stabilizer));
        validatePositions(mesh,new Point(0,0,0));
        requireMass(spec.nodeWeight());
        int wheel=wheels.count;
        String prefix=unusedPrefix(wheel,rays);
        int[] ids=new int[4*rays];
        int part=vehicle.nodes.partId[spec.node1()];
        wheels.ensureWheelCapacity();
        for (int i=0;i<mesh.vertices().size();i++) {
            Vertex vertex=mesh.vertices().get(i);
            ids[i]=addVertex(prefix+"h"+vertex.ring()+"_"+vertex.slot(),vertex.position(),
                    spec.nodeWeight(),spec.frictionCoef(),spec.frictionCoef(),spec.hubGroup(),part,collision);
        }
        Hub hub=new Hub(spec,frame,rays,prefix,ids);
        for (Link link:mesh.links()) registerLink(hub,null,link,wheel);
        hubs.put(wheel,hub);
        wheels.name[wheel]=spec.wheelName();
        wheels.node1[wheel]=spec.node1(); wheels.node2[wheel]=spec.node2();
        wheels.wheelDir[wheel]=spec.wheelDir(); wheels.numRays[wheel]=rays;
        wheels.hubRadius[wheel]=(float)spec.radius(); wheels.tireRadius[wheel]=0;
        wheels.tireTriangleIdxStart[wheel]=-1; wheels.tireTriangleIdxEnd[wheel]=-1;
        wheels.initialVolume[wheel]=0; wheels.prevVolume[wheel]=0; wheels.normalSign[wheel]=1;
        wheels.isDeflated[wheel]=false;
        wheels.nodeArmNode[wheel]=spec.nodeArm()==null ? -1 : spec.nodeArm();
        wheels.nodeCouplingNode[wheel]=-1; wheels.torqueCouplingNode[wheel]=-1;
        wheels.torqueArmNode[wheel]=-1; wheels.torqueArm2Node[wheel]=-1;
        wheels.brakeInputSplit[wheel]=1; wheels.brakeSplitCoef[wheel]=1;
        wheels.brakeTorque[wheel]=0; wheels.parkingTorque[wheel]=0; wheels.brakeSpring[wheel]=10;
        wheels.brakeAngle[wheel]=0; wheels.serviceBrakeTorque[wheel]=0;
        int base=wheel*WheelContainer.MAX_RAYS;
        for (int slot=0;slot<rays;slot++) {
            wheels.hubOuterNodes[base+slot]=ids[slot];
            wheels.hubInnerNodes[base+slot]=ids[rays+slot];
            wheels.tireOuterNodes[base+slot]=-1; wheels.tireInnerNodes[base+slot]=-1;
        }
        wheels.nameToIndex.put(spec.wheelName(),wheel);
        wheels.count++;
    }

    void generateTire(PhysicsSpecs.WheelTireSpec spec) {
        Integer wheel=wheels.nameToIndex.get(spec.wheelName());
        if (wheel==null) throw new IllegalArgumentException("Tire requires an existing hub");
        if (wheels.tireRadius[wheel]>0) return;
        Hub hub=hubs.get(wheel);
        if (hub==null || hub.spec.node1()!=spec.node1() || hub.spec.node2()!=spec.node2())
            throw new IllegalArgumentException("Tire/hub axle mismatch");
        requireMass(spec.nodeWeight());
        Mesh mesh=PressureWheelMesh.generate(hub.frame,
                new Dimensions(hub.rays,hub.spec.radius(),spec.radius(),hub.spec.width(),spec.width(),hub.spec.offset(),true),
                new Options(spec.enableTireLBeams(),spec.enableTireReinfBeams(),spec.enableTireSideReinfBeams(),
                        spec.enableTreadReinfBeams(),spec.enableTirePeripheryReinfBeams(),false));
        Point axis=hub.frame.axleTwo().minus(hub.frame.axleOne()).unit();
        Point tireShift=axis.times(spec.offset()-hub.spec.offset());
        validatePositions(mesh,tireShift);
        int part=vehicle.nodes.partId[spec.node1()];
        for (int i=2*hub.rays;i<mesh.vertices().size();i++) {
            Vertex vertex=mesh.vertices().get(i);
            String name=hub.prefix+"t"+vertex.ring()+"_"+vertex.slot();
            if (vehicle.nodes.nameToIndex.containsKey(name)) throw new IllegalStateException("Generated tire name already exists");
        }
        for (int i=2*hub.rays;i<mesh.vertices().size();i++) {
            Vertex vertex=mesh.vertices().get(i);
            hub.ids[i]=addVertex(hub.prefix+"t"+vertex.ring()+"_"+vertex.slot(),vertex.position().plus(tireShift),
                    spec.nodeWeight(),spec.frictionCoef(),spec.slidingFrictionCoef(),spec.group(),part,true);
            vehicle.nodes.bindToTire(hub.ids[i],wheel);
        }
        for (Link link:mesh.links()) if (isTireFamily(link.family())) registerLink(hub,spec,link,wheel);
        int start=vehicle.triangles.count;
        double signedVolume=0;
        Point origin=hub.frame.axleOne();
        for (Face face:mesh.faces()) {
            int a=hub.ids[face.first()], b=hub.ids[face.second()], c=hub.ids[face.third()];
            vehicle.addTriangle(new PhysicsSpecs.TriangleSpec(nodeName(a),nodeName(b),nodeName(c),List.of(),part,false));
            Point pa=point(a).minus(origin),pb=point(b).minus(origin),pc=point(c).minus(origin);
            signedVolume+=pa.dot(pb.cross(pc))/6;
        }
        wheels.tireTriangleIdxStart[wheel]=start; wheels.tireTriangleIdxEnd[wheel]=vehicle.triangles.count-1;
        wheels.initialVolume[wheel]=(float)Math.abs(signedVolume);
        wheels.prevVolume[wheel]=wheels.initialVolume[wheel]; wheels.normalSign[wheel]=signedVolume<0 ? -1 : 1;
        int base=wheel*WheelContainer.MAX_RAYS;
        for (int slot=0;slot<hub.rays;slot++) {
            wheels.tireOuterNodes[base+slot]=hub.ids[2*hub.rays+slot];
            wheels.tireInnerNodes[base+slot]=hub.ids[3*hub.rays+slot];
        }
        wheels.tireRadius[wheel]=(float)spec.radius(); wheels.tireWidth[wheel]=(float)spec.width();
        wheels.pressurePSI[wheel]=(float)spec.pressurePSI();
        wheels.frictionCoef[wheel]=(float)spec.frictionCoef(); wheels.slidingFrictionCoef[wheel]=(float)spec.slidingFrictionCoef();
        wheels.stribeckVelMult[wheel]=(float)spec.stribeckVelMult(); wheels.stribeckExponent[wheel]=(float)spec.stribeckExponent();
        wheels.treadCoef[wheel]=(float)spec.treadCoef(); wheels.noLoadCoef[wheel]=(float)spec.noLoadCoef();
        wheels.loadSensitivitySlope[wheel]=(float)spec.loadSensitivitySlope(); wheels.fullLoadCoef[wheel]=(float)spec.fullLoadCoef();
        wheels.softnessCoef[wheel]=(float)spec.softnessCoef();
        wheels.brakeTorque[wheel]=(float)spec.brakeTorque(); wheels.parkingTorque[wheel]=(float)spec.parkingTorque();
        wheels.brakeSpring[wheel]=(float)spec.brakeSpring(); wheels.brakeInputSplit[wheel]=(float)spec.brakeInputSplit();
        wheels.brakeSplitCoef[wheel]=(float)spec.brakeSplitCoef();
        wheels.brakePressureInDelay[wheel]=(float)spec.brakePressureInDelay(); wheels.brakePressureOutDelay[wheel]=(float)spec.brakePressureOutDelay();
    }

    private void registerLink(Hub hub,PhysicsSpecs.WheelTireSpec tire,Link link,int wheel) {
        Coefficients c=coefficients(hub.spec,tire,link);
        int type=switch(link.kind()) {
            case STANDARD -> BeamContainer.BEAM_NORMAL;
            case SIDEWALL -> BeamContainer.BEAM_ANISOTROPIC;
            case THREE_ROLE -> BeamContainer.BEAM_LBEAM;
        };
        int a=endpoint(hub,link.first()), b=endpoint(hub,link.second());
        String third=link.third()==null ? null : nodeName(endpoint(hub,link.third()));
        var spec=new PhysicsSpecs.BeamSpec(type,nodeName(a),nodeName(b),third,List.of(),Float.MAX_VALUE,List.of(),0,false,
                (float)c.spring,(float)c.damp,0,(float)c.deform,(float)c.strength,1,0,false,0,
                1,1,0,0,1,0,0,0,0,-1,0,0,0,
                (float)c.expansionSpring,(float)c.expansionDamp,(float)c.transition,0,null);
        BeamContainer container=switch(link.kind()) {
            case STANDARD -> vehicle.normalBeams;
            case SIDEWALL -> vehicle.anisotropicBeams;
            case THREE_ROLE -> vehicle.lBeams;
        };
        int index=container.count;
        vehicle.addBeam(spec);
        if (container.count!=index+1) throw new IllegalStateException("Wheel constraint registration failed");
        container.bindToTire(index,wheel);
    }

    private static Coefficients coefficients(PhysicsSpecs.WheelHubSpec h,PhysicsSpecs.WheelTireSpec t,Link link) {
        return switch(link.family()) {
            case HUB_AXLE -> {
                // Tagged output experiments distinguish same-side spokes from diagonal spokes.
                int ring=link.first()/Math.min(h.rays(),WheelContainer.MAX_RAYS);
                boolean sameSide=(ring==0 && link.second()==AXLE_ONE) || (ring==1 && link.second()==AXLE_TWO);
                yield new Coefficients(sameSide ? h.hubSideSpring() : h.hubReinfSpring(),
                        sameSide ? h.hubSideDamp() : h.hubReinfDamp(),h.hubBeamDeform(),h.hubBeamStrength());
            }
            case STABILIZER -> new Coefficients(h.hubSideSpring(),h.hubSideDamp(),h.hubBeamDeform(),h.hubBeamStrength());
            case HUB_CROSS -> new Coefficients(h.hubTreadSpring(),h.hubTreadDamp(),h.hubBeamDeform(),h.hubBeamStrength());
            case HUB_PERIPHERY -> new Coefficients(h.hubPeriphSpring(),h.hubPeriphDamp(),h.hubBeamDeform(),h.hubBeamStrength());
            case TIRE_TREAD -> new Coefficients(t.treadSpring(),t.treadDamp(),t.treadDeform(),t.treadStrength());
            case TIRE_PERIPHERY -> new Coefficients(t.periSpring(),t.periDamp(),t.periDeform(),t.periStrength());
            case TIRE_SIDE -> new Coefficients(t.sideSpring(),t.sideDamp(),t.sideDeform(),t.sideStrength(),t.sideSpringExp(),t.sideDampExp(),t.sideTransZone());
            case ORDINARY_REINFORCEMENT, L_REINFORCEMENT -> new Coefficients(t.reinfSpring(),t.reinfDamp(),t.reinfDeform(),t.reinfStrength());
            case SIDE_REINFORCEMENT -> new Coefficients(t.sideReinfSpring(),t.sideReinfDamp(),t.sideDeform(),t.sideStrength(),t.sideReinfSpringExp(),t.sideReinfDampExp(),t.sideTransZone());
            case TREAD_REINFORCEMENT -> new Coefficients(t.treadReinfSpring(),t.treadReinfDamp(),t.treadDeform(),t.treadStrength());
            case PERIPHERY_REINFORCEMENT -> new Coefficients(t.periReinfSpring(),t.periReinfDamp(),t.periDeform(),t.periStrength());
        };
    }
    private static boolean isTireFamily(Family family) {
        return family!=Family.HUB_AXLE && family!=Family.HUB_CROSS && family!=Family.HUB_PERIPHERY && family!=Family.STABILIZER;
    }
    private int endpoint(Hub hub,int id) {
        return switch(id) {
            case AXLE_ONE -> hub.spec.node1();
            case AXLE_TWO -> hub.spec.node2();
            case STABILIZER -> hub.spec.nodeS();
            default -> hub.ids[id];
        };
    }
    private int addVertex(String name,Point point,double mass,double friction,double sliding,String group,int part,boolean collision) {
        vehicle.addNode(new PhysicsSpecs.NodeSpec(name,(float)point.x(),(float)point.y(),(float)point.z(),
                (float)mass,(float)friction,(float)sliding,part,collision,false,
                group==null || group.isBlank() ? List.of() : List.of(group)));
        return vehicle.nodes.nameToIndex.get(name);
    }
    private Frame frame(int first,int second) {
        Point a=point(first),b=point(second),axis=b.minus(a).unit();
        Point reference=Math.abs(axis.y())<.99 ? new Point(0,1,0) : new Point(0,0,1);
        return new Frame(a,b,reference);
    }
    private Point point(int id) { return new Point(vehicle.nodes.posX[id],vehicle.nodes.posY[id],vehicle.nodes.posZ[id]); }
    private String nodeName(int id) { return vehicle.nodes.names[id]; }
    private void requireNode(int id) {
        if (id<0 || id>=vehicle.nodes.count) throw new IllegalArgumentException("Missing wheel attachment node");
    }
    private static void requireMass(double mass) {
        if (!(mass>0) || !Double.isFinite(mass) || !Float.isFinite((float)mass)) throw new IllegalArgumentException("Invalid wheel mass");
    }
    private static void validatePositions(Mesh mesh,Point shift) {
        for (Vertex vertex:mesh.vertices()) {
            Point p=vertex.position().plus(vertex.ring()<2 ? new Point(0,0,0) : shift);
            if (!Float.isFinite((float)p.x()) || !Float.isFinite((float)p.y()) || !Float.isFinite((float)p.z()))
                throw new IllegalArgumentException("Wheel exceeds runtime coordinate range");
        }
    }
    private static int effectiveRays(int rays) {
        if (rays<4 || (rays&1)!=0) throw new IllegalArgumentException("Invalid wheel ray count");
        return Math.min(rays,WheelContainer.MAX_RAYS);
    }
    private String unusedPrefix(int wheel,int rays) {
        for (int generation=0;;generation++) {
            String candidate="__pressureWheel_"+wheel+"_"+generation+"_";
            boolean free=true;
            for (int r=0;r<2;r++) for (int s=0;s<rays;s++)
                free &= !vehicle.nodes.nameToIndex.containsKey(candidate+"h"+r+"_"+s)
                        && !vehicle.nodes.nameToIndex.containsKey(candidate+"t"+(r+2)+"_"+s);
            if (free) return candidate;
        }
    }
}
