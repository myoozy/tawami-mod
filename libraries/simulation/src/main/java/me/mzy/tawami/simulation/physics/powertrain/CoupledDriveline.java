// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Map;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.DriveReactionResponse;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;

/** Compiled local slip coordinates, rather than mutually exclusive device kernels.
 * J maps crank/hub speeds to slip; -J^T maps solved torque back to those rotors.
 * All channels see the same beginning forces and inertia response J M^-1 J^T.
 * Construction owns graph work and allocation; stepping never integrates hub velocities.
 * Single axle viscosity uses the existing nonlinear joint kernel, with a zero
 * second main row for single-clutch drives. Hydraulic/nonlinear-central paths stay specialized.
 */
final class CoupledDriveline {
    private static final class Channel {
        final Device device;
        final LocalCouplingMap coordinate;
        final LsdLink axle;
        final boolean central;
        final boolean lsdChannel;
        final DifferentialLockPolicy lock;
        final double[] map;
        final double viscosity, capacity, preload, drive, coast;
        final double exponent;
        final boolean split, viscous, powerLaw;
        double command;
        Channel(LocalCouplingMap coordinate, double rated) {
            this.coordinate=coordinate;
            this.device=coordinate.device(); this.axle=coordinate.axle(); this.central=coordinate.central();
            this.map=coordinate.wheels(); this.split=coordinate.split();
            Map<String,Object> p=device.parameters();
            boolean differential=axle!=null || central;
            lock=differential && DifferentialLockPolicy.applies(p)?DifferentialLockPolicy.from(p,rated):null;
            String mode=DifferentialLockPolicy.initialMode(p);
            lsdChannel=lock==null && differential && "lsd".equals(mode);
            viscous=lock==null && (split && "viscous".equals(p.get("splitType"))
                    || (central || axle!=null) && "viscous".equals(mode));
            powerLaw=axle!=null && viscous;
            viscosity=viscous?number(p,"viscousCoef",0):0;
            capacity=number(p,viscous?"viscousTorque":"lockTorque",0);
            exponent=viscous?number(p,"viscousExponent",1):1;
            preload=number(p,"lsdPreload",0); drive=number(p,"lsdLockCoef",0);
            coast=number(p,"lsdRevLockCoef",drive);
            command=lock==null?1:lock.initialCommand();
        }
        boolean lsd() { return lsdChannel; }
    }

    final int mainChannels;
    final double stiffness, dampingRatio;
    final double[] torque;
    final float[] wheelTorque;
    private final DriveReactionResponse reactions;
    private final TorsionMountReactionSolver[] mounts;
    private final WheelLink[] wheels;
    private final CenterLink centerLink;
    private final double[] inputMap, jacobian, response, slip, k, committedK, c, cap, angle, row, preparedAngle;
    private final boolean[] dry;
    private final Channel[] channels;
    private final JointCouplingSolver.Workspace solution=new JointCouplingSolver.Workspace();
    private final JointCouplingSolver.Workspace preview=new JointCouplingSolver.Workspace();
    private final NonlinearJointCouplingSolver.Workspace nonlinearSolution=new NonlinearJointCouplingSolver.Workspace();
    private final double[][] reactionFactors;
    private final double[] reactionMain;
    private final int count;
    private final int nonlinearChannel;
    private final boolean nonlinearPowerLaw;

    CoupledDriveline(Drive drive, TorsionMountReactionSolver[] mounts, double ratedCrankTorque) {
        mainChannels="dctGearbox".equals(drive.gearbox().type())?2:1;
        stiffness=number(drive.clutch().parameters(),"clutchStiffness",10000);
        dampingRatio=number(drive.clutch().parameters(),"clutchDampingRatio",1);
        wheels=drive.wheels().toArray(WheelLink[]::new);
        centerLink=drive.center();
        inputMap=new double[wheels.length];
        for(int i=0;i<wheels.length;i++) {
            boolean primary=drive.split()==null || i>=drive.split().firstPrimary() && i<drive.split().firstSecondary();
            inputMap[i]=primary?wheels[i].ratio()*wheels[i].share():0;
        }
        var list=new ArrayList<Channel>();
        for(var coordinate:LocalCouplingMap.compile(drive))
            list.add(new Channel(coordinate,ratedCrankTorque*Math.abs(coordinate.ratedRatio())));
        channels=list.toArray(Channel[]::new);
        int nonlinear=-1;
        for(int i=0;i<channels.length;i++) if(channels[i].powerLaw) {
            if(nonlinear>=0) throw new IllegalArgumentException("Multiple nonlinear axle couplings are unsupported");
            nonlinear=i;
        }
        nonlinearChannel=nonlinear; nonlinearPowerLaw=nonlinear>=0;
        if(nonlinearPowerLaw && channels.length!=1) throw new IllegalArgumentException("Nonlinear axle viscosity cannot be composed with another local coupling");
        count=nonlinearPowerLaw?3:mainChannels+channels.length;
        if(count>JointCouplingSolver.MAX_CHANNELS) throw new IllegalArgumentException("Too many coupled driveline channels");
        torque=new double[count]; wheelTorque=new float[wheels.length];
        // Only networks with local wheel couplings need this correction.
        // Keep the standalone clutch's hub-referenced speed and inertia contract.
        this.mounts=mounts;
        reactions=channels.length==0 ? null : new DriveReactionResponse(wheels.length,mounts.length,count);
        jacobian=new double[count*wheels.length]; response=new double[count*count];
        slip=new double[count]; k=new double[count]; c=new double[count]; cap=new double[count];
        angle=new double[count]; committedK=new double[count]; dry=new boolean[count]; row=new double[count];
        preparedAngle=new double[count];
        reactionFactors=new double[mounts.length][channels.length]; reactionMain=new double[mounts.length];
        for(int m=0;m<mounts.length;m++) {
            String mountName=mounts[m].deviceName();
            ReactionLink link=drive.reactions().stream().filter(r->r.device().name().equals(mountName)).findFirst().orElseThrow();
            reactionMain[m]=link.clutchInputFactor();
            for(int j=0;j<channels.length;j++) {
                Channel channel=channels[j];
                reactionFactors[m][j]=channel.coordinate.reactionFactor(link,drive.wheels());
            }
        }
    }

    int lockCount() { int n=0; for(var ch:channels) if(ch.lock!=null)n++; return n; }
    String lockName(int index) {
        for(var ch:channels) if(ch.lock!=null && index--==0)return ch.device.name();
        throw new IndexOutOfBoundsException("Differential lock index");
    }
    private Channel lock(String name) {
        for(var ch:channels)if(ch.lock!=null && ch.device.name().equals(name))return ch;
        throw new IllegalArgumentException("No commanded differential lock '"+name+"'");
    }
    void setLock(String name,double command) { Channel ch=lock(name); ch.lock.capacity(command); ch.command=command; }
    double lockCapacity(String name) { Channel ch=lock(name); return ch.lock.capacity(ch.command); }
    void reset() {
        Arrays.fill(angle,0); Arrays.fill(k,0); Arrays.fill(committedK,0); Arrays.fill(torque,0);
        for(var ch:channels)ch.command=ch.lock==null?1:ch.lock.initialCommand();
    }
    void clearMainMemory() { for(int i=0;i<mainChannels;i++)angle[i]=0; }
    void clearMainMemory(int i) { angle[i]=0; }
    double elasticEnergy() { double energy=0; for(int i=0;i<mainChannels;i++)energy+=.5*committedK[i]*angle[i]*angle[i]; return energy; }

    /** Only prepares state/torques; commit after the coordinator validates crank load. */
    void solve(SoftBodyVehicle vehicle,float dt,double omega,double inertia,double g0,double g1,
               double e0,double e1,double mainCapacity,double splitCommand,
               double gear0,double gear1,double[] rangePrefix) {
        if(!Double.isFinite(splitCommand))throw new IllegalArgumentException("Invalid split command");
        Arrays.fill(response,0); Arrays.fill(slip,0);
        if(reactions!=null)reactions.reset();
        for(int i=0;i<mainChannels;i++) {
            slip[i]=omega;
            for(int j=0;j<mainChannels;j++)response[i*count+j]=1/inertia;
        }
        for(int w=0;w<wheels.length;w++) {
            int index=wheels[w].wheelIndex();
            double mass=vehicle.wheels.getDriveRotationalInertia(index);
            double velocity=vehicle.wheels.predictDriveAngularVelocity(index,dt);
            if(!(mass>1e-9)||!Double.isFinite(mass)||!Double.isFinite(velocity))throw new IllegalArgumentException("Invalid hub response");
            row[0]=-g0*inputMap[w];
            if(mainChannels==2)row[1]=-g1*inputMap[w];
            for(int j=0;j<channels.length;j++)row[channelIndex(j)]=channels[j].map[w];
            if(reactions!=null)reactions.include(vehicle.wheels,index,row);
            for(int i=0;i<count;i++) {
                jacobian[i*wheels.length+w]=row[i];
                slip[i]+=row[i]*velocity;
                for(int j=0;j<count;j++)response[i*count+j]+=row[i]*row[j]/mass;
            }
        }
        if(reactions!=null) {
            // Wheel torque is -J^T lambda. The routed shaft moments are applied
            // with positive coefficients, so their Jacobian has the opposite sign.
            for(int m=0;m<mounts.length;m++) {
                Arrays.fill(row,0);
                double scale=-reactionMain[m]*rangePrefix[mounts[m].rangeDepth()];
                row[0]=scale*gear0;
                if(mainChannels==2)row[1]=scale*gear1;
                for(int j=0;j<channels.length;j++)row[channelIndex(j)]=-reactionFactors[m][j];
                mounts[m].predict(vehicle.nodes,reactions,row);
            }
            reactions.accumulate(vehicle.nodes,dt,slip,response);
        }
        for(int i=0;i<mainChannels;i++) {
            double e=i==0?e0:e1;
            double next=e*stiffness;
            // Keep preparation transactional when engagement changes.
            preparedAngle[i]=JointCouplingSolver.rebaseAngleForStiffness(angle[i],committedK[i],next);
            k[i]=next; c[i]=e*2*dampingRatio*Math.sqrt(stiffness/response[i*count+i]);
            cap[i]=e*mainCapacity; dry[i]=false;
        }
        for(int j=0;j<channels.length;j++) {
            Channel ch=channels[j]; int i=channelIndex(j);
            double command=ch.split?splitCommand:ch.command;
            k[i]=0; dry[i]=!ch.viscous;
            c[i]=dry[i]?0:command*ch.viscosity;
            cap[i]=ch.lock!=null?ch.lock.capacity(ch.command):ch.lsd()?0:command*ch.capacity;
            preparedAngle[i]=0;
        }
        boolean hasLsd=false; for(var ch:channels)hasLsd|=ch.lsd();
        if(hasLsd) {
            // Release central and leaf LSDs together; retain non-LSD lock/viscous
            // channels. Freeze every capacity from this one read-only preview.
            JointCouplingSolver.solve(count,dt,response,slip,k,c,cap,dry,preparedAngle,preview);
            for(int j=0;j<channels.length;j++)if(channels[j].lsd()) {
                Channel ch=channels[j];
                if(ch.central) {
                    CenterLink center=centerLink;
                    double carrierTorque=0, carrierSpeed=0;
                    for(int w=0;w<wheels.length;w++) {
                        double ratio=wheels[w].ratio();
                        carrierTorque+=wheelMoment(w,preview.torque)/(ratio/center.carrierRatio());
                        carrierSpeed+=ratio*wheels[w].share()*vehicle.wheels.getAngularVelocity(wheels[w].wheelIndex())
                                /center.carrierRatio();
                    }
                    cap[mainChannels+j]=LsdCouplingSolver.capacity(ch.preload,ch.drive,ch.coast,carrierTorque,carrierSpeed);
                } else {
                    var axle=ch.axle;
                    double l=wheelMoment(axle.leftLink(),preview.torque)/axle.leftRatio();
                    double r=wheelMoment(axle.rightLink(),preview.torque)/axle.rightRatio();
                    double speed=.5*(axle.leftRatio()*vehicle.wheels.getAngularVelocity(wheels[axle.leftLink()].wheelIndex())
                            +axle.rightRatio()*vehicle.wheels.getAngularVelocity(wheels[axle.rightLink()].wheelIndex()));
                    cap[mainChannels+j]=LsdCouplingSolver.capacity(ch.preload,ch.drive,ch.coast,l+r,speed);
                }
            }
        }
        if(nonlinearPowerLaw) {
            Channel ch=channels[nonlinearChannel];
            NonlinearJointCouplingSolver.solve(dt,response,slip,k,c,cap,preparedAngle,
                    ch.viscosity,ch.exponent,nonlinearSolution);
            for(int i=0;i<3;i++) {
                solution.torque[i]=nonlinearSolution.torque[i];
                solution.nextAngle[i]=nonlinearSolution.nextAngle[i];
                solution.nextSlip[i]=nonlinearSolution.nextSlip[i];
            }
        } else JointCouplingSolver.solve(count,dt,response,slip,k,c,cap,dry,preparedAngle,solution);
        for(int w=0;w<wheels.length;w++) {
            double value=wheelMoment(w,solution.torque);
            if(!Float.isFinite((float)value))throw new ArithmeticException("Hub torque overflow");
            wheelTorque[w]=(float)value;
        }
    }
    private int channelIndex(int channel) { return nonlinearPowerLaw?2:mainChannels+channel; }
    private double wheelMoment(int w,double[] lambda) {
        double value=0;
        for(int i=0;i<count;i++)value-=jacobian[i*wheels.length+w]*lambda[i];
        return value;
    }
    double preparedLoad() { double load=0;for(int i=0;i<mainChannels;i++)load+=solution.torque[i];return load; }
    void commit() {
        System.arraycopy(solution.nextAngle,0,angle,0,count);
        System.arraycopy(solution.torque,0,torque,0,count);
        System.arraycopy(k,0,committedK,0,count);
    }
    double reactionTorque(int mount,double prefixWeightedMainTorque) {
        double value=reactionMain[mount]*prefixWeightedMainTorque;
        for(int j=0;j<channels.length;j++)value+=reactionFactors[mount][j]*torque[channelIndex(j)];
        return value;
    }
    private static double number(Map<String,Object> p,String key,double fallback) { return p.get(key) instanceof Number n?n.doubleValue():fallback; }
}
