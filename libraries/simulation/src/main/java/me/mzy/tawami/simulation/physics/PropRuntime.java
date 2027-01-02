// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.Arrays;

/** Produces render-only prop frames from the interpolated physics-node snapshot. */
public final class PropRuntime {
    private static final double EPS = 1.0e-10;
    private static final ThreadLocal<Scratch> SCRATCH = ThreadLocal.withInitial(Scratch::new);
    private PropRuntime() {}

    /** Appends three render-only points per prop; this method never mutates physics state. */
    public static void appendRenderNodes(PropContainer props, SoftBodyVehicle vehicle,
                                         float[] x, float[] y, float[] z, int physicsNodeCount) {
        for (int p = 0; p < props.count; p++) {
            SCRATCH.get().reset();
            int ref = props.refNode[p], xn = props.xNode[p], yn = props.yNode[p];
            int at = props.syntheticNodeBase(physicsNodeCount, p);
            if (!validNode(ref, physicsNodeCount) || !validNode(xn, physicsNodeCount)
                    || !validNode(yn, physicsNodeCount) || x.length <= at + 2
                    || y.length <= at + 2 || z.length <= at + 2
                    || ref >= x.length || xn >= x.length || yn >= x.length
                    || ref >= y.length || xn >= y.length || yn >= y.length
                    || ref >= z.length || xn >= z.length || yn >= z.length) {
                putZero(x, y, z, at);
                continue;
            }
            V o = V.of(x[ref], y[ref], z[ref]);
            if (!finite(o)) {
                putZero(x, y, z, at);
                continue;
            }
            V vx = V.of(x[xn], y[xn], z[xn]).sub(o);
            V vy0 = V.of(x[yn], y[yn], z[yn]).sub(o);
            double lx = vx.length(), ly = vy0.length();
            if (!(lx > EPS) || !(ly > EPS)) {
                putFrame(x, y, z, at, o, V.of(0, 0, 0), V.of(0, 0, 0));
                continue;
            }
            double sine = vx.cross(vy0).length()/(lx*ly);
            if (!(sine > 1.0e-5) || !Double.isFinite(sine)) {
                putFrame(x, y, z, at, o, V.of(0, 0, 0), V.of(0, 0, 0));
                continue;
            }
            V ex = vx.mul(1/lx);
            V ez = ex.cross(vy0).unit();
            if (ez.length() < 0.5) {
                putFrame(x, y, z, at, o, V.of(0, 0, 0), V.of(0, 0, 0));
                continue;
            }
            V ey = ez.cross(ex).unit();
            V eyRaw = vy0.mul(1.0 / ly);

            double signal = functionValue(vehicle, props.function[p], x, y, z, physicsNodeCount);
            if (!Double.isFinite(signal)) signal=0;
            // Clamp the raw signal to [min, max] (documented in function units) before
            // applying offset/multiplier so a negative offset can shift the rest pose below 0.
            double clamped = clamp(signal, props.min[p], props.max[p]);
            double u = (clamped + props.offset[p]) * props.multiplier[p];
            if (!Double.isFinite(u)) u = 0.0;
            SlotTransform context = context(vehicle, props, p);
            V dTranslation = translation(props, p, u, vx, vy0, ex, eyRaw, ez);
            V base;
            if (props.hasBaseTranslationGlobal[p]) {
                V authored = jbeamPointToEngine(props.baseTranslationGlobalX[p], props.baseTranslationGlobalY[p],
                        props.baseTranslationGlobalZ[p], context);
                V restRef = V.of(vehicle.nodes.baseX[ref], vehicle.nodes.baseY[ref], vehicle.nodes.baseZ[ref]);
                V restOffset = authored.sub(restRef);
                V rex = V.of(vehicle.nodes.baseX[xn], vehicle.nodes.baseY[xn], vehicle.nodes.baseZ[xn]).sub(restRef);
                double rlx = rex.length();
                rex = rex.unit();
                V rey0 = V.of(vehicle.nodes.baseX[yn]-vehicle.nodes.baseX[ref], vehicle.nodes.baseY[yn]-vehicle.nodes.baseY[ref], vehicle.nodes.baseZ[yn]-vehicle.nodes.baseZ[ref]);
                double rly=rey0.length();
                V rez=rex.cross(rey0).unit(), rey=rez.cross(rex).unit();
                if (!(rlx > EPS) || !(rly > EPS) || rez.length() < 0.5) {
                    V authoredLocal = authored.sub(V.of(vehicle.localOriginShift[0],
                            vehicle.localOriginShift[1], vehicle.localOriginShift[2]));
                    restOffset = authoredLocal.sub(o);
                    rex = ex;
                    rey = ey;
                    rez = ez;
                }
                double a=restOffset.x*rex.x+restOffset.y*rex.y+restOffset.z*rex.z;
                double b=restOffset.x*rey.x+restOffset.y*rey.y+restOffset.z*rey.z;
                double c=restOffset.x*rez.x+restOffset.y*rez.y+restOffset.z*rez.z;
                base=o.add(ex.mul(a)).add(ey.mul(b)).add(ez.mul(c));
            } else if (props.hasBaseTranslation[p]) {
                base = o.add(ex.mul(props.baseTranslationX[p]))
                        .add(eyRaw.mul(props.baseTranslationY[p])).add(ez.mul(props.baseTranslationZ[p]));
            } else {
                // Raw DAE origin is bound in local axes; binder stores its rest-pose local coordinates.
                if (!props.originBound[p]) {
                    putFrame(x, y, z, at, o, V.of(0, 0, 0), V.of(0, 0, 0));
                    continue;
                }
                base = o.add(vx.mul(props.originLocalX[p]))
                        .add(vy0.mul(props.originLocalY[p])).add(ez.mul(props.originLocalZ[p]));
            }
            base = base.add(dTranslation);

            M baseRotation = props.hasBaseRotationGlobal[p]
                    ? globalRotation(props.baseRotationGlobalX[p], props.baseRotationGlobalY[p], props.baseRotationGlobalZ[p])
                    : localBaseRotation(props.baseRotationX[p], props.baseRotationY[p], props.baseRotationZ[p]);
            M animated = dynamicRotation(props.rotationX[p] * u, props.rotationY[p] * u, props.rotationZ[p] * u);
            M liveFrame=frame(ex,ey,ez);
            M world;
            if (props.hasBaseRotationGlobal[p]) {
                V brx=V.of(vehicle.nodes.baseX[xn]-vehicle.nodes.baseX[ref],vehicle.nodes.baseY[xn]-vehicle.nodes.baseY[ref],vehicle.nodes.baseZ[xn]-vehicle.nodes.baseZ[ref]).unit();
                V bry0=V.of(vehicle.nodes.baseX[yn]-vehicle.nodes.baseX[ref],vehicle.nodes.baseY[yn]-vehicle.nodes.baseY[ref],vehicle.nodes.baseZ[yn]-vehicle.nodes.baseZ[ref]);
                V brz=brx.cross(bry0).unit(), bry=brz.cross(brx).unit();
                M restFrame=brx.length()>EPS&&brz.length()>EPS?frame(brx,bry,brz):liveFrame;
                // Bind weights are DAE object-local JBeam coordinates. Convert the
                // passive global orientation to engine space, then map local axes into it.
                M objectToEngine = M.of(1, 0, 0, 0, 0, 1, 0, -1, 0);
                world = liveFrame.mul(restFrame.transpose()).mul(baseRotation).mul(objectToEngine).mul(animated);
            } else {
                M localObjectToProp = M.of(1, 0, 0, 0, 0, 1, 0, -1, 0);
                world = liveFrame.mul(localObjectToProp).mul(baseRotation).mul(animated);
            }
            V wx=world.col(0), wy=world.col(1);
            putFrame(x,y,z,at,base,wx,wy);
        }
    }

    private static V translation(PropContainer props, int index, double value,
                                 V rawX, V rawY, V axisX, V unitY, V axisZ) {
        double x = props.translationX[index] * value;
        double y = props.translationY[index] * value;
        double z = props.translationZ[index] * value;
        if (!props.translationUseMeters[index]) {
            return rawX.mul(x).add(rawY.mul(y)).add(axisZ.mul(z));
        }
        return axisX.mul(x).add(unitY.mul(y)).add(axisZ.mul(z));
    }
    private static double functionValue(SoftBodyVehicle vehicle, String name,
                                       float[] x, float[] y, float[] z, int nodeCount) {
        if (name == null || name.isBlank() || name.equalsIgnoreCase("nop")) return 0;
        if (!name.equalsIgnoreCase("steering")) {
            if (!name.equalsIgnoreCase(me.mzy.tawami.simulation.physics.electrics.ElectricSignals.BRAKE)) {
                int lampSlot = vehicle.lamps.resolveSignalSlot(name);
                if (lampSlot >= 0) {
                    return vehicle.lamps.signalValueAt(lampSlot);
                }
            }
            return vehicle.electrics.get(name);
        }
        HydroActuatorController a=vehicle.hydros.controls, b=vehicle.torsionHydros.controls;
        double total=steeringAngle(a,vehicle.hydros.beamIndex,vehicle.normalBeams,x,y,z,nodeCount);
        int n=steeringCount(a,vehicle.hydros.beamIndex,vehicle.normalBeams,nodeCount);
        double torsion=steeringAngle(b,vehicle.torsionHydros.torsionBarIndex,vehicle.torsionbars,x,y,z,nodeCount);
        total+=torsion;
        n+=steeringCount(b,vehicle.torsionHydros.torsionBarIndex,vehicle.torsionbars,nodeCount);
        return n==0 ? vehicle.electrics.get("steering") : total/n;
    }
    private static double steeringAngle(HydroActuatorController controls, int[] links,
                                        BeamContainer beams, float[] x, float[] y, float[] z,
                                        int nodeCount) {
        double result = 0.0;
        for (int i = 0; i < controls.count; i++) {
            if (!Float.isFinite(controls.steeringWheelLock[i])) continue;
            int beamIndex = i < links.length ? links[i] : -1;
            if (beamIndex < 0 || beamIndex >= beams.count) continue;
            int firstNode = beams.node1[beamIndex];
            int secondNode = beams.node2[beamIndex];
            if (firstNode < 0 || secondNode < 0 || firstNode >= nodeCount || secondNode >= nodeCount
                    || !(beams.baseRestLength[beamIndex] > EPS)) continue;

            double dx = x[firstNode] - x[secondNode];
            double dy = y[firstNode] - y[secondNode];
            double dz = z[firstNode] - z[secondNode];
            double currentRatio = Math.sqrt(dx * dx + dy * dy + dz * dz)
                    / beams.baseRestLength[beamIndex];
            if (!Double.isFinite(currentRatio)) continue;
            double neutralRatio = 1.0;
            double endpoint = currentRatio >= neutralRatio
                    ? controls.outLimit[i] : controls.inLimit[i];
            double travel = Math.abs(endpoint - neutralRatio);
            if (Double.isFinite(travel) && travel > EPS) {
                double direction = controls.inputFactor[i] < 0.0f ? -1.0 : 1.0;
                double fraction = (currentRatio - neutralRatio) / travel;
                fraction = Math.max(-1.0, Math.min(1.0, fraction));
                result -= direction * fraction * controls.steeringWheelLock[i];
            }
        }
        return result;
    }
    private static int steeringCount(HydroActuatorController controls, int[] links,
                                     BeamContainer beams, int nodeCount) {
        int count = 0;
        for (int i = 0; i < controls.count; i++) {
            if (!Float.isFinite(controls.steeringWheelLock[i]) || i >= links.length) continue;
            int beamIndex = links[i];
            if (beamIndex < 0 || beamIndex >= beams.count || !(beams.baseRestLength[beamIndex] > EPS)) continue;
            int firstNode = beams.node1[beamIndex];
            int secondNode = beams.node2[beamIndex];
            if (firstNode >= 0 && firstNode < nodeCount && secondNode >= 0 && secondNode < nodeCount) count++;
        }
        return count;
    }
    private static double steeringAngle(HydroActuatorController controls, int[] links,
                                        TorsionBarContainer bars, float[] x, float[] y, float[] z,
                                        int nodeCount) {
        double result = 0.0;
        for (int i = 0; i < controls.count; i++) {
            if (!Float.isFinite(controls.steeringWheelLock[i]) || i >= links.length) continue;
            int barIndex = links[i];
            if (barIndex < 0 || barIndex >= bars.count) continue;
            int n1 = bars.node1[barIndex];
            int n2 = bars.node2[barIndex];
            int n3 = bars.node3[barIndex];
            int n4 = bars.node4[barIndex];
            if (!validNode(n1, nodeCount) || !validNode(n2, nodeCount)
                    || !validNode(n3, nodeCount) || !validNode(n4, nodeCount)) continue;
            double angle = torsionAngle(x, y, z, n1, n2, n3, n4);
            double delta = -wrapAngle(angle - bars.baseRestAngle[barIndex]);
            if (!Double.isFinite(delta)) continue;
            double neutral = controls.center[i];
            double endpoint = delta >= neutral ? controls.outLimit[i] : controls.inLimit[i];
            double travel = Math.abs(endpoint - neutral);
            if (Double.isFinite(travel) && travel > EPS) {
                double direction = controls.inputFactor[i] < 0.0f ? -1.0 : 1.0;
                double fraction = Math.max(-1.0, Math.min(1.0, (delta - neutral) / travel));
                result -= direction * fraction * controls.steeringWheelLock[i];
            }
        }
        return result;
    }
    private static int steeringCount(HydroActuatorController controls, int[] links,
                                     TorsionBarContainer bars, int nodeCount) {
        int count = 0;
        for (int i = 0; i < controls.count; i++) {
            if (!Float.isFinite(controls.steeringWheelLock[i]) || i >= links.length) continue;
            int barIndex = links[i];
            if (barIndex < 0 || barIndex >= bars.count) continue;
            if (validNode(bars.node1[barIndex], nodeCount) && validNode(bars.node2[barIndex], nodeCount)
                    && validNode(bars.node3[barIndex], nodeCount) && validNode(bars.node4[barIndex], nodeCount)) count++;
        }
        return count;
    }
    private static double torsionAngle(float[] x, float[] y, float[] z, int n1, int n2, int n3, int n4) {
        double b1x=x[n2]-x[n1], b1y=y[n2]-y[n1], b1z=z[n2]-z[n1];
        double b2x=x[n3]-x[n2], b2y=y[n3]-y[n2], b2z=z[n3]-z[n2];
        double b3x=x[n4]-x[n3], b3y=y[n4]-y[n3], b3z=z[n4]-z[n3];
        double c1x=b1y*b2z-b1z*b2y, c1y=b1z*b2x-b1x*b2z, c1z=b1x*b2y-b1y*b2x;
        double c2x=b2y*b3z-b2z*b3y, c2y=b2z*b3x-b2x*b3z, c2z=b2x*b3y-b2y*b3x;
        double middleLength=Math.sqrt(b2x*b2x+b2y*b2y+b2z*b2z);
        if (!(middleLength>EPS)) return Double.NaN;
        double crossX=c1y*c2z-c1z*c2y, crossY=c1z*c2x-c1x*c2z, crossZ=c1x*c2y-c1y*c2x;
        double sine=-(crossX*b2x+crossY*b2y+crossZ*b2z)/middleLength;
        double cosine=c1x*c2x+c1y*c2y+c1z*c2z;
        return Math.atan2(sine,cosine);
    }
    private static double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
    /** Project C(x,y,z)=(x,z,-y) from authored JBeam axes into the render arrays. */
    private static V jbeamPointToEngine(double x, double y, double z, SlotTransform context) {
        if (context != null) {
            double[] transformed = context.transformNode(x, y, z);
            x = transformed[0];
            y = transformed[1];
            z = transformed[2];
        }
        return V.of(x, z, -y);
    }
    private static M globalRotation(double x, double y, double z) {
        M jbeam = M.axis(0, 1, 0, Math.toRadians(y))
                .mul(M.axis(0, 0, 1, Math.toRadians(z)))
                .mul(M.axis(1, 0, 0, Math.toRadians(x)));
        M jbeamToEngine = M.of(1, 0, 0, 0, 0, 1, 0, -1, 0);
        // Global base angles describe the passive orientation of the authored world frame.
        return jbeamToEngine.mul(jbeam.transpose()).mul(jbeamToEngine.transpose());
    }
    // Intrinsic rotations are postmultiplied in documented order; column vectors act rightmost first.
    private static M localBaseRotation(double x, double y, double z) {
        // Authored base angles describe a placement frame; object vectors use
        // its inverse, just as the dynamic and global frame rotations do.
        return M.axis(1, 0, 0, Math.toRadians(-x))
                .mul(M.axis(0, 0, 1, Math.toRadians(-z)))
                .mul(M.axis(0, 1, 0, Math.toRadians(y))).transpose();
    }
    private static M dynamicRotation(double x, double y, double z) {
        // The documented -X/-Z/-Y sequence describes the moving frame. Mesh
        // vectors use its inverse; otherwise a negative right-steering angle
        // sends the top rim marker toward the driver's left.
        return M.axis(1, 0, 0, Math.toRadians(-x))
                .mul(M.axis(0, 0, 1, Math.toRadians(-z)))
                .mul(M.axis(0, 1, 0, Math.toRadians(-y))).transpose();
    }
    private static M frame(V x, V y, V z) {
        return M.columns(x, y, z);
    }
    private static SlotTransform context(SoftBodyVehicle vehicle, PropContainer props, int index) {
        int mesh = props.meshIndex[index];
        return mesh >= 0 && mesh < vehicle.flexbodies.meshCount
                ? vehicle.flexbodies.slotContext[mesh] : null;
    }
    private static void putZero(float[] x, float[] y, float[] z, int index) {
        if (index < 0 || index > x.length - 3 || index > y.length - 3 || index > z.length - 3) return;
        for (int i = 0; i < 3; i++) {
            x[index + i] = 0.0f;
            y[index + i] = 0.0f;
            z[index + i] = 0.0f;
        }
    }
    private static void putFrame(float[] x, float[] y, float[] z, int index, V origin, V axisX, V axisY) {
        if (!finite(origin)) origin = V.of(0, 0, 0);
        if (!finite(axisX)) axisX = V.of(0, 0, 0);
        if (!finite(axisY)) axisY = V.of(0, 0, 0);
        x[index] = (float) origin.x;
        y[index] = (float) origin.y;
        z[index] = (float) origin.z;
        V endpoint = origin.add(axisX);
        if (!finite(endpoint)) endpoint = origin;
        x[index + 1] = (float) endpoint.x;
        y[index + 1] = (float) endpoint.y;
        z[index + 1] = (float) endpoint.z;
        endpoint = origin.add(axisY);
        if (!finite(endpoint)) endpoint = origin;
        x[index + 2] = (float) endpoint.x;
        y[index + 2] = (float) endpoint.y;
        z[index + 2] = (float) endpoint.z;
    }
    private static boolean validNode(int index, int count) {
        return index >= 0 && index < count;
    }
    private static boolean finite(V vector) {
        return Double.isFinite(vector.x) && Double.isFinite(vector.y) && Double.isFinite(vector.z)
                && Math.abs(vector.x) <= Float.MAX_VALUE
                && Math.abs(vector.y) <= Float.MAX_VALUE
                && Math.abs(vector.z) <= Float.MAX_VALUE;
    }
    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private static final class V {
        double x;
        double y;
        double z;

        static V of(double x, double y, double z) {
            V value = SCRATCH.get().vector();
            value.x = x;
            value.y = y;
            value.z = z;
            return value;
        }
        V add(V other) { return of(x + other.x, y + other.y, z + other.z); }
        V sub(V other) { return of(x - other.x, y - other.y, z - other.z); }
        V mul(double scalar) { return of(x * scalar, y * scalar, z * scalar); }
        double length() { return Math.sqrt(x * x + y * y + z * z); }
        V unit() {
            double length = length();
            return length > EPS ? mul(1.0 / length) : of(0.0, 0.0, 0.0);
        }
        V cross(V other) {
            return of(y * other.z - z * other.y,
                    z * other.x - x * other.z,
                    x * other.y - y * other.x);
        }
    }

    private static final class M {
        final double[] a = new double[9];

        static M of(double a0, double a1, double a2, double a3, double a4,
                    double a5, double a6, double a7, double a8) {
            M matrix = SCRATCH.get().matrix();
            matrix.a[0] = a0;
            matrix.a[1] = a1;
            matrix.a[2] = a2;
            matrix.a[3] = a3;
            matrix.a[4] = a4;
            matrix.a[5] = a5;
            matrix.a[6] = a6;
            matrix.a[7] = a7;
            matrix.a[8] = a8;
            return matrix;
        }
        static M columns(V x, V y, V z) {
            return of(x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z);
        }
        static M axis(double x, double y, double z, double angle) {
            double cosine = Math.cos(angle);
            double sine = Math.sin(angle);
            double oneMinusCosine = 1.0 - cosine;
            return of(
                    cosine + x * x * oneMinusCosine, x * y * oneMinusCosine - z * sine, x * z * oneMinusCosine + y * sine,
                    y * x * oneMinusCosine + z * sine, cosine + y * y * oneMinusCosine, y * z * oneMinusCosine - x * sine,
                    z * x * oneMinusCosine - y * sine, z * y * oneMinusCosine + x * sine, cosine + z * z * oneMinusCosine);
        }
        M mul(M other) {
            M result = SCRATCH.get().matrix();
            for (int row = 0; row < 3; row++) {
                for (int column = 0; column < 3; column++) {
                    double value = 0.0;
                    for (int k = 0; k < 3; k++) {
                        value += a[row * 3 + k] * other.a[k * 3 + column];
                    }
                    result.a[row * 3 + column] = value;
                }
            }
            return result;
        }
        V col(int index) { return V.of(a[index], a[3 + index], a[6 + index]); }
        M transpose() {
            return of(a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]);
        }
    }

    private static final class Scratch {
        private V[] vectors = new V[64];
        private M[] matrices = new M[32];
        private int vectorCount;
        private int matrixCount;

        void reset() {
            vectorCount = 0;
            matrixCount = 0;
        }
        V vector() {
            if (vectorCount == vectors.length) vectors = Arrays.copyOf(vectors, vectors.length * 2);
            V value = vectors[vectorCount];
            if (value == null) vectors[vectorCount] = value = new V();
            vectorCount++;
            return value;
        }
        M matrix() {
            if (matrixCount == matrices.length) matrices = Arrays.copyOf(matrices, matrices.length * 2);
            M value = matrices[matrixCount];
            if (value == null) matrices[matrixCount] = value = new M();
            matrixCount++;
            return value;
        }
    }
}
