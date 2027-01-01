package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SlotTransform;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.VehicleLightContainer;
import net.minecraft.util.math.MathHelper;
import org.joml.Matrix3f;
import org.joml.Vector3f;

import java.util.Locale;

/**
 * Evaluates live 6DOF JBeam light emitters, dynamically clusters nearby
 * co-directional lamps to share one decal/occlusion pass, and composites
 * multi-lamp stacked cookie textures so merged clusters retain individual
 * lamp hotspots, colors, and beam cutoffs.
 */
final class VehicleLightClusterer {
    static final int MAX_ACTIVE_LIGHTS = 32;
    static final int MAX_CLUSTERS = 8;
    static final int MAX_MEMBERS_PER_CLUSTER = 8;
    static final float CLUSTER_MAX_DIST_SQ = 2.8f * 2.8f;
    /** cos(18 deg): co-directional lamps merge; side/rear/bent lamps split automatically. */
    static final float CLUSTER_MIN_COS = 0.9510565f;

    @FunctionalInterface
    interface NodeSampler {
        boolean sample(int nodeIndex, float[] out);
    }

    static final class ActiveLight {
        final Vector3f pos = new Vector3f();
        final Vector3f fwd = new Vector3f();
        final Vector3f up = new Vector3f();
        final Vector3f side = new Vector3f();
        float r, g, b;
        float brightness;
        float range;
        float widthTan, heightTan;
        float focusRatio;
        boolean hasCutoff;
        boolean castShadows;
        boolean isPointLight;
    }

    static final class Cluster {
        final LowBeamFrame frame = new LowBeamFrame();
        final ActiveLight[] members = new ActiveLight[MAX_MEMBERS_PER_CLUSTER];
        int memberCount;
        boolean castShadows;
        boolean isPointLight;
        float refDist;
        long signature;
    }

    private final ActiveLight[] activePool = new ActiveLight[MAX_ACTIVE_LIGHTS];
    private final Cluster[] clusterPool = new Cluster[MAX_CLUSTERS];
    private int activeCount;
    private int clusterCount;

    private final float[] nRef = new float[3], nX = new float[3], nY = new float[3];
    private final Vector3f ex = new Vector3f(), ey = new Vector3f(), ez = new Vector3f(), eyRaw = new Vector3f();
    private final Vector3f rex = new Vector3f(), rey = new Vector3f(), rez = new Vector3f(), tmp = new Vector3f();
    private final Matrix3f liveMat = new Matrix3f(), restMat = new Matrix3f(), rotMat = new Matrix3f(), tmpMat = new Matrix3f();

    VehicleLightClusterer() {
        for (int i = 0; i < MAX_ACTIVE_LIGHTS; i++) activePool[i] = new ActiveLight();
        for (int i = 0; i < MAX_CLUSTERS; i++) clusterPool[i] = new Cluster();
    }

    int clusterCount() {
        return clusterCount;
    }

    Cluster cluster(int index) {
        return clusterPool[index];
    }

    /**
     * Evaluates all authored {@link VehicleLightContainer} emitters and groups
     * active ones into merged clusters. Returns the number of active clusters.
     */
    int evaluateAndCluster(SoftBodyVehicle vehicle, NodeSampler sampler) {
        activeCount = 0;
        clusterCount = 0;
        VehicleLightContainer lights = vehicle.lights;
        NodeContainer nodes = vehicle.nodes;
        if (lights.count == 0 || nodes.count == 0) {
            return 0;
        }

        for (int i = 0; i < lights.count && activeCount < MAX_ACTIVE_LIGHTS; i++) {
            String deform = lights.deformGroup[i];
            if (deform != null && vehicle.isDeformGroupTriggered(deform)) {
                continue;
            }
            String func = lights.function[i];
            double sig = vehicle.lamps.signalValue(func);
            if (sig <= 0.001 && func != null && !func.equalsIgnoreCase("nop")) {
                sig = vehicle.electrics.get(func);
            }
            if (!Double.isFinite(sig) || sig <= 0.01) {
                continue;
            }

            int rIdx = lights.refNode[i], xIdx = lights.xNode[i], yIdx = lights.yNode[i];
            if (!sampler.sample(rIdx, nRef) || !sampler.sample(xIdx, nX) || !sampler.sample(yIdx, nY)) {
                continue;
            }

            ex.set(nX[0] - nRef[0], nX[1] - nRef[1], nX[2] - nRef[2]);
            eyRaw.set(nY[0] - nRef[0], nY[1] - nRef[1], nY[2] - nRef[2]);
            float lx = ex.length(), ly = eyRaw.length();
            if (!(lx > 1e-5f) || !(ly > 1e-5f)) {
                continue;
            }
            ex.mul(1f / lx);
            eyRaw.mul(1f / ly);
            ex.cross(eyRaw, ez);
            float lz = ez.length();
            if (!(lz > 1e-4f)) {
                continue;
            }
            ez.mul(1f / lz);
            ez.cross(ex, ey).normalize();

            ActiveLight out = activePool[activeCount];
            boolean hasRestBasis = false;
            if (lights.hasBaseTransGlobal[i] || lights.hasBaseRotGlobal[i]) {
                hasRestBasis = computeRestBasis(nodes, rIdx, xIdx, yIdx);
            }

            // 1. Live lamp origin relative to rendered entity origin
            if (lights.hasBaseTransGlobal[i] && hasRestBasis) {
                float gx = lights.baseTransGlobalX[i], gy = lights.baseTransGlobalY[i], gz = lights.baseTransGlobalZ[i];
                SlotTransform ctx = lights.slotContext[i];
                if (ctx != null) {
                    double[] t = ctx.transformNode(gx, gy, gz);
                    gx = (float) t[0]; gy = (float) t[1]; gz = (float) t[2];
                }
                // JBeam (x, y, z) -> engine (x, z, -y)
                tmp.set(gx - nodes.baseX[rIdx], gz - nodes.baseY[rIdx], -gy - nodes.baseZ[rIdx]);
                float a = tmp.dot(rex), b = tmp.dot(rey), c = tmp.dot(rez);
                out.pos.set(nRef[0], nRef[1], nRef[2]).fma(a, ex).fma(b, ey).fma(c, ez);
            } else if (lights.hasBaseTrans[i]) {
                // Local spotlight baseTranslation: x, y in fractions of (idX-idRef), (idY-idRef); z in meters along ez.
                out.pos.set(nRef[0], nRef[1], nRef[2])
                        .fma(lights.baseTransX[i] * lx, ex)
                        .fma(lights.baseTransY[i] * ly, eyRaw)
                        .fma(lights.baseTransZ[i], ez);
            } else {
                out.pos.set(nRef[0], nRef[1], nRef[2]);
            }

            // 2. Live lamp aim basis (forward, up, side)
            liveMat.set(ex.x, ex.y, ex.z, ey.x, ey.y, ey.z, ez.x, ez.y, ez.z);
            if (lights.hasBaseRotGlobal[i] && hasRestBasis) {
                restMat.set(rex.x, rex.y, rex.z, rey.x, rey.y, rey.z, rez.x, rez.y, rez.z);
                globalRotationMatrix(lights.baseRotGlobalX[i], lights.baseRotGlobalY[i], lights.baseRotGlobalZ[i], rotMat);
                // world = liveMat * restMat^T * globalRot
                restMat.transpose();
                tmpMat.set(liveMat).mul(restMat).mul(rotMat);
                // Default JBeam spotlight emits along +Y_jbeam = engine -Z (0,0,-1), up = +Z_jbeam = engine +Y (0,1,0)
                tmpMat.getColumn(2, out.fwd).negate().normalize();
                tmpMat.getColumn(1, out.up).normalize();
            } else {
                localBaseRotationMatrix(lights.baseRotX[i], lights.baseRotY[i], lights.baseRotZ[i], rotMat);
                tmpMat.set(liveMat).mul(rotMat);
                // Default local prop spotlight emits along +ey = (0,1,0), up = +ez = (0,0,1)
                tmpMat.getColumn(1, out.fwd).normalize();
                tmpMat.getColumn(2, out.up).normalize();
            }
            out.up.cross(out.fwd, out.side);
            if (out.side.lengthSquared() < 1e-6f || !out.pos.isFinite() || !out.fwd.isFinite()) {
                continue;
            }
            out.side.normalize();
            out.fwd.cross(out.side, out.up).normalize();

            // 3. Optical parameters
            boolean point = lights.isPointLight[i];
            float rawRange = lights.range[i];
            float effRange;
            if (point) {
                effRange = MathHelper.clamp(rawRange, 3.5f, 7.0f);
            } else if (rawRange <= 10f) {
                effRange = MathHelper.clamp(rawRange, 3.5f, 8.0f);
            } else {
                effRange = MathHelper.clamp(12f + (rawRange - 10f) * 0.16f, 12f, 22f);
            }
            String lowerFunc = func != null ? func.toLowerCase(Locale.ROOT) : "";
            boolean isLow = lowerFunc.contains("low") && !lowerFunc.contains("high");
            float halfRad = (float) Math.toRadians(MathHelper.clamp(lights.outerAngleDeg[i] * 0.5f, 16f, 52f));
            float widthTan = MathHelper.clamp((float) Math.tan(halfRad), 0.30f, 0.90f);
            float heightTan = isLow ? Math.min(widthTan * 0.55f, 0.34f) : Math.min(widthTan * 0.78f, 0.55f);

            out.r = lights.colorR[i];
            out.g = lights.colorG[i];
            out.b = lights.colorB[i];
            out.brightness = (float) Math.min(1.0, sig) * MathHelper.clamp(lights.brightness[i], 0.15f, 2.0f);
            out.range = effRange;
            out.widthTan = widthTan;
            out.heightTan = heightTan;
            out.focusRatio = MathHelper.clamp(lights.innerAngleDeg[i] / Math.max(1f, lights.outerAngleDeg[i]), 0.1f, 0.9f);
            out.hasCutoff = isLow;
            out.castShadows = !point && lights.castShadows[i];
            out.isPointLight = point;
            activeCount++;
        }

        if (activeCount == 0) {
            return 0;
        }

        // Greedy clustering of nearby co-directional lights.
        for (int i = 0; i < activeCount; i++) {
            ActiveLight light = activePool[i];
            Cluster target = null;
            for (int c = 0; c < clusterCount; c++) {
                Cluster cand = clusterPool[c];
                if (cand.memberCount >= MAX_MEMBERS_PER_CLUSTER) continue;
                if (cand.isPointLight != light.isPointLight) continue;
                if ((cand.frame.range > 8.5f) != (light.range > 8.5f)) continue;
                if (cand.frame.lamp.distanceSquared(light.pos) > CLUSTER_MAX_DIST_SQ) continue;
                if (cand.frame.forward.dot(light.fwd) < CLUSTER_MIN_COS) continue;
                target = cand;
                break;
            }
            if (target == null) {
                if (clusterCount >= MAX_CLUSTERS) continue;
                target = clusterPool[clusterCount++];
                target.memberCount = 0;
                target.castShadows = light.castShadows;
                target.isPointLight = light.isPointLight;
                target.frame.lamp.set(light.pos);
                target.frame.forward.set(light.fwd);
                target.frame.up.set(light.up);
                target.frame.range = light.range;
            } else {
                target.castShadows |= light.castShadows;
            }
            target.members[target.memberCount++] = light;
        }

        // Finalize cluster frames, conservative cone envelopes, and cookie signatures.
        for (int c = 0; c < clusterCount; c++) {
            finalizeCluster(clusterPool[c]);
        }
        return clusterCount;
    }

    private void finalizeCluster(Cluster cluster) {
        int n = cluster.memberCount;
        LowBeamFrame f = cluster.frame;
        f.lamp.zero();
        f.forward.zero();
        f.up.zero();
        float maxRange = 0f;
        for (int i = 0; i < n; i++) {
            ActiveLight m = cluster.members[i];
            f.lamp.add(m.pos);
            f.forward.add(m.fwd);
            f.up.add(m.up);
            if (m.range > maxRange) maxRange = m.range;
        }
        float invN = 1f / n;
        f.lamp.mul(invN);
        f.forward.normalize();
        f.up.normalize();
        f.up.cross(f.forward, f.side);
        if (f.side.lengthSquared() < 1e-6f) {
            f.side.set(1, 0, 0);
        } else {
            f.side.normalize();
        }
        f.forward.cross(f.side, f.up).normalize();

        f.range = maxRange;
        cluster.refDist = Math.min(maxRange * 0.45f, 7.0f);
        float maxW = 0.30f, maxH = 0.24f;
        long sig = 0x9E3779B97F4A7C15L ^ n;

        for (int i = 0; i < n; i++) {
            ActiveLight m = cluster.members[i];
            tmp.set(m.pos).sub(f.lamp);
            float offSide = tmp.dot(f.side);
            float offUp = tmp.dot(f.up);
            float aimSide = m.fwd.dot(f.side);
            float aimUp = m.fwd.dot(f.up);
            float edgeW = Math.abs(offSide / cluster.refDist + aimSide) + m.widthTan;
            float edgeH = Math.abs(offUp / cluster.refDist + aimUp) + m.heightTan;
            if (edgeW > maxW) maxW = edgeW;
            if (edgeH > maxH) maxH = edgeH;

            // Quantized member signature so rigid vehicle motion keeps signature constant (0 rebakes/frame).
            sig = mixHash(sig, Math.round(offSide * 10f));
            sig = mixHash(sig, Math.round(offUp * 10f));
            sig = mixHash(sig, Math.round(aimSide * 20f));
            sig = mixHash(sig, Math.round(aimUp * 20f));
            sig = mixHash(sig, Math.round(m.widthTan * 20f));
            sig = mixHash(sig, Math.round(m.heightTan * 20f));
            sig = mixHash(sig, Math.round(m.r * 31f) | (Math.round(m.g * 31f) << 5) | (Math.round(m.b * 31f) << 10));
            sig = mixHash(sig, Math.round(m.brightness * 16f) | (m.hasCutoff ? 0x100 : 0));
        }

        f.width = Math.min(1.15f, maxW);
        f.height = Math.min(0.85f, maxH);
        cluster.signature = mixHash(sig, Math.round(f.width * 20f) | (Math.round(f.height * 20f) << 8));
    }

    /**
     * Composites a {@code size x size} additive (and shadow A/B) cookie texture by
     * stacking every member lamp's beam lobe at its relative position and aim.
     * Border pixels are strictly black ({@code 0x00000000}) for GL_CLAMP_TO_EDGE safety.
     */
    static void bakeClusterCookie(Cluster cluster, int size, int[] outEyesAbgr, int[] outShadowAbgr) {
        LowBeamFrame f = cluster.frame;
        int n = cluster.memberCount;
        float refDist = cluster.refDist;
        float cWidth = f.width;
        float cHeight = f.height;

        // Precompute each member's offset and basis in cluster-local coordinates.
        float[] mOffF = new float[n], mOffS = new float[n], mOffU = new float[n];
        float[] mFwdF = new float[n], mFwdS = new float[n], mFwdU = new float[n];
        float[] mSideF = new float[n], mSideS = new float[n], mSideU = new float[n];
        float[] mUpF = new float[n], mUpS = new float[n], mUpU = new float[n];
        Vector3f diff = new Vector3f();
        for (int i = 0; i < n; i++) {
            ActiveLight m = cluster.members[i];
            diff.set(m.pos).sub(f.lamp);
            mOffF[i] = diff.dot(f.forward);
            mOffS[i] = diff.dot(f.side);
            mOffU[i] = diff.dot(f.up);
            mFwdF[i] = m.fwd.dot(f.forward);
            mFwdS[i] = m.fwd.dot(f.side);
            mFwdU[i] = m.fwd.dot(f.up);
            mSideF[i] = m.side.dot(f.forward);
            mSideS[i] = m.side.dot(f.side);
            mSideU[i] = m.side.dot(f.up);
            mUpF[i] = m.up.dot(f.forward);
            mUpS[i] = m.up.dot(f.side);
            mUpU[i] = m.up.dot(f.up);
        }

        double invSpan = 2.0 / (size - 1);
        for (int y = 0; y < size; y++) {
            int row = y * size;
            boolean yBorder = (y == 0 || y == size - 1);
            double vNorm = y * invSpan - 1.0; // -1 top, +1 bottom
            double pyUp = -vNorm * cHeight * refDist;
            double edgeFadeY = yBorder ? 0.0 : MathHelper.clamp((1.0 - Math.abs(vNorm)) * 12.0, 0.0, 1.0);

            for (int x = 0; x < size; x++) {
                if (yBorder || x == 0 || x == size - 1) {
                    outEyesAbgr[row + x] = 0;
                    if (outShadowAbgr != null) outShadowAbgr[row + x] = 0;
                    continue;
                }
                double hNorm = x * invSpan - 1.0;
                double pxSide = hNorm * cWidth * refDist;
                double edgeFade = edgeFadeY * MathHelper.clamp((1.0 - Math.abs(hNorm)) * 12.0, 0.0, 1.0);

                double sumR = 0.0, sumG = 0.0, sumB = 0.0;
                for (int i = 0; i < n; i++) {
                    ActiveLight m = cluster.members[i];
                    double df = refDist - mOffF[i];
                    double ds = pxSide - mOffS[i];
                    double du = pyUp - mOffU[i];
                    double dm = df * mFwdF[i] + ds * mFwdS[i] + du * mFwdU[i];
                    if (dm <= 0.1) continue;
                    double sm = df * mSideF[i] + ds * mSideS[i] + du * mSideU[i];
                    double um = df * mUpF[i] + ds * mUpS[i] + du * mUpU[i];
                    double mh = sm / (dm * m.widthTan);
                    double mv = -um / (dm * m.heightTan);
                    if (Math.abs(mh) >= 1.0 || Math.abs(mv) >= 1.0) continue;

                    double cutoff = m.hasCutoff ? MathHelper.clamp((mv + 0.16) * 12.0, 0.0, 1.0) : 1.0;
                    if (cutoff <= 0.0) continue;
                    double r2 = mh * mh + mv * mv;
                    double corePow = 1.6 + 1.8 * (1.0 - m.focusRatio);
                    double core = r2 < 1.0 ? Math.pow(1.0 - r2, corePow) : 0.0;
                    double hFall = 1.0 - mh * mh;
                    double spill = hFall * hFall * (1.0 - mv * mv);
                    double lobe = cutoff * (0.58 * core + 0.42 * spill) * m.brightness * edgeFade;

                    sumR += lobe * m.r;
                    sumG += lobe * m.g;
                    sumB += lobe * m.b;
                }

                // Soft Reinhard-like compression preserves dual-hotspot peaks without flat clipping.
                double rOut = 1.0 - Math.exp(-1.25 * sumR);
                double gOut = 1.0 - Math.exp(-1.25 * sumG);
                double bOut = 1.0 - Math.exp(-1.25 * sumB);
                int r8 = MathHelper.clamp((int) (rOut * 255.0 + 0.5), 0, 255);
                int g8 = MathHelper.clamp((int) (gOut * 255.0 + 0.5), 0, 255);
                int b8 = MathHelper.clamp((int) (bOut * 255.0 + 0.5), 0, 255);
                int a8 = Math.max(r8, Math.max(g8, b8));
                outEyesAbgr[row + x] = (a8 << 24) | (b8 << 16) | (g8 << 8) | r8;

                if (outShadowAbgr != null) {
                    if (a8 == 0) {
                        outShadowAbgr[row + x] = 0;
                    } else {
                        int sr = Math.min(255, (r8 * 255) / a8);
                        int sg = Math.min(255, (g8 * 255) / a8);
                        int sb = Math.min(255, (b8 * 255) / a8);
                        outShadowAbgr[row + x] = (a8 << 24) | (sb << 16) | (sg << 8) | sr;
                    }
                }
            }
        }
    }

    private boolean computeRestBasis(NodeContainer nodes, int rIdx, int xIdx, int yIdx) {
        rex.set(nodes.baseX[xIdx] - nodes.baseX[rIdx],
                nodes.baseY[xIdx] - nodes.baseY[rIdx],
                nodes.baseZ[xIdx] - nodes.baseZ[rIdx]);
        tmp.set(nodes.baseX[yIdx] - nodes.baseX[rIdx],
                nodes.baseY[yIdx] - nodes.baseY[rIdx],
                nodes.baseZ[yIdx] - nodes.baseZ[rIdx]);
        float lx = rex.length(), ly = tmp.length();
        if (!(lx > 1e-5f) || !(ly > 1e-5f)) return false;
        rex.mul(1f / lx);
        rex.cross(tmp, rez);
        float lz = rez.length();
        if (!(lz > 1e-4f)) return false;
        rez.mul(1f / lz);
        rez.cross(rex, rey).normalize();
        return true;
    }

    /** Same documented intrinsic -X, -Z, +Y inverse base rotation as {@link me.mzy.tawami.simulation.physics.PropRuntime}. */
    private static void localBaseRotationMatrix(float rxDeg, float ryDeg, float rzDeg, Matrix3f out) {
        out.identity()
                .rotateX((float) Math.toRadians(-rxDeg))
                .rotateZ((float) Math.toRadians(-rzDeg))
                .rotateY((float) Math.toRadians(ryDeg))
                .transpose();
    }

    /** Passive JBeam global Euler rotation mapped into engine axes, matching PropRuntime. */
    private static void globalRotationMatrix(float rxDeg, float ryDeg, float rzDeg, Matrix3f out) {
        Matrix3f jbeam = new Matrix3f().identity()
                .rotateY((float) Math.toRadians(ryDeg))
                .rotateZ((float) Math.toRadians(rzDeg))
                .rotateX((float) Math.toRadians(rxDeg))
                .transpose();
        Matrix3f j2e = new Matrix3f(1, 0, 0, 0, 0, -1, 0, 1, 0); // columns: (1,0,0), (0,0,1), (0,-1,0)
        Matrix3f e2j = new Matrix3f(j2e).transpose();
        out.set(j2e).mul(jbeam).mul(e2j);
    }

    private static long mixHash(long h, long v) {
        h ^= v + 0x9E3779B97F4A7C15L + (h << 6) + (h >>> 2);
        return h;
    }
}
