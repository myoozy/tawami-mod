package me.mzy.tawami.simulation.physics;

/**
 * Render interpolation for pressure-wheel nodes.
 *
 * <p>Linear interpolation of a fast-spinning wheel between snapshots follows
 * the chord instead of the arc, so the wheel visibly shrinks at mid-frame and
 * breathes as the angle between snapshots changes. Wheel nodes are instead
 * rotated around the interpolated axle (keeping their interpolated radius),
 * while the suspension axle nodes and ordinary body nodes remain linear.</p>
 */
public final class WheelVisualInterpolation {
    private static final double EPSILON = 1.0e-8;

    private WheelVisualInterpolation() {}

    /** Flat [x-block, y-block, z-block] snapshots used by {@link PhysicsRenderTimeline}. */
    public static void applyFlat(WheelContainer wheels, int count,
                                 float[] lowerFlat, float[] upperFlat, float alpha,
                                 float[] outX, float[] outY, float[] outZ) {
        if (wheels == null || wheels.count <= 0 || count <= 0) return;
        float a = clampAlpha(alpha);
        for (int w = 0; w < wheels.count; w++) {
            int axleA = wheels.node1[w], axleB = wheels.node2[w];
            if (!validAxle(axleA, axleB, count)) continue;
            double lcx = (lowerFlat[axleA] + lowerFlat[axleB]) * 0.5;
            double lcy = (lowerFlat[count + axleA] + lowerFlat[count + axleB]) * 0.5;
            double lcz = (lowerFlat[count * 2 + axleA] + lowerFlat[count * 2 + axleB]) * 0.5;
            double ucx = (upperFlat[axleA] + upperFlat[axleB]) * 0.5;
            double ucy = (upperFlat[count + axleA] + upperFlat[count + axleB]) * 0.5;
            double ucz = (upperFlat[count * 2 + axleA] + upperFlat[count * 2 + axleB]) * 0.5;
            double axisX = (upperFlat[axleB] - upperFlat[axleA])
                    + (lowerFlat[axleB] - lowerFlat[axleA]);
            double axisY = (upperFlat[count + axleB] - upperFlat[count + axleA])
                    + (lowerFlat[count + axleB] - lowerFlat[count + axleA]);
            double axisZ = (upperFlat[count * 2 + axleB] - upperFlat[count * 2 + axleA])
                    + (lowerFlat[count * 2 + axleB] - lowerFlat[count * 2 + axleA]);
            double axisLen = Math.sqrt(axisX * axisX + axisY * axisY + axisZ * axisZ);
            if (!(axisLen > EPSILON) || !Double.isFinite(axisLen)) continue;
            axisX /= axisLen; axisY /= axisLen; axisZ /= axisLen;
            int base = w * WheelContainer.MAX_RAYS;
            int rays = Math.min(wheels.numRays[w], WheelContainer.MAX_RAYS);
            boolean hasTire = wheels.tireRadius[w] > 0.0f;
            for (int ray = 0; ray < rays; ray++) {
                for (int side = 0; side < 4; side++) {
                    int node = switch (side) {
                        case 0 -> wheels.hubInnerNodes[base + ray];
                        case 1 -> wheels.hubOuterNodes[base + ray];
                        case 2 -> hasTire ? wheels.tireInnerNodes[base + ray] : -1;
                        default -> hasTire ? wheels.tireOuterNodes[base + ray] : -1;
                    };
                    if (node < 0 || node >= count) continue;
                    interpolateNode(axisX, axisY, axisZ,
                            lcx, lcy, lcz, ucx, ucy, ucz,
                            lowerFlat[node], lowerFlat[count + node], lowerFlat[count * 2 + node],
                            upperFlat[node], upperFlat[count + node], upperFlat[count * 2 + node],
                            a, outX, outY, outZ, node);
                }
            }
        }
    }

    /** Separate-axis snapshots used by the client fallback render path (remote / pre-timeline). */
    public static void applySeparate(WheelContainer wheels, int count,
                                     float[] lowerX, float[] lowerY, float[] lowerZ,
                                     float[] upperX, float[] upperY, float[] upperZ,
                                     float alpha, float[] outX, float[] outY, float[] outZ) {
        if (wheels == null || wheels.count <= 0 || count <= 0) return;
        float a = clampAlpha(alpha);
        for (int w = 0; w < wheels.count; w++) {
            int axleA = wheels.node1[w], axleB = wheels.node2[w];
            if (!validAxle(axleA, axleB, count)) continue;
            double lcx = (lowerX[axleA] + lowerX[axleB]) * 0.5;
            double lcy = (lowerY[axleA] + lowerY[axleB]) * 0.5;
            double lcz = (lowerZ[axleA] + lowerZ[axleB]) * 0.5;
            double ucx = (upperX[axleA] + upperX[axleB]) * 0.5;
            double ucy = (upperY[axleA] + upperY[axleB]) * 0.5;
            double ucz = (upperZ[axleA] + upperZ[axleB]) * 0.5;
            double axisX = (upperX[axleB] - upperX[axleA]) + (lowerX[axleB] - lowerX[axleA]);
            double axisY = (upperY[axleB] - upperY[axleA]) + (lowerY[axleB] - lowerY[axleA]);
            double axisZ = (upperZ[axleB] - upperZ[axleA]) + (lowerZ[axleB] - lowerZ[axleA]);
            double axisLen = Math.sqrt(axisX * axisX + axisY * axisY + axisZ * axisZ);
            if (!(axisLen > EPSILON) || !Double.isFinite(axisLen)) continue;
            axisX /= axisLen; axisY /= axisLen; axisZ /= axisLen;
            int base = w * WheelContainer.MAX_RAYS;
            int rays = Math.min(wheels.numRays[w], WheelContainer.MAX_RAYS);
            boolean hasTire = wheels.tireRadius[w] > 0.0f;
            for (int ray = 0; ray < rays; ray++) {
                for (int side = 0; side < 4; side++) {
                    int node = switch (side) {
                        case 0 -> wheels.hubInnerNodes[base + ray];
                        case 1 -> wheels.hubOuterNodes[base + ray];
                        case 2 -> hasTire ? wheels.tireInnerNodes[base + ray] : -1;
                        default -> hasTire ? wheels.tireOuterNodes[base + ray] : -1;
                    };
                    if (node < 0 || node >= count) continue;
                    interpolateNode(axisX, axisY, axisZ,
                            lcx, lcy, lcz, ucx, ucy, ucz,
                            lowerX[node], lowerY[node], lowerZ[node],
                            upperX[node], upperY[node], upperZ[node],
                            a, outX, outY, outZ, node);
                }
            }
        }
    }

    private static boolean validAxle(int axleA, int axleB, int count) {
        return axleA >= 0 && axleB >= 0 && axleA < count && axleB < count;
    }

    private static void interpolateNode(
            double axisX, double axisY, double axisZ,
            double lcx, double lcy, double lcz, double ucx, double ucy, double ucz,
            double lx, double ly, double lz, double ux, double uy, double uz,
            float alpha, float[] outX, float[] outY, float[] outZ, int node) {
        double vlx = lx - lcx, vly = ly - lcy, vlz = lz - lcz;
        double vux = ux - ucx, vuy = uy - ucy, vuz = uz - ucz;
        double lAxial = vlx * axisX + vly * axisY + vlz * axisZ;
        double uAxial = vux * axisX + vuy * axisY + vuz * axisZ;
        double plx = vlx - lAxial * axisX, ply = vly - lAxial * axisY, plz = vlz - lAxial * axisZ;
        double pux = vux - uAxial * axisX, puy = vuy - uAxial * axisY, puz = vuz - uAxial * axisZ;
        double lRadius = Math.sqrt(plx * plx + ply * ply + plz * plz);
        double uRadius = Math.sqrt(pux * pux + puy * puy + puz * puz);
        double px, py, pz;
        if (lRadius > EPSILON && uRadius > EPSILON) {
            double crossX = axisY * plz - axisZ * ply;
            double crossY = axisZ * plx - axisX * plz;
            double crossZ = axisX * ply - axisY * plx;
            double cosAngle = (plx * pux + ply * puy + plz * puz) / (lRadius * uRadius);
            double sinAngle = (crossX * pux + crossY * puy + crossZ * puz) / (lRadius * uRadius);
            double angle = Math.atan2(sinAngle, Math.max(-1.0, Math.min(1.0, cosAngle))) * alpha;
            double cos = Math.cos(angle), sin = Math.sin(angle);
            double radius = lRadius + (uRadius - lRadius) * alpha;
            double scale = radius / lRadius;
            px = (plx * cos + crossX * sin) * scale;
            py = (ply * cos + crossY * sin) * scale;
            pz = (plz * cos + crossZ * sin) * scale;
        } else {
            px = plx + (pux - plx) * alpha;
            py = ply + (puy - ply) * alpha;
            pz = plz + (puz - plz) * alpha;
        }
        double axial = lAxial + (uAxial - lAxial) * alpha;
        outX[node] = (float) (lcx + (ucx - lcx) * alpha + px + axial * axisX);
        outY[node] = (float) (lcy + (ucy - lcy) * alpha + py + axial * axisY);
        outZ[node] = (float) (lcz + (ucz - lcz) * alpha + pz + axial * axisZ);
    }

    private static float clampAlpha(float alpha) {
        return Float.isFinite(alpha) ? Math.max(0.0f, Math.min(1.0f, alpha)) : 0.0f;
    }
}
