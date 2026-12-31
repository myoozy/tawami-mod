package me.mzy.tawami.simulation.physics;

import java.util.Arrays;
import java.util.BitSet;

/** Render-thread only. Collapse torn triangles in place, preserving material draw ranges. */
public final class FlexbodyTears {
    private final FlexbodyContainer f;
    private final int[] indices;
    private int[] seen;
    private int[] pending = new int[0];
    private int count;
    private final double[] points = new double[9];
    private final double[] rest = new double[9];
    private int first, limit;
    private int revision;
    private int[] removed = new int[0];
    private int used;
    private static final int BLOCK = 3 * 64;
    private final BitSet[] blocks;
    private final BitSet dirty = new BitSet();
    private final int[] representative;

    public FlexbodyTears(FlexbodyContainer flex, int[] indices) {
        this.f = flex;
        this.indices = indices;
        seen = f.originalIslands;
        revision = f.repairRevision;
        int size = seen == null ? 0 : seen.length;
        blocks = new BitSet[size];
        representative = new int[size];
        if (size == 0) return;
        for (int i = 0; i < size; i++) representative[seen[i]] = i;
        for (int j = 0; j < indices.length; j++) {
            int i = indices[j];
            if (!deforming(i)) continue;
            mark(f.vCenterNode[i], j / BLOCK);
            mark(f.vVxNode[i], j / BLOCK);
            mark(f.vVyNode[i], j / BLOCK);
            mark(f.vVzNode[i], j / BLOCK);
        }
    }

    private void mark(int node, int block) {
        if (node < 0) return;
        if (blocks[node] == null) blocks[node] = new BitSet();
        blocks[node].set(block);
    }

    public int firstChanged() { return first; }
    public int changedLimit() { return limit; }

    private boolean split(int a, int b) {
        return a >= 0 && b >= 0 && f.originalIslands[a] == f.originalIslands[b] && seen[a] != seen[b];
    }

    private boolean mixed(int i) {
        int c = f.vCenterNode[i];
        return split(c, f.vVxNode[i]) || split(c, f.vVyNode[i]) || split(c, f.vVzNode[i]);
    }

    private boolean deforming(int i) {
        // Rigid props also use cross-Z, but their synthetic render nodes follow
        // the physical node range. They have no islands or physics rest pose.
        return (f.vUseCrossZ[i] || f.vVzNode[i] >= 0)
                && physical(f.vCenterNode[i]) && physical(f.vVxNode[i]) && physical(f.vVyNode[i])
                && (f.vVzNode[i] == -1 || physical(f.vVzNode[i]));
    }

    private boolean physical(int node) {
        return node >= 0 && node < blocks.length;
    }

    private void refresh(int[] current) {
        seen = current;
        count = 0;
        dirty.clear();
        // A newly separated pair cannot both remain with the original island's representative.
        for (int i = 0; i < current.length; i++) {
            if (blocks[i] != null && current[i] != current[representative[f.originalIslands[i]]]) {
                dirty.or(blocks[i]);
            }
        }
        for (int block = dirty.nextSetBit(0); block >= 0; block = dirty.nextSetBit(block+1)) {
            scan(block * BLOCK, Math.min(indices.length, (block+1)*BLOCK));
        }
    }

    private void scan(int start, int end) {
        for (int j = start; j + 2 < end; j += 3) {
            int a = indices[j], b = indices[j+1], c = indices[j+2];
            if (a == b || b == c || c == a || !deforming(a) || !deforming(b) || !deforming(c)) continue;
            int x = f.vCenterNode[a], y = f.vCenterNode[b], z = f.vCenterNode[c];
            if (!(split(x,y) || split(y,z) || split(z,x) || mixed(a) || mixed(b) || mixed(c))) continue;
            if (count == pending.length) pending = Arrays.copyOf(pending, Math.max(64, count * 2));
            pending[count++] = j;
        }
    }

    public boolean update(float[] x, float[] y, float[] z) {
        first = indices.length;
        limit = 0;
        int nextRevision = f.repairRevision;
        if (revision != nextRevision) {
            revision = nextRevision;
            while (used > 0) {
                int c = removed[--used], b = removed[--used], j = removed[--used];
                indices[j+1] = b;
                indices[j+2] = c;
                first = Math.min(first, j);
                limit = Math.max(limit, j+3);
            }
            count = 0;
            seen = f.originalIslands;
        }
        int[] current = f.renderIslands;
        if (current == null || f.originalIslands == null || current.length != f.originalIslands.length) return false;
        if (seen != current) refresh(current);
        for (int p = count - 1; p >= 0; p--) {
            int j = pending[p];
            for (int k = 0; k < 3; k++) {
                int i = indices[j+k];
                position(f, i, x, y, z, points, 3*k);
                position(f, i, f.restNodes[0], f.restNodes[1], f.restNodes[2], rest, 3*k);
            }
            if (!torn(0,3) && !torn(3,6) && !torn(6,0)) continue;
            if (used == removed.length) removed = Arrays.copyOf(removed, Math.max(96, used * 2));
            removed[used++] = j;
            removed[used++] = indices[j+1];
            removed[used++] = indices[j+2];
            indices[j+1] = indices[j+2] = indices[j];
            first = Math.min(first, j);
            limit = Math.max(limit, j+3);
            pending[p] = pending[--count];
        }
        return first < limit;
    }

    private boolean torn(int a, int b) {
        double length = squared(points[a]-points[b], points[a+1]-points[b+1], points[a+2]-points[b+2]);
        if (length <= .16) return false;
        double base = squared(rest[a]-rest[b], rest[a+1]-rest[b+1], rest[a+2]-rest[b+2]);
        return length > 4*base && Math.sqrt(length) > Math.sqrt(base) + .4;
    }

    private static double squared(double x, double y, double z) {
        return x*x + y*y + z*z;
    }

    static void position(FlexbodyContainer f, int i, float[] x, float[] y, float[] z, double[] out, int start) {
        int c = f.vCenterNode[i], a = f.vVxNode[i], b = f.vVyNode[i], d = f.vVzNode[i];
        double ax = x[a]-x[c], ay = y[a]-y[c], az = z[a]-z[c];
        double ux = x[b]-x[c], uy = y[b]-y[c], uz = z[b]-z[c];
        double dx, dy, dz;
        if (d >= 0) {
            dx = x[d]-x[c]; dy = y[d]-y[c]; dz = z[d]-z[c];
        } else {
            dx = ay*uz-az*uy; dy = az*ux-ax*uz; dz = ax*uy-ay*ux;
            double area = Math.sqrt(squared(dx,dy,dz));
            double t = Math.clamp((area / Math.max(f.vRestCrossLength[i], 1e-6) - .05)/.20, 0, 1);
            double scale = area > 1e-5 ? t*t*(3-2*t)/area : 0;
            dx *= scale; dy *= scale; dz *= scale;
        }
        double u = f.vWeightX[i], v = f.vWeightY[i], w = f.vWeightZ[i];
        double rx = ax*u + ux*v + dx*w, ry = ay*u + uy*v + dy*w, rz = az*u + uz*v + dz*w;
        out[start] = x[c]+rx;
        out[start+1] = y[c]+ry;
        out[start+2] = z[c]+rz;
    }
}
