package me.mzy.tawami.simulation.physics;

import java.util.HashMap;
import java.util.Map;

/** Cascaded slot transform data shared by assembly, physics bindings and render-only props. */
public class SlotTransform {
    // Camera-only slot scope, kept separate from legacy numeric vehicle variables.
    public final Map<String, Object> seatVariables = new HashMap<>();
    // Numbered slot operations inherit by name; a child replaces the same operation.
    public final Map<Integer, double[]> seatRotations = new HashMap<>();
    public final Map<Integer, double[]> seatOffsets = new HashMap<>();
    public final Map<Integer, double[]> seatMoves = new HashMap<>();
    public double posX = 0.0, posY = 0.0, posZ = 0.0;
    public double offsetX = 0.0, offsetY = 0.0, offsetZ = 0.0;
    public double rotX = 0.0, rotY = 0.0, rotZ = 0.0;

    public SlotTransform() {}

    /** Maps an occupant-local point through the inherited, numbered slot frame. */
    public double[] transformSeatPoint(double x, double y, double z) {
        var orders = new java.util.TreeSet<Integer>();
        orders.addAll(seatRotations.keySet());
        orders.addAll(seatOffsets.keySet());
        orders.addAll(seatMoves.keySet());
        // Intrinsic operations move the frame in ascending order. To map a local
        // point into the parent frame, apply the composed operations in reverse.
        for (int order : orders.descendingSet()) {
            double[] move = seatMoves.get(order);
            if (move != null) { x += move[0]; y += move[1]; z += move[2]; }
            double[] offset = seatOffsets.get(order);
            if (offset != null) { x += x < 0 ? -offset[0] : offset[0]; y += offset[1]; z += offset[2]; }
            double[] rotation = seatRotations.get(order);
            if (rotation != null) {
                SlotTransform axes = new SlotTransform();
                axes.rotX = rotation[0]; axes.rotY = rotation[1]; axes.rotZ = rotation[2];
                double[] p = axes.transformNode(x - rotation[3], y - rotation[4], z - rotation[5]);
                x = p[0] + rotation[3]; y = p[1] + rotation[4]; z = p[2] + rotation[5];
            }
        }
        return new double[]{x, y, z};
    }

    public SlotTransform(SlotTransform parent) {
        seatVariables.putAll(parent.seatVariables);
        seatRotations.putAll(parent.seatRotations);
        seatOffsets.putAll(parent.seatOffsets);
        seatMoves.putAll(parent.seatMoves);
        posX = parent.posX;
        posY = parent.posY;
        posZ = parent.posZ;
        offsetX = parent.offsetX;
        offsetY = parent.offsetY;
        offsetZ = parent.offsetZ;
        rotX = parent.rotX;
        rotY = parent.rotY;
        rotZ = parent.rotZ;
    }

    // Slot fields are mutable while assembling parts. Cache only the rotation
    // and refresh it when an authored angle changes, including signed zero.
    private transient volatile Rotation rotation;

    private record Rotation(double x, double y, double z, double cosX, double sinX,
                            double cosY, double sinY, double cosZ, double sinZ) {
        Rotation(double x, double y, double z) {
            this(x, y, z, Math.cos(Math.toRadians(x)), Math.sin(Math.toRadians(x)),
                    Math.cos(Math.toRadians(y)), Math.sin(Math.toRadians(y)),
                    Math.cos(Math.toRadians(z)), Math.sin(Math.toRadians(z)));
        }
    }

    /** Applies slot offsets, accumulated Z/Y/X Euler rotation and final translation. */
    public double[] transformNode(double x, double y, double z) {
        double[] result = new double[3];
        transformNode(x, y, z, result);
        return result;
    }

    /** Writes XYZ to caller-owned storage for bulk mesh binding. */
    public void transformNode(double x, double y, double z, double[] result) {
        double appliedOffX = (x < 0.0) ? -offsetX : offsetX;
        double lx = x + appliedOffX;
        double ly = y + offsetY;
        double lz = z + offsetZ;
        Rotation r = rotation;
        if (r == null || Double.compare(r.x, rotX) != 0 || Double.compare(r.y, rotY) != 0
                || Double.compare(r.z, rotZ) != 0) {
            r = new Rotation(rotX, rotY, rotZ);
            rotation = r;
        }
        double x1 = lx * r.cosZ - ly * r.sinZ;
        double y1 = lx * r.sinZ + ly * r.cosZ;
        double x2 = x1 * r.cosY + lz * r.sinY;
        double z2 = -x1 * r.sinY + lz * r.cosY;
        result[0] = x2 + posX;
        result[1] = (y1 * r.cosX - z2 * r.sinX) + posY;
        result[2] = (y1 * r.sinX + z2 * r.cosX) + posZ;
    }
}
