package me.mzy.tawami.simulation.physics;

import java.util.HashMap;
import java.util.Map;

/** Cascaded slot transform data shared by assembly, physics bindings and render-only props. */
public class SlotTransform {
    // Camera-only slot scope, kept separate from legacy numeric vehicle variables.
    public final Map<String, Object> seatVariables = new HashMap<>();
    public double seatRotX, seatRotY, seatRotZ;
    public double posX = 0.0, posY = 0.0, posZ = 0.0;
    public double offsetX = 0.0, offsetY = 0.0, offsetZ = 0.0;
    public double rotX = 0.0, rotY = 0.0, rotZ = 0.0;

    public SlotTransform() {}

    public SlotTransform(SlotTransform parent) {
        seatVariables.putAll(parent.seatVariables);
        seatRotX = parent.seatRotX;
        seatRotY = parent.seatRotY;
        seatRotZ = parent.seatRotZ;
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
