package me.mzy.tawami.simulation.physics;

import org.joml.Matrix3d;
import org.joml.Matrix3dc;
import org.joml.Vector3d;
import org.joml.Vector3dc;

/** A JBeam latch target attached to three moving nodes. */
public record LatchTrigger(
        String id, SoftBodyVehicle.LatchHandle handle, String mustReleaseFirst, boolean useAuthoredStop,
        int refNode, int xNode, int yNode,
        boolean sphere, PhysicsSpecs.Vec3 size, PhysicsSpecs.Vec3 offset, PhysicsSpecs.Vec3 rotation,
        PhysicsSpecs.Vec3 legacyRotation,
        double outwardSign
) {
    // Thin authored targets get a small aiming tolerance.
    private static final double PICK_MARGIN = 0.025;

    public Volume volume(Vector3dc ref, Vector3dc x, Vector3dc y) {
        Vector3d axisX = x.sub(ref, new Vector3d()).normalize();
        Vector3d authoredY = y.sub(ref, new Vector3d()).normalize();
        Vector3d normal = authoredY.cross(axisX, new Vector3d());
        if (!(normal.lengthSquared() > 1e-10)) return null;
        normal.normalize();
        Vector3d inPlaneY = axisX.cross(normal, new Vector3d());
        Vector3d origin = new Vector3d(ref).fma(offset.x(), axisX)
                .fma(offset.y(), authoredY).fma(offset.z(), normal);
        Vector3d outward = normal.mul(outwardSign, new Vector3d());
        if (sphere) return Volume.sphere(origin, size.x() + PICK_MARGIN, outward);

        // Offsets follow the node plane and its normal. Box dimensions and
        // rotations instead use X, normal, and the orthogonal in-plane axis.
        Matrix3d axes = new Matrix3d().setColumn(0, axisX).setColumn(1, normal).setColumn(2, inPlaneY);
        rotate(rotate(axes, rotation), legacyRotation);
        Vector3d lower = new Vector3d(Math.min(0, size.x()), Math.min(0, size.y()), Math.min(0, size.z()))
                .sub(PICK_MARGIN, PICK_MARGIN, PICK_MARGIN);
        Vector3d upper = new Vector3d(Math.max(0, size.x()), Math.max(0, size.y()), Math.max(0, size.z()))
                .add(PICK_MARGIN, PICK_MARGIN, PICK_MARGIN);
        return new Volume(origin, axes, lower, upper, 0, outward);
    }

    private static Matrix3d rotate(Matrix3d axes, PhysicsSpecs.Vec3 rotation) {
        return axes.rotateX(Math.toRadians(-rotation.x()))
                .rotateZ(Math.toRadians(-rotation.z()))
                .rotateY(Math.toRadians(-rotation.y()));
    }

    /** World-space geometry shared by picking and the debug wireframe. */
    public record Volume(Vector3dc origin, Matrix3dc axes, Vector3dc lower, Vector3dc upper,
                         double radius, Vector3dc outward) {
        public static Volume sphere(Vector3dc center, double radius, Vector3dc outward) {
            return new Volume(center, null, null, null, radius, outward);
        }

        public double hitDistance(Vector3dc start, Vector3dc ray, double reach) {
            Vector3d delta = start.sub(origin, new Vector3d());
            if (radius > 0) {
                double alongRay = -delta.dot(ray);
                double discriminant = radius * radius - (delta.lengthSquared() - alongRay * alongRay);
                if (!(discriminant >= 0.0)) return Double.POSITIVE_INFINITY;
                double halfChord = Math.sqrt(discriminant);
                double distance = Math.max(0, alongRay - halfChord);
                return alongRay + halfChord >= 0 && distance < reach ? distance : Double.POSITIVE_INFINITY;
            }
            Matrix3d inverse = axes.transpose(new Matrix3d());
            Vector3d localStart = inverse.transform(delta);
            Vector3d localRay = inverse.transform(ray, new Vector3d());
            double entry = 0.0;
            double exit = reach;
            for (int axis = 0; axis < 3; axis++) {
                double startOnAxis = localStart.get(axis);
                double direction = localRay.get(axis);
                double min = lower.get(axis);
                double max = upper.get(axis);
                if (Math.abs(direction) < 1e-10) {
                    if (startOnAxis < min || startOnAxis > max) return Double.POSITIVE_INFINITY;
                    continue;
                }
                double first = (min - startOnAxis) / direction;
                double second = (max - startOnAxis) / direction;
                entry = Math.max(entry, Math.min(first, second));
                exit = Math.min(exit, Math.max(first, second));
                if (entry > exit) return Double.POSITIVE_INFINITY;
            }
            return entry < reach ? entry : Double.POSITIVE_INFINITY;
        }

        public Vector3d corner(int bits) {
            return axes.transform(
                    (bits & 1) == 0 ? lower.x() : upper.x(),
                    (bits & 2) == 0 ? lower.y() : upper.y(),
                    (bits & 4) == 0 ? lower.z() : upper.z(), new Vector3d()).add(origin);
        }

        /** Representative world-space center used by the interaction highlight marker. */
        public Vector3d center() {
            return radius > 0 ? new Vector3d(origin) : corner(0).lerp(corner(7), 0.5);
        }

        /** Conservative world-space radius of the volume for proximity highlighting. */
        public double boundingRadius() {
            return radius > 0 ? radius : lower.distance(upper) * 0.5;
        }
    }
}
