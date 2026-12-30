package me.mzy.tawami.simulation.physics;

/**
 * Samples centre-of-mass velocity, longitudinal acceleration, horizontal speed,
 * sideslip, body pitch/roll attitude, and rider anchor position for one
 * {@link SoftBodyVehicle}.
 */
final class VehicleMotionSampler {
    private static final double MIN_BODY_AXIS_LENGTH = 1.0e-9;

    private final SoftBodyVehicle vehicle;
    private final float[] riderAnchorScratch = new float[3];
    private final float[] previousComVelocity = new float[3];
    private boolean hasPreviousComVelocity;
    private double bodyForwardX;
    private double bodyForwardY;
    private double bodyForwardZ;
    private double horizontalSpeedMps;
    private double sideslipRadians = Double.NaN;

    VehicleMotionSampler(SoftBodyVehicle vehicle) {
        this.vehicle = vehicle;
    }

    double horizontalSpeedMps() {
        return horizontalSpeedMps;
    }

    double sideslipRadians() {
        return sideslipRadians;
    }

    boolean resolveRiderAnchor(float[] out) {
        if (out == null || out.length < 3) {
            throw new IllegalArgumentException("rider anchor output must hold three values");
        }
        NodeContainer nodes = vehicle.nodes;
        if (vehicle.cameras.sampleDriver(nodes.posX, nodes.posY, nodes.posZ, nodes.count, out)) {
            return true;
        }

        nodes.getMedianPosition(riderAnchorScratch);
        out[0] = riderAnchorScratch[0];
        out[1] = riderAnchorScratch[1];
        out[2] = riderAnchorScratch[2];
        return false;
    }

    boolean bodyAttitudeDeg(float[] out) {
        NodeContainer nodes = vehicle.nodes;
        VehicleCameraData.RefNodes refs = vehicle.cameras.refNodes();
        if (!sampleBodyForward(refs)) return false;
        int r = refs.ref();
        int l = refs.left();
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

    void sample(double dt) {
        NodeContainer nodes = vehicle.nodes;
        if (dt <= 0.0 || nodes.count == 0) return;

        double totalMass = 0.0;
        double vx = 0.0;
        double vy = 0.0;
        double vz = 0.0;
        for (int i = 0; i < nodes.count; i++) {
            double mass = nodes.mass[i];
            totalMass += mass;
            vx += nodes.velX[i] * mass;
            vy += nodes.velY[i] * mass;
            vz += nodes.velZ[i] * mass;
        }
        if (totalMass < 1.0e-9) return;
        vx /= totalMass;
        vy /= totalMass;
        vz /= totalMass;
        vehicle.bodySpeedMps = (float) Math.sqrt(vx * vx + vy * vy + vz * vz);

        horizontalSpeedMps = Math.hypot(vx, vz);
        boolean hasAxis = sampleBodyForward(vehicle.cameras.refNodes());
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

        vehicle.longitudinalAccelG = hasAxis
                ? (float) ((ax * bodyForwardX + ay * bodyForwardY + az * bodyForwardZ) / 9.80665)
                : 0.0f;
    }

    void reset() {
        hasPreviousComVelocity = false;
        vehicle.longitudinalAccelG = 0.0f;
        vehicle.bodySpeedMps = 0.0f;
        horizontalSpeedMps = 0.0;
        sideslipRadians = Double.NaN;
    }

    private boolean sampleBodyForward(VehicleCameraData.RefNodes refs) {
        if (refs == null) return false;
        NodeContainer nodes = vehicle.nodes;
        int r = refs.ref();
        int b = refs.back();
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
}
