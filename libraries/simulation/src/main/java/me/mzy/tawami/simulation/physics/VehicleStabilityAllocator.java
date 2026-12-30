package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.util.Utility;

import java.util.List;

/**
 * Registers every beam constraint family on a {@link SoftBodyVehicle} into a
 * {@link DirectionalStabilityLimiter}, solves the per-node directional budget,
 * and writes clamped stiffness, damping, and actuator ceilings back to the
 * containers.
 */
final class VehicleStabilityAllocator {
    private static final float KINDA_SMALL_NUMBER = SoftBodyVehicle.KINDA_SMALL_NUMBER;

    private VehicleStabilityAllocator() {
    }

    /**
     * A limiter with every constraint family registered, plus the constraint id each
     * beam index maps to. {@link #limit} solves it and writes the result back;
     * {@link #debugBudgetPressureAt} solves it and discards it.
     */
    private record Registration(
            DirectionalStabilityLimiter limiter,
            int[] normalIds, int[] supportIds, int[] boundedIds,
            int[] lBeamIds, float[] lBeamDampingCeilings, int[] anisotropicIds) {
    }

    /**
     * Constraint id of the first bounded beam under the registration order used by
     * {@link #register}; lets a diagnostic label the ids it gets back from
     * {@link #debugBudgetPressureAt}.
     */
    static int boundedConstraintOffset(SoftBodyVehicle vehicle) {
        return vehicle.normalBeams.count + vehicle.supportBeams.count;
    }

    /**
     * Diagnostic only: re-registers and re-solves the stability limiter, then
     * reports how the budget at {@code node} is distributed across its constraints.
     * Writes nothing back to any container, so it is safe to call after assembly.
     */
    static List<DirectionalStabilityLimiter.NodePressure> debugBudgetPressureAt(
            SoftBodyVehicle vehicle, int node, float invDt, float safetyFraction) {
        Registration registration = register(vehicle, invDt, safetyFraction);
        registration.limiter().solve();
        return registration.limiter().pressure(node);
    }

    static void limit(SoftBodyVehicle vehicle, float invDt, float safetyFraction) {
        Registration registration = register(vehicle, invDt, safetyFraction);
        DirectionalStabilityLimiter limiter = registration.limiter();
        NodeContainer nodes = vehicle.nodes;
        BoundedBeamContainer boundedBeams = vehicle.boundedBeams;
        LBeamContainer lBeams = vehicle.lBeams;
        AnisotropicBeamContainer anisotropicBeams = vehicle.anisotropicBeams;
        float dt = 1.0f / invDt;
        int[] boundedIds = registration.boundedIds();

        limiter.solve();

        allocateAxialBeams(nodes, vehicle.normalBeams, registration.normalIds(), limiter, invDt, dt);
        allocateAxialBeams(nodes, vehicle.supportBeams, registration.supportIds(), limiter, invDt, dt);
        for (int i = 0; i < boundedBeams.count; i++) {
            float dampingCeiling = axialDampingCeiling(nodes, boundedBeams, i, invDt, dt);
            float stiffness = Math.max(Utility.positive(boundedBeams.spring[i]),
                    Utility.positive(boundedBeams.limitSpring[i]));
            float damping = Utility.maxPositive(
                    boundedBeams.damp[i], boundedBeams.limitDamp[i],
                    boundedBeams.limitDampRebound[i], boundedBeams.dampFast[i],
                    boundedBeams.dampRebound[i], boundedBeams.dampReboundFast[i]);
            // The ceiling is the budget this constraint may reach, not the value it was
            // clamped to, so an actuator can raise a coefficient above the authored
            // magnitude (a "hard" damper mode) up to, but never past, this bound.
            boundedBeams.dampStabilityCeiling[i] =
                    limiter.maxDampingCeiling(boundedIds[i], dampingCeiling);
            DirectionalStabilityLimiter.CoefficientCeilings ceilings = limiter.ceilings(
                    boundedIds[i], stiffness, damping, dampingCeiling);
            boundedBeams.spring[i] = Math.min(boundedBeams.spring[i], ceilings.maxStiffness());
            boundedBeams.limitSpring[i] = Math.min(
                    boundedBeams.limitSpring[i], ceilings.maxStiffness());
            boundedBeams.damp[i] = Math.min(boundedBeams.damp[i], ceilings.maxDamping());
            boundedBeams.limitDamp[i] = Math.min(boundedBeams.limitDamp[i], ceilings.maxDamping());
            boundedBeams.limitDampRebound[i] = Math.min(
                    boundedBeams.limitDampRebound[i], ceilings.maxDamping());
            boundedBeams.dampFast[i] = Math.min(boundedBeams.dampFast[i], ceilings.maxDamping());
            boundedBeams.dampRebound[i] = Math.min(boundedBeams.dampRebound[i], ceilings.maxDamping());
            boundedBeams.dampReboundFast[i] = Math.min(
                    boundedBeams.dampReboundFast[i], ceilings.maxDamping());
        }
        for (int i = 0; i < lBeams.count; i++) {
            DirectionalStabilityLimiter.CoefficientCeilings ceilings = limiter.ceilings(
                    registration.lBeamIds()[i], lBeams.spring[i], lBeams.damp[i],
                    registration.lBeamDampingCeilings()[i]);
            lBeams.spring[i] = Math.min(lBeams.spring[i], ceilings.maxStiffness());
            lBeams.damp[i] = Math.min(lBeams.damp[i], ceilings.maxDamping());
        }
        for (int i = 0; i < anisotropicBeams.count; i++) {
            float dampingCeiling = axialDampingCeiling(nodes, anisotropicBeams, i, invDt, dt);
            float stiffness = Math.max(Utility.positive(anisotropicBeams.spring[i]),
                    Utility.positive(anisotropicBeams.springExpansion[i]));
            float damping = Math.max(Utility.positive(anisotropicBeams.damp[i]),
                    Utility.positive(anisotropicBeams.dampExpansion[i]));
            DirectionalStabilityLimiter.CoefficientCeilings ceilings = limiter.ceilings(
                    registration.anisotropicIds()[i], stiffness, damping, dampingCeiling);
            anisotropicBeams.spring[i] = Math.min(anisotropicBeams.spring[i], ceilings.maxStiffness());
            anisotropicBeams.springExpansion[i] = Math.min(
                    anisotropicBeams.springExpansion[i], ceilings.maxStiffness());
            anisotropicBeams.damp[i] = Math.min(anisotropicBeams.damp[i], ceilings.maxDamping());
            anisotropicBeams.dampExpansion[i] = Math.min(
                    anisotropicBeams.dampExpansion[i], ceilings.maxDamping());
        }
    }

    private static Registration register(SoftBodyVehicle vehicle, float invDt, float safetyFraction) {
        NodeContainer nodes = vehicle.nodes;
        BeamContainer normalBeams = vehicle.normalBeams;
        BeamContainer supportBeams = vehicle.supportBeams;
        BoundedBeamContainer boundedBeams = vehicle.boundedBeams;
        LBeamContainer lBeams = vehicle.lBeams;
        AnisotropicBeamContainer anisotropicBeams = vehicle.anisotropicBeams;

        DirectionalStabilityLimiter limiter =
                new DirectionalStabilityLimiter(nodes.count, nodes.mass, invDt, safetyFraction);
        float dt = 1.0f / invDt;

        int[] normalIds = addAxialConstraints(
                limiter, nodes, normalBeams, normalBeams.spring, normalBeams.damp, invDt);
        int[] supportIds = addAxialConstraints(
                limiter, nodes, supportBeams, supportBeams.spring, supportBeams.damp, invDt);

        int[] boundedIds = new int[boundedBeams.count];
        for (int i = 0; i < boundedBeams.count; i++) {
            // A bounded beam transitions from its ordinary coefficient to its
            // limit coefficient; the two springs are not active in parallel.
            float stiffness = Math.max(Utility.positive(boundedBeams.spring[i]),
                    Utility.positive(boundedBeams.limitSpring[i]));
            float damping = Utility.maxPositive(
                    boundedBeams.damp[i], boundedBeams.limitDamp[i],
                    boundedBeams.limitDampRebound[i], boundedBeams.dampFast[i],
                    boundedBeams.dampRebound[i], boundedBeams.dampReboundFast[i]);
            boundedIds[i] = addAxialConstraint(limiter, nodes, boundedBeams, i, stiffness,
                    stabilityDamping(nodes, boundedBeams, i, damping, invDt, dt));
        }

        int[] lBeamIds = new int[lBeams.count];
        float[] lBeamDampingCeilings = new float[lBeams.count];
        for (int i = 0; i < lBeams.count; i++) {
            lBeamIds[i] = addLBeamConstraint(limiter, nodes, lBeams, i, invDt, dt, lBeamDampingCeilings);
        }

        int[] anisotropicIds = new int[anisotropicBeams.count];
        for (int i = 0; i < anisotropicBeams.count; i++) {
            float stiffness = Math.max(Utility.positive(anisotropicBeams.spring[i]),
                    Utility.positive(anisotropicBeams.springExpansion[i]));
            float damping = Math.max(Utility.positive(anisotropicBeams.damp[i]),
                    Utility.positive(anisotropicBeams.dampExpansion[i]));
            anisotropicIds[i] = addAxialConstraint(limiter, nodes, anisotropicBeams, i, stiffness,
                    stabilityDamping(nodes, anisotropicBeams, i, damping, invDt, dt));
        }

        return new Registration(limiter, normalIds, supportIds, boundedIds,
                lBeamIds, lBeamDampingCeilings, anisotropicIds);
    }

    /**
     * Registers the damping the linear stability budget must see. A beam with an
     * authored {@code dampCutoffHz} only lets the attenuated high-frequency share
     * of its damping reach the fastest mode, so {@code damp * hfGain} is what can
     * actually destabilise the step; the safety budget itself is unchanged.
     */
    private static float stabilityDamping(NodeContainer nodes, BeamContainer beams, int i,
                                          float damping, float invDt, float dt) {
        return Math.min(damping * beams.cutoffHighFrequencyGain(i, dt),
                dampingBudget(nodes, beams, i, invDt));
    }

    private static int[] addAxialConstraints(DirectionalStabilityLimiter limiter, NodeContainer nodes,
                                             BeamContainer beams, float[] stiffness, float[] damping,
                                             float invDt) {
        float dt = 1.0f / invDt;
        int[] ids = new int[beams.count];
        for (int i = 0; i < beams.count; i++) {
            ids[i] = addAxialConstraint(limiter, nodes, beams, i, stiffness[i],
                    stabilityDamping(nodes, beams, i, damping[i], invDt, dt));
        }
        return ids;
    }

    private static int addAxialConstraint(DirectionalStabilityLimiter limiter, NodeContainer nodes,
                                          BeamContainer beams, int i, float stiffness, float damping) {
        int n1 = beams.node1[i];
        int n2 = beams.node2[i];
        double dx = nodes.posX[n2] - nodes.posX[n1];
        double dy = nodes.posY[n2] - nodes.posY[n1];
        double dz = nodes.posZ[n2] - nodes.posZ[n1];
        double length = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (length < KINDA_SMALL_NUMBER) {
            return limiter.addIsotropicTwoNode(n1, n2, stiffness, damping);
        }
        return limiter.addTwoNode(n1, n2, dx / length, dy / length, dz / length, stiffness, damping);
    }

    private static int addLBeamConstraint(DirectionalStabilityLimiter limiter, NodeContainer nodes,
                                          LBeamContainer lBeams, int i, float invDt, float dt,
                                          float[] dampingCeilings) {
        int n1 = lBeams.node1[i];
        int n2 = lBeams.node2[i];
        int n3 = lBeams.node3[i];

        double dx13 = nodes.posX[n1] - nodes.posX[n3];
        double dy13 = nodes.posY[n1] - nodes.posY[n3];
        double dz13 = nodes.posZ[n1] - nodes.posZ[n3];
        double dx23 = nodes.posX[n2] - nodes.posX[n3];
        double dy23 = nodes.posY[n2] - nodes.posY[n3];
        double dz23 = nodes.posZ[n2] - nodes.posZ[n3];
        double dx12 = nodes.posX[n2] - nodes.posX[n1];
        double dy12 = nodes.posY[n2] - nodes.posY[n1];
        double dz12 = nodes.posZ[n2] - nodes.posZ[n1];

        double l1 = Math.sqrt(dx13 * dx13 + dy13 * dy13 + dz13 * dz13);
        double l2 = Math.sqrt(dx23 * dx23 + dy23 * dy23 + dz23 * dz23);
        double dist = Math.sqrt(dx12 * dx12 + dy12 * dy12 + dz12 * dz12);
        double targetDistSq = l1 * l1 + l2 * l2 - 2.0 * l1 * l2 * lBeams.restCosTheta[i];
        if (l1 < KINDA_SMALL_NUMBER || l2 < KINDA_SMALL_NUMBER || dist < KINDA_SMALL_NUMBER
                || targetDistSq < KINDA_SMALL_NUMBER
                || nodes.mass[n1] <= KINDA_SMALL_NUMBER
                || nodes.mass[n2] <= KINDA_SMALL_NUMBER
                || nodes.mass[n3] <= KINDA_SMALL_NUMBER) {
            dampingCeilings[i] = 0.0f;
            return limiter.addThreeNode(n1, 0, 0, 0, n2, 0, 0, 0, n3, 0, 0, 0, 0, 0);
        }

        double targetDist = Math.sqrt(targetDistSq);
        double g1 = (l1 - l2 * lBeams.restCosTheta[i]) / targetDist;
        double g2 = (l2 - l1 * lBeams.restCosTheta[i]) / targetDist;
        double u13x = dx13 / l1, u13y = dy13 / l1, u13z = dz13 / l1;
        double u23x = dx23 / l2, u23y = dy23 / l2, u23z = dz23 / l2;
        double u12x = dx12 / dist, u12y = dy12 / dist, u12z = dz12 / dist;

        double g1x = u12x + g1 * u13x, g1y = u12y + g1 * u13y, g1z = u12z + g1 * u13z;
        double g2x = -u12x + g2 * u23x, g2y = -u12y + g2 * u23y, g2z = -u12z + g2 * u23z;
        double g3x = -g1 * u13x - g2 * u23x;
        double g3y = -g1 * u13y - g2 * u23y;
        double g3z = -g1 * u13z - g2 * u23z;
        double inverseGeneralizedMass = (g1x * g1x + g1y * g1y + g1z * g1z) / nodes.mass[n1]
                + (g2x * g2x + g2y * g2y + g2z * g2z) / nodes.mass[n2]
                + (g3x * g3x + g3y * g3y + g3z * g3z) / nodes.mass[n3];
        float budget = inverseGeneralizedMass > KINDA_SMALL_NUMBER
                ? (float) ((1.0 / inverseGeneralizedMass) * invDt * 0.95)
                : 0.0f;
        float hfGain = lBeams.cutoffHighFrequencyGain(i, dt);
        // The stored coefficient is the authored one; the ceiling it is allowed to
        // reach scales with 1 / hfGain because the filter attenuates it in practice.
        dampingCeilings[i] = budget / hfGain;

        return limiter.addThreeNode(
                n1, g1x, g1y, g1z,
                n2, g2x, g2y, g2z,
                n3, g3x, g3y, g3z,
                lBeams.spring[i], Math.min(lBeams.damp[i] * hfGain, budget));
    }

    private static void allocateAxialBeams(NodeContainer nodes, BeamContainer beams, int[] ids,
                                           DirectionalStabilityLimiter limiter, float invDt, float dt) {
        for (int i = 0; i < beams.count; i++) {
            DirectionalStabilityLimiter.CoefficientCeilings ceilings = limiter.ceilings(
                    ids[i], beams.spring[i], beams.damp[i], axialDampingCeiling(nodes, beams, i, invDt, dt));
            beams.spring[i] = Math.min(beams.spring[i], ceilings.maxStiffness());
            beams.damp[i] = Math.min(beams.damp[i], ceilings.maxDamping());
        }
    }

    /**
     * Unfiltered damping budget the semi-implicit Euler step tolerates for this
     * beam's reduced mass; independent of {@code dampCutoffHz}.
     *
     * <p>The factor stays below one on purpose. For a stiffness-free beam the
     * semi-implicit update is {@code v *= 1 - c dt / mu}, which cancels the
     * relative velocity within the sub-step exactly at {@code c dt / mu == 1} and
     * starts <em>reversing</em> it past that point. A continuous linear damper
     * decays as {@code v0 e^(-ct/mu)} and never crosses zero, so staying under one
     * is what keeps the discrete damper from manufacturing a sign flip the
     * physics cannot produce. It also leaves the hard stability edge
     * ({@code c dt / mu == 2}) a 2.1x margin.
     */
    private static float dampingBudget(NodeContainer nodes, BeamContainer beams, int i, float invDt) {
        float m1 = nodes.mass[beams.node1[i]];
        float m2 = nodes.mass[beams.node2[i]];
        if (m1 <= KINDA_SMALL_NUMBER || m2 <= KINDA_SMALL_NUMBER) return 0.0f;
        return Utility.reducedMass(m1, m2) * invDt * 1.95f;
    }

    /**
     * Ceiling for the <em>authored</em> damping coefficient. With a cutoff the
     * high-frequency share reaching the fastest mode is only {@code hfGain} of it,
     * so authored suspension damping may be that much larger before the same
     * stability budget is exhausted.
     */
    private static float axialDampingCeiling(NodeContainer nodes, BeamContainer beams, int i,
                                             float invDt, float dt) {
        return dampingBudget(nodes, beams, i, invDt) / beams.cutoffHighFrequencyGain(i, dt);
    }
}
