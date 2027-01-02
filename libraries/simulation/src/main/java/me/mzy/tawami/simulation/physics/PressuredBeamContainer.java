package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.simulation.util.Utility;

/**
 * Pneumatic {@code |PRESSURED} beams (airbags, pneumatic actuators, air bumpstops).
 * Stores gas pressure parameters alongside standard axial beam properties.
 */
public class PressuredBeamContainer extends BeamContainer {
    public static final float PSI_TO_PA = 6894.7573f;
    public static final float ATM_PA = 101325.0f;

    public float[] pressurePsi;
    public float[] surface;
    public float[] volumeCoef;
    public float[] pressureLimitPsi;
    public float[] lengthOffset;

    public PressuredBeamContainer() {
        super(false);
        pressurePsi = new float[INIT_BEAM_CAP];
        surface = new float[INIT_BEAM_CAP];
        volumeCoef = new float[INIT_BEAM_CAP];
        pressureLimitPsi = new float[INIT_BEAM_CAP];
        lengthOffset = new float[INIT_BEAM_CAP];
    }

    @Override
    protected void resize(int newSize) {
        super.resize(newSize);
        pressurePsi = Utility.expand(pressurePsi, newSize);
        surface = Utility.expand(surface, newSize);
        volumeCoef = Utility.expand(volumeCoef, newSize);
        pressureLimitPsi = Utility.expand(pressureLimitPsi, newSize);
        lengthOffset = Utility.expand(lengthOffset, newSize);
    }

    public int addBeam(PhysicsSpecs.BeamSpec spec, int node1Idx, int node2Idx, float nodeDist) {
        int idx = addBeamInternal(spec, node1Idx, node2Idx, nodeDist);
        pressurePsi[idx] = spec.pressurePsi();
        surface[idx] = Math.max(0.0f, spec.surface());
        volumeCoef[idx] = Math.max(0.0f, spec.volumeCoef());
        pressureLimitPsi[idx] = spec.pressureLimitPsi();
        lengthOffset[idx] = Math.max(0.0f, spec.lengthOffset());
        return idx;
    }

    /** Linearized pneumatic stiffness {@code -dF/dL} at rest length for stability budgeting. */
    public float effectivePneumaticStiffness(int i) {
        float area = surface[i];
        if (area <= SoftBodyVehicle.KINDA_SMALL_NUMBER) return 0.0f;
        float restL = restLength[i];
        float v0 = Math.max(1.0e-4f, restL + lengthOffset[i] + volumeCoef[i] * restL);
        float pAbs0 = Math.max(0.0f, pressurePsi[i] * PSI_TO_PA + ATM_PA);
        return (pAbs0 * area) / v0;
    }
}
