# Unreleased source notes

See the [source overview and versioned records](../../SOURCE_PROVENANCE.md).

## Pneumatic `|PRESSURED` beams

- **`|PRESSURED` beam parsing and gas-spring solver.** Informed by JBeam-only
  inspection of vehicle airbag, air-bumpstop, and pneumatic actuator
  configurations (no BeamNG or mod Lua was read), identifying the `|PRESSURED`
  beam type and its `pressurePSI`, `surface`, `volumeCoef`, `pressureLimitPSI`,
  and `lengthOffset` fields. The parser defaults (`pressurePSI = 0`,
  `surface = 0`, `volumeCoef = 1`, `pressureLimitPSI = Float.MAX_VALUE`,
  `lengthOffset = 0`), the isothermal Boyle's-law pressure model with effective
  volume proportional to `length + lengthOffset + volumeCoef * restLength` and
  a `0.05 * v0` floor, the linearized static stiffness estimate for
  `VehicleStabilityAllocator`, and `PressuredBeamContainer` are Tawami designs.
  Covered by synthetic `PressuredBeamTest` cases.

## Torsionbar dihedral convention and friction-damper yield

- **Dihedral-angle sign, `torsionHydros` alignment, and constant-torque yield.**
  Informed by JBeam-only geometry inspection of torsion-spring, steering-stop,
  steering-box `torsionHydros`, and friction-damper configurations together
  with in-game black-box observations (no BeamNG or mod Lua was read). Defining
  Tawami's dihedral angle so a positive right-hand rotation of `n1` around
  `n2 -> n3` increases the angle (matching `precompressionAngle` and one-sided
  `spring`/`spring2`), applying `-actuationAngle` for `torsionHydros` with a
  matching `PropRuntime.torsionAngle` sign, and using ideal-plastic yield at
  constant `deform` torque without work-hardening are Tawami designs. Covered
  by synthetic `TorsionBarStabilityTest` and `JBeamTorsionHydroTest` cases.
