# Source provenance — Vehicle decal lighting (`exp/low-beam-decal`)

This note records the inputs and approximations for the experimental decal
vehicle-lighting implementation on branch `exp/low-beam-decal` (commits
`bead426`..`fdc4fd0`).

## Compatibility rules and inputs

- **JBeam `SPOTLIGHT` and `POINTLIGHT` props (`221acf7`, `f449021`, `322dc96`).**
  Parsing of `props` entries (`func`, `deformGroup`, `idRef`/`idX`/`idY`,
  `baseTranslation`/`baseTranslationGlobal`, `baseRotation`/`baseRotationGlobal`,
  `lightColor`, `lightRange`, `lightBrightness`, `lightInnerAngle`,
  `lightOuterAngle`, `lightCastShadows`) and bare `"$var"` slot string
  substitutions follows the public
  [Props documentation](https://documentation.beamng.com/modding/vehicle/sections/props/),
  existing `PropRuntime` transform conventions in this repository, and black-box
  in-game observations (such as the local `+Y` spotlight emission axis and
  local `baseTranslation` scaling along `idX - idRef` / `idY - idRef`).
- **Lamp signal aliases (`322dc96`).**
  Additional channel aliases in `LampCircuit` (`fog_lights`,
  `highbeam_wigwag_l`/`r`, `reverselight`/`reverselights`, `brakelight`,
  `taillight`/`taillights`) follow public JBeam electrics naming conventions and
  black-box compatibility checks.

## Original design and project approximations

- The projected decal renderer, `WorldRenderEvents.AFTER_ENTITIES` decoupling,
  `ChunkSection` receiving-surface cache, `RenderLayer.getEyes` additive
  fullbright path, 32x16 projection-space occlusion buffer with 3x3 quadratic
  B-spline PCF and 2-level adaptive boundary subdivision, co-directional lamp
  clustering, and per-row ground-parallax stacked cookie synthesis are original
  Tawami designs built with standard graphics mathematics.
- Range mapping (`rawRange * 0.45`, clamped to `[2.5, 28.0]` blocks), optical
  role classification, synthetic beam profiles, and shadow-casting thresholds
  are project approximations tuned for Minecraft's 1-block world scale and
  `< 0.1 ms` per-vehicle CPU budget.
- Synthetic unit tests (`VehicleLightClustererTest`, `LowBeamFrameTest`,
  `LowBeamDecalTest`) verify clustering, deformation shutoff, cookie borders,
  occlusion, and CPU budget; they do not establish exact visual or runtime
  equivalence with upstream vehicle lighting.
