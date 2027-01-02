# Unreleased source notes

See the [source overview and versioned records](../../SOURCE_PROVENANCE.md).

## Part assembly and powertrain deduplication

- **Path-qualified `.pc` slot keys & duplicate mounts.** Informed by public
  format-2 vehicle configuration layouts and a third-party vehicle configuration
  compatibility observation; the maintainer reports that the mod's Lua was not
  supplied for the fix. Path lookup precedence, deduplication of untransformed
  part data while traversing each mount's child selections, and identical-device
  deduplication across mounts of the same source part are Tawami designs.
  Synthetic tests cover separate child selections and one shared physical mount.

- **Unconnected off-port branches on single-output ideal connectors.** Informed
  by public JBeam `outputPortOverride` single-output connector conventions and
  JBeam-only inspection of an FWD vehicle configuration that leaves an unused
  rear driveline mounted on port 1 of a port-2 transfer-case shaft (no BeamNG
  or mod Lua was read). Pruning error-free off-port subtrees under
  `CompilePolicy.DIAGNOSED_FALLBACK` when the active output port has a
  wheel-bearing branch (while keeping `CompilePolicy.STRICT` and miswired
  connectors strict) is a Tawami design covered by synthetic
  `PowertrainFallbackTest` cases.

## COLLADA mesh naming

- **Exact-name precedence over cleaned suffixes.** Informed by black-box
  observations of COLLADA scenes containing both exact and `.NNN`-suffixed
  sibling nodes; `PureJavaColladaLoader` retains exact-named geometry over
  later suffixed aliases while keeping raw names addressable.

## Uniform emissive materials

- **Textureless `emissive` / `emissiveFactor` fallback.** Informed by public
  [Materials 1.5](https://documentation.beamng.com/modding/materials/materials_1.5/)
  property names and black-box observations of lamp glow materials authored
  without `emissiveMap`; requiring an explicit positive `emissiveFactor`
  (ignoring bare legacy `emissive: true` flags on trim/textured materials),
  HDR peak normalization and the textureless additive renderer path are Tawami
  designs. Synthetic tests cover the material plan and tint, while in-game
  rendering remains unverified by those tests.

## Spotlight local frame alignment

- **Local `baseRotation` prop-frame alignment.** Aligned `VehicleLightClusterer`
  with existing `PropRuntime` local object-to-prop axis mapping so oblique and
  mirrored housing triangles aim consistently, and stabilized mirrored up-axis
  orientation against the vehicle up vector. Covered by synthetic clustering tests.

## Lamp customValues expressions and engineRunning alias

- **Logical/comparison `customValues` expressions and `engineRunning` alias.**
  Informed by public
  [electrics](https://documentation.beamng.com/modding/vehicle/vehicle_system/electrics/)
  conventions and JBeam/materials-only inspection of a third-party vehicle mod
  (no BeamNG or mod Lua was read). Extending `GlowMapCompiler` and
  `LampCircuit.Expr` with side-effect-free Lua-truthy `and`/`or`/`not`,
  comparisons (`==`, `~=`, `<`, `<=`, `>`, `>=`), `true`/`false`/`nil` literals,
  and aliasing `engineRunning` to `RUNNING` is a Tawami design that keeps
  per-step evaluation allocation-free without executing vehicle scripts.
  Covered by synthetic `LampCircuitTest` cases.

## Lamp-to-electrics hydro and prop bridge

- **Bridging `LampCircuit` signals to subscribed hydros and render props.**
  Informed by public JBeam `hydros` / `props` electrics naming and JBeam-only
  inspection of pop-up headlight `hydros` (`inputSource: "lowhighbeam"`).
  Syncing only subscribed hydro/torsionHydro lamp signals into `ElectricBus`
  before each step snapshot (excluding powertrain-owned `brake`) and resolving
  lamp signals directly in `PropRuntime` is a Tawami design that avoids bus
  bloat and per-step allocations. Covered by synthetic `LampCircuitTest` cases.
