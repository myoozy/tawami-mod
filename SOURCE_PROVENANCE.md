# Source provenance

This source snapshot contains current Tawami Java, selected regression tests,
build files and short maintenance documents. Original project code is copyright
2026 M1AO under GPL-3.0-only unless identified otherwise. Fabric Example Mod template
portions retain CC0; dependencies and test-reference code retain their own terms
in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

A targeted follow-up replaced JBeamCameraParser's undocumented fallback profile
with a stated project selection from the public Camera page's hood example.
Explicit authored fields still win; this is not a native default claim. The old
prop pose and stock-style material inputs in PropObjectFrameTest,
GlowMapAliasExtractorTest and MaterialLibraryAliasLifecycleTest were replaced
with original analytic geometry and minimal schema fixtures. Their old inputs'
history has not been retroactively certified. The active project was renamed
Tawami on 2026-11-07; historical provenance and third-party notices are retained.

## Historical boundary

Earlier project versions adapted BeamNG.drive source under bCDDL 1.1. Those
adaptations remain attributable to BeamNG GmbH and the original contributors;
they are not relicensed by this snapshot. Replacement records identify the former
expression helpers, part merger, pressure-wheel parsing/construction, prop
transforms, damper behavior and powertrain device implementations as replaced.
The old implementations, detailed source-comparison reports and Git history are
not included. This is not a claim that development was historically clean-room.

## Current implementation inputs

- Vehicle lamps were implemented on main after reviewing the lighting proposal
  in PR #1. No commits or assets were imported from the proposal. Public format
  references, timing reference and project approximations are recorded in
  [Vehicle lamps](docs/LIGHTING.md). Regression inputs are synthetic.

- Expression functions and JBeam merging: public format documentation, original
  mathematical/ownership rules and self-authored black-box fixtures.
- Wheels, props and dampers: independently written project geometry/constraint
  contracts, original mathematics and selected final-output observations. Fresh
  self-authored parser/prop fixtures support current fallback/frame choices.
- Couplers: both formats feed the same Tawami latch solver. To keep closure
  behavior consistent across formats, we adopt the [documented node defaults](https://documentation.beamng.com/modding/vehicle/sections/nodes/couplers/)
  for omitted advanced fields too (autoCouplingLockRadius 0.025 m,
  autoCouplingSpeed 0.3 m/s). This is a present project choice. The original
  selection is unverified, as are native advanced controller defaults.
- Turbo shaft model: [the model notes](docs/MODELS.md#turbo) distinguish the
  torque-balance derivation from modeling choices and calibration against
  observed outputs. The observations do not uniquely determine the model.
- Physics and powertrain: original project designs and mathematical solvers.
  `ImplicitCouplingSolver` specifically uses Zhengyi Miao's MIT KinetiForgeVehicles
  `VehicleClutchComponent.cpp:GetTorqueSpringModel`; its method attribution remains
  in the Java file. Copyright Zhengyi Miao. It is not a BeamNG device adaptation.
  The recursive single-engine tree mapping (`CouplingLink`, `multiShaft`
  equal-share projection), the 6–12 channel symmetric Projected Gauss-Seidel
  box-QP extension in `JointCouplingSolver`, `CompilePolicy.DIAGNOSED_FALLBACK`
  (including shared-port coaxial coupling, unloaded dead-end pruning, and
  `hydrodynamicRetarder` / single-output pass-through downgrades), and the
  `JBeamRotatorsParser` non-colliding hub surrogate were authored independently
  from rotational mechanics, standard convex box-QP methods, and public JBeam
  format documentation (`documentation.beamng.com`) only; regression coverage is
  synthetic and makes no claim of upstream numerical equivalence.
- Flexbody locators: project records retain the September 2026 comparative
  consultation of Rigs of Rods GPLv3 FlexBody/locator code. The recorded review
  identified no copied or structurally ported RoR code; the current binding is
  described by public format roles and project distance/conditioning mathematics.
  This preserves the known contact, not a new proof of historical isolation.
- Minecraft integration: Yarn-mapped Minecraft 1.21 vehicle/entity/renderer source
  was consulted for damage-wobble behavior. The project implements its own
  soft-body lifecycle and repeated-hit policy. The known behavior reference is
  retained; this does not relicense Minecraft or include its implementation.
- Induction: public field roles, rotation/friction/similarity mathematics, explicit
  project approximations and black-box parameter interventions. Early upstream
  model discussions had source exposure. Adopted-rule review found concrete
  allowed grounds for the current choices and no specific source-derived rule
  requiring replacement; it did not prove isolation of every historical influence.
  Current field mappings do not claim to recover native implementation or SI units.
- BC7 reference vectors: generated using bcdec v0.97 by Sergii "iOrange" Kudlai;
  independent reference pixels and extracted tables are preserved with the
  generator and complete original MIT/Unlicense notices in its `bcdec.h`.

The DDS decoder records block-algorithm cross-checks against Microsoft DirectXTex
(MIT) and DXGI identifier checks against `io.github.ititus:dds` (MIT). These format
identifiers were also verified against Microsoft's public DXGI_FORMAT enumeration
on 2026-11-06. Full MIT notices for both references and the selected MIT option
for bcdec are retained in THIRD_PARTY_NOTICES.md, covering reference material
that may have been incorporated. Exact historical reference versions/contact
scope were not recorded; the present license check does not invent that history.
No DirectXTex or iTitus DDS library is declared as a runtime dependency.

## Public mathematical and interface references

- [JBeam documentation](https://documentation.beamng.com/modding/vehicle/intro_jbeam/)
- [Rotational dynamics](https://openstax.org/books/college-physics-2e/pages/10-3-dynamics-of-rotational-motion-rotational-inertia)
- [Rotational friction model descriptions](https://www.mathworks.com/help/simscape/ref/rotationalfriction.html)
- [Affinity laws and similarity limitations](https://www.ksb.com/en-global/centrifugal-pump-lexicon/article/affinity-laws-1115682)
- [Compressor thermodynamics](https://www.grc.nasa.gov/www/k-12/airplane/compth.html)
- [Ideal-gas state equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/equation-of-state/)

These references explain physical principles and public interfaces, not all
project mappings or original game defaults. Finite tests support limited domains.

## Test inputs and distribution

Earlier regression fixtures described their inputs as a stock adaptive damper
part, a trimmed part and stock mode tables. The current parser, assembly and
actuator tests use purpose-built examples. The earlier inputs can still be
present in development history and in previously built test artifacts.

The mod ships without vehicle packs, textures, meshes, BeamNG Lua or private
measurement archives. Some tests use format keys, asset identifiers and vehicle
names to exercise compatibility. Optional integration tests read separately
supplied local assets. Keep those files and generated diagnostics outside the
source distribution. The test-fixtures JAR is a development artifact.
