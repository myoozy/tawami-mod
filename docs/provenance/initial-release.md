# Source provenance — initial public snapshot

This record summarizes the existing provenance statements. It preserves their
reported scope and uncertainties. It does not certify the full development
history. See [the provenance overview](../../SOURCE_PROVENANCE.md) and
[third-party notices](../../THIRD_PARTY_NOTICES.md).

## Historical boundary

Earlier project versions adapted BeamNG.drive source under bCDDL 1.1. Those
adaptations remain attributable to BeamNG GmbH and the original contributors
and are not relicensed by this snapshot. Replacement records identify expression
helpers, part merging, pressure-wheel parsing and construction, prop transforms,
damper behavior and powertrain devices as replaced. The earlier implementations
and detailed comparisons are outside this source snapshot. Historical isolation
has not been established.

The project was renamed Tawami on 2026-11-07. The targeted camera follow-up
replaced an undocumented fallback with a project choice based on the public
Camera documentation's hood example. Authored fields take precedence. This is
not a claim about native defaults. Earlier prop and material test inputs were
replaced with analytic geometry and minimal schema fixtures. Their earlier
history has not been retroactively certified.

## Reported implementation inputs

- Vehicle lamps followed review of the lighting proposal in PR #1. The existing
  record says no commits or assets were imported from it. See
  [Vehicle lamps](../LIGHTING.md) for public format references and approximations.
- Expression functions and JBeam merging are described in terms of public
  format documentation, project mathematical and ownership rules, and
  self-authored black-box fixtures.
- Wheels, props and dampers use project geometry and constraint contracts,
  mathematics and selected final-output observations, according to the
  existing record. Parser and prop fixtures cover current fallback choices.
- Both coupler formats feed the same latch solver. Omitted advanced fields
  adopt the [documented node defaults](https://documentation.beamng.com/modding/vehicle/sections/nodes/couplers/)
  as a current project choice. The original selection and native advanced
  controller defaults remain unverified.
- The [model notes](../MODELS.md#turbo) distinguish torque-balance principles
  from modeling choices and calibration against observed outputs. Observations
  do not uniquely determine the turbo model. Earlier induction discussions had
  source exposure. The existing review identified allowed grounds for current
  choices without establishing isolation from all historical influences.
- The existing record describes physics and powertrain as project designs and
  mathematical solvers. It also records use of Zhengyi Miao's MIT
  KinetiForgeVehicles torque-spring method in `ImplicitCouplingSolver`.
  Preserve the method attribution and copyright notice.
- The existing record retains comparative consultation of Rigs of Rods GPLv3
  flexbody locator code. Its review reported no copied or structurally ported
  code. This does not establish historical isolation. The current binding is
  described by public format roles and project distance and conditioning
  mathematics.
- Minecraft integration records consultation of Yarn-mapped Minecraft 1.21
  vehicle, entity and renderer source for damage-wobble behavior. Tawami
  describes its own soft-body lifecycle and repeated-hit policy. The reference
  does not relicense Minecraft or include its implementation.

## Formats and third-party material

BC7 reference pixels and extracted tables were generated using bcdec v0.97 by
Sergii “iOrange” Kudlai. The reference tool and its notices retain their
MIT/Unlicense terms. The DDS decoder records checks against Microsoft
DirectXTex and iTitus DDS under MIT, and public Microsoft format identifiers.
Exact historical reference versions and contact scope were not recorded.
The current license review does not resolve that history. Neither reference
library is a declared runtime dependency. See the
[notices](../../THIRD_PARTY_NOTICES.md) for attribution and license texts.

The project ships without vehicle packs, textures, meshes, BeamNG Lua or private
measurement archives. Tests may use format keys, identifiers and vehicle names.
Optional integration tests read separately supplied local assets. The
test-fixtures JAR is a development artifact. Earlier regression inputs described
as stock damper parts and mode tables were replaced with purpose-built examples.
Earlier inputs may remain in development history or previously built artifacts.

## Public references

- [JBeam documentation](https://documentation.beamng.com/modding/vehicle/intro_jbeam/)
- [Rotational dynamics](https://openstax.org/books/college-physics-2e/pages/10-3-dynamics-of-rotational-motion-rotational-inertia)
- [Rotational friction](https://www.mathworks.com/help/simscape/ref/rotationalfriction.html)
- [Affinity laws and similarity limitations](https://www.ksb.com/en-global/centrifugal-pump-lexicon/article/affinity-laws-1115682)
- [Compressor thermodynamics](https://www.grc.nasa.gov/www/k-12/airplane/compth.html)
- [Ideal-gas state equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/equation-of-state/)

These references explain principles and interfaces. They do not establish every
project mapping or native default.
