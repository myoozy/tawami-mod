# Source provenance

Tawami project code is copyright 2026 M1AO under GPL-3.0-only unless identified
otherwise. Fabric Example Mod template portions retain CC0. Dependencies,
reference code and reused material retain their own terms. See
[third-party notices](THIRD_PARTY_NOTICES.md).

## Historical boundary

Earlier project versions adapted BeamNG.drive source under bCDDL 1.1. Those
adaptations remain attributable to BeamNG GmbH and the original contributors
and are not relicensed by this snapshot. Replacement records cover expression
helpers, part merging, pressure-wheel parsing and construction, prop transforms,
damper behavior and powertrain devices. Earlier implementations and detailed
comparisons are outside this source snapshot. Historical isolation has not been
established.

## Current records

Occupant camera slot transforms follow the public
[Slots documentation](https://documentation.beamng.com/modding/vehicle/sections/slots/)
and [Occupant Slots documentation](https://documentation.beamng.com/modding/vehicle/sections/occupantslots/).
The numbered operations are interpreted as intrinsic frames, with matching
child operations replacing parent operations. Synthetic tests cover replacement
and operation ordering. Read-only local vehicle assembly was used to compare
the resulting eye positions across standard and competition configurations.
This checks rest-pose placement only and does not establish exact runtime
equivalence with the original camera system.

Derived lamp signals (`electrics.customValues`, including under
`components.electrics`) follow the public
[Electrics documentation](https://documentation.beamng.com/modding/vehicle/vehicle_system/electrics/)
and [Glow Maps documentation](https://documentation.beamng.com/modding/vehicle/sections/glowmaps/).
`GlowMapCompiler` and `LampCircuit` independently implement a restricted,
side-effect-free arithmetic expression subset (`+`, `-`, `*`, `/`, parentheses,
and `min`/`max`/`abs`/`clamp`) over `electrics.<name>` references; unsupported
syntax falls back to `electricsDefault` without executing vehicle scripts, and
`smoothers` are not executed. Because Tawami has no battery or voltage-sag
model, `electricalLoadCoef` is approximated as `1.0`. Synthetic unit tests in
`LampCircuitTest` verify expression evaluation, fallback behavior, and glow-map
switching; this does not establish exact runtime equivalence with upstream
electrics or smoothers.

Vehicle decal lighting (`VehicleLightContainer`, `VehicleLightClusterer`,
`LowBeamDecal`) parses JBeam `SPOTLIGHT` and `POINTLIGHT` entries in `props`
and bare `"$var"` slot string variables following the public
[Props documentation](https://documentation.beamng.com/modding/vehicle/sections/props/),
existing `PropRuntime` conventions in this repository, and black-box in-game
observations (local `+Y` spotlight emission axis and `baseTranslation` scaling).
The projected decal pipeline, surface cache, 32x16 B-spline occlusion, lamp
clustering, unified range mapping, and synthetic stacked cookie profiles are
original project designs and approximations. Synthetic tests in
`VehicleLightClustererTest`, `LowBeamFrameTest`, and `LowBeamDecalTest` verify
clustering, deformation shutoff, occlusion, and CPU budget; this does not
establish exact runtime or visual equivalence with upstream lighting.

The project records public format documentation, mathematical models,
project choices and selected black-box observations as inputs. Reported inputs
do not establish the origin of every historical decision. Model assumptions and
limits are described in [Model contracts](docs/MODELS.md).

- `ImplicitCouplingSolver` uses Zhengyi Miao's MIT KinetiForgeVehicles
  torque-spring method. Its method attribution and copyright notice are retained.
- The provenance record notes comparative consultation of Rigs of Rods GPLv3
  flexbody code and consultation of Yarn-mapped Minecraft 1.21 source for
  damage-wobble behavior. These references do not relicense those projects.
- Earlier induction discussions had source exposure. Current modeling choices
  have documented grounds, with historical influence still uncertain.
- BC7 reference material retains bcdec's MIT/Unlicense notices. DDS checks
  against DirectXTex and iTitus DDS are recorded with their MIT notices.
  Historical reference scope remains incompletely documented.

The mod ships without vehicle packs, textures, meshes, BeamNG Lua or private
measurement archives. Optional tests can read separately supplied local assets.
Test fixtures may include format identifiers and vehicle names. Earlier inputs
may remain in development history or previously built artifacts.

## Detailed records

- [Initial provenance and public references](docs/provenance/initial-release.md)
- [0.1.0 through 0.3.1, including merged contributions](docs/provenance/0.1.0-to-0.3.1.md)
- [0.4.0 development snapshot review](docs/provenance/0.4.0.md)
- [Vehicle decal lighting (`exp/low-beam-decal`)](docs/provenance/low-beam-decal.md)

These links refer to the source tree. The detailed records are also available
in the [public source repository](https://github.com/myoozy/tawami-mod/tree/dev/miao/docs/provenance).
The review describes a development snapshot. Additional author reports and Git
checks are recorded there. Some design inputs and assumptions remain open.
