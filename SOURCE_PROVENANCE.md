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

## Records by version

- [Unreleased](docs/provenance/unreleased.md)
- [v0.5.1](docs/provenance/0.5.1.md) — pneumatic beams and torsionbar conventions
- [v0.4.3](docs/provenance/0.4.3.md) — slot path deduplication, powertrain off-port pruning, COLLADA exact naming, textureless emissives, lamp expressions and hydro/prop bridge
- [v0.4.2](docs/provenance/0.4.2.md) — development snapshot with decal lighting and derived lamp signals
- [v0.4.1](docs/provenance/0.4.1.md) — dashboard, occupant camera and review through `f858130`
- [v0.4.0](docs/provenance/0.4.0.md) — powertrain, paint, slide nodes and component extraction
- [v0.3.1](docs/provenance/0.3.1.md) — static review from v0.1.0 through v0.3.1
- [v0.3.0](docs/provenance/0.3.0.md) — vehicle lamps and local asset tests
- [v0.2.0](docs/provenance/0.2.0.md) — paint attribution and spawner icons
- [v0.1.3](docs/provenance/0.1.3.md) — coupler defaults, COLLADA loaders and native packaging
- [v0.1.0](docs/provenance/0.1.0.md) — historical background and initial references

Tagged feature notes follow the first tag containing the change. Static
reviews retain their original scope, which can span several versions. For
packaged builds, see the matching revision of the
[source repository](https://github.com/myoozy/tawami-mod).
