# Modules and portability

Tawami currently targets Minecraft 1.21 / Fabric / Java 21 / Yarn 1.21+build.9.
The repository root `tawami-mod` contains shared libraries and game targets.
Its name does not limit supported MC versions or future native implementations.

```text
libraries/                         independent ordinary-Java Gradle build
  simulation/                      numerical state, solvers, scheduling, snapshots
  vehicle-assets/                  asset scanning, JBeam assembly, materials, DDS, config
  vehicle-visuals/                 mesh import/binding and shared shader compilation
  regression/                     portable regression suite and reusable test rigs
minecraft/mc-1.21/fabric/           current game and loader integration
```

Dependencies are `vehicle-assets -> simulation` and
`vehicle-visuals -> vehicle-assets`; Fabric consumes all three. Shared libraries
explicitly declare ordinary dependencies rather than borrowing MC's classpath.
They do not apply Loom or resolve Minecraft. The visuals library uses pure Java
mesh readers and OpenGL. Fabric nests the MessagePack and Zstd codecs listed in
`libraries/shape-codecs.gradle`. `verifyBoundaries`
rejects Minecraft/Fabric dependencies in shared production sources. Shared packages
use `me.mzy.tawami.simulation.*`, `me.mzy.tawami.assets.*` and
`me.mzy.tawami.visuals.*`; Fabric integration uses `me.mzy.tawami.minecraft.*`.

```powershell
.\gradlew.bat --offline build
.\gradlew.bat --offline runClient
.\gradlew.bat -p libraries --offline build
.\gradlew.bat -p libraries --offline :simulation:build
```

The last two configure only ordinary Java projects. Offline mode requires
cached dependencies; first resolution may need online mode. The target is
`:minecraft:mc-1.21:fabric`. Its distributable is
`minecraft/mc-1.21/fabric/build/libs/tawami-fabric-mc1.21-<version>.jar`.
The three production libraries are nested in it; test fixtures are never
runtime dependencies. Client runs still use root `run/`.

Portable regressions live in `libraries/regression/src/testFixtures/java` and
run once through `:regression:test`. Existing package-local rigs are also used
by loader integration tests and research, without source copies. Game-dependent
tests stay in Fabric. Local asset checks remain opt-in; `propAcceptance` enables
the additional OpenGL prop checks. Ordinary tests do not launch Minecraft.

When adding another loader on the same MC version, extract genuinely shared
game logic into `minecraft/mc-1.21/common`; keep entrypoints, registration,
networking and loader events in platform targets. Another MC version gets its
own target consuming the same libraries. Do not copy physics or asset code.
Shared game sources need one mapping namespace. Toolchain conflicts can justify
separate target builds in the same repository. Do not pre-create unsupported
targets or require Architectury before a concrete need exists.

## Host and worker ownership

`ClientVehicleManager` owns entity bindings and retained vehicle lifetimes.
`SoftBodyVehicle` holds numerical origins/state and no game entity/world.
`PhysicsWorld` calls injected `PhysicsStepHost` only at caller-thread
prepare/publish barriers. `MinecraftPhysicsHost` captures origins and collision
shapes through `MinecraftVoxelSampler`, then updates entities and sends payloads
after simulation. The default host supports headless use.

`AsyncPhysicsScheduler` keeps one step in flight. Worker physics runs at 2000 Hz
against captured terrain/input; it cannot consult a live world. Primitive-array
storage, numerical defaults and thread ordering are preserved. No host callbacks
are introduced in the numerical substep loop. Spawn/reset rotations retaining
Minecraft vector conventions live in the game adapter.

`PhysicsRenderTimeline` publishes completed snapshots; rendering must not read
mutable simulation arrays. `FlexbodyGpuStore` owns OpenGL pipelines separately
from flexbody data; the manager releases them during vehicle destruction.
`SlotTransform` is shared data independent of the JBeam assembler. Props remain
render frames rather than additional physics nodes.

JBeam assembly and `PowertrainVehicleAssembler` parse and resolve dictionaries
before passing numeric specs/admissions to `PowertrainSystem`. Model equations,
defaults, step sizes and solver policies are unchanged; see [MODELS](MODELS.md).

## Identity and migration

Replace the previous mod JAR rather than installing both identities together;
metadata declares the retired mod incompatible with the new one.
Active mod ID, packages, resources and payloads use `tawami`; entrypoints are
`Tawami`, `TawamiClient` and `TawamiDataGenerator`. `config/tawami.json` wins if
present. Otherwise a valid `beamcraft.json` is migrated while preserving the old
file, user paths and unknown fields. Malformed legacy data is preserved and new
defaults are created. The old asset root is also discoverable when the new
default is enabled. External assets are never moved.

The retired entity ID is a save compatibility alias. Loaded instances use the
canonical entity type when subsequently saved. Old saves, passengers and
re-tracking still need in-game verification. Both sides of multiplayer must use
the new release because packet namespaces change.

Eight retired project-specific vehicle fields and overlay modifiers normalize
to `tawami*`; canonical spellings win in the same dictionary. Legacy expression
paths remain readable. Developer JVM/environment flags now use `tawami.*` /
`TAWAMI_*`; update external diagnostic invocations. Custom Minecraft trace-key
bindings may need reassignment after the translation-key namespace change.

Historical provenance and legal records retain their names and bytes. The new
project license remains undecided; existing declarations/third-party notices
are preserved. Do not consult retired adaptations or BeamNG implementation source.

Research remains an explicit sibling repository; frozen evidence and ignored
archives are unchanged. See [RESEARCH](RESEARCH.md).
