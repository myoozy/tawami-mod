# Client HUD and diagnostics

The text HUD follows the vehicle the local player is riding. It shows engine
RPM, gear, turbo pressure and supercharger pressure. Total physics step time
remains visible on foot; vehicle readouts hide when unmounted. F1 hides the entire
HUD. Pressure values retain the model's PSI proxy meaning;
they are not an additional manifold-pressure simulation.

`/tawami debug beams on` enables beam wireframes; `off` disables them. Debug
geometry uses published 200 Hz physics positions rather than live worker arrays.
Normal beams are green, permanently deformed beams yellow, and broken beams red
(kept visible to locate failures). Damage colors are captured at the joined tick
barrier; precompression and actuator motion alone do not count as deformation.

## Comparing normal beam hardening

Use `/tawami yieldcap` to see the setting for the next vehicle.
`/tawami yieldcap 2.5` caps the yield force of normal beams at 2.5 times
their initial yield force, preserving lower vehicle-defined limits. Values
start at 1 (no further hardening). Spring stiffness and initial yield stay
unchanged. Use `/tawami yieldcap default` to remove the extra cap.
The old `/tawami hardening` command accepts the same values.
Higher caps allow more hardening after yielding. They do not change the rate
of hardening. Damaged beams retain their elevated yield force between impacts.

Spawn a fresh vehicle after each change. Resetting or waking an existing
vehicle retains its original setting. Commands apply locally until client
exit. The optional Gradle flag `-PlimitNormalHardening` starts a session at 2.

## Configuration

Optional settings in `config/tawami.json` (restart the client after editing):

```json
{
  "diagnostics": {
    "physicsEventTrace": true,
    "physicsTraceKey": "key.keyboard.f8",
    "physicsDetailedTimings": false
  }
}
```

`physicsTraceKey` uses a Minecraft key translation name, for example
`key.keyboard.f9`. Missing, null, blank or invalid names fall back to F8.
It supplies the default for the registered Minecraft key binding; a binding
changed in Minecraft's Controls screen takes precedence. No config version or
migration is needed for these optional settings.

Ordinary play keeps total step timing and disables hot-loop stage clocks.
Slow-step log entries include client preparation, worker time including queueing,
barrier wait, and publication. Preparation occurs when a step is submitted.
Barrier wait and publication occur together when the next client tick collects
the result. The log also reports either client-side interval exceeding the
16.7 ms frame budget, even when total physics time stays within 50 ms. Frame
and physics budget messages have separate five-second rate limits.

`physicsDetailedTimings` enables stage clocks outside captures. Trace recording
automatically enables stage clocks for its duration, including collision refit
and local SAP breakdowns. The tick CSV column `renderSnapshot_ms` and JFR field
`renderSnapshotMillis` sum worker time spent copying and publishing snapshots
across all vehicles per tick. These durations overlap across workers and fall
within the terrain stage (timing_6). Do not add them to the stage total.
The initial snapshot is part of preparation.

Press the recording key again to save the capture in
`tawami-traces/`. Detailed timings belong in diagnostics/captures, not the HUD.

Manual F8 recordings also write four local diagnostic CSVs. Keep captures
private and outside version control. They contain vehicle geometry and identifiers.
Start shortly before impact and stop after the spike. Recording scans nodes
and axial beams three times per substep, so total timings include probe cost.
Idle play and automatic inter-vehicle traces skip these scans.

* `-impact` lists the fastest node relative to mass-weighted vehicle velocity,
  largest position correction since the preceding stage, and largest intact
  axial length divided by its measured length at the first sample. Start
  before deformation. The beams CSV retains the authored base ratio.
  Stages follow integration (after
  velocity limiting), soft contacts and terrain. Compare kinetic energy and
  normal-beam spring energy across stages. These exclude other potential
  energies and do not establish conservation. Each vehicle keeps 2,000
  substeps, freezing 500 substeps after the first relative speed over 180 m/s
  or length ratio over 2. Without a trigger the window keeps rolling.
* `-nodes` and `-beams` contain the first threshold crossing (if any), peak
  relative speed and peak intact stretch over the entire recording. Match
  vehicle, peak, sequence and stage. Node positions are vehicle-local. Beam
  indices are per family (normal, support, bounded and anisotropic). Broken
  rows show endpoint separation only. Support separation contributes to the
  geometric stretch peak even though supports cannot transmit tension.
  Spring and damping are base coefficients.
* `-vertices` estimates the deforming vertex farthest from its center node
  per mesh at each snapshot. It uses CPU reconstruction on physics positions,
  without render interpolation or GPU readback. Unbound meshes and rigid
  props produce no rows. Large offsets are candidates for inspection.

For intermittent overruns, start the development client with
`gradlew.bat --offline runClient -PphysicsSpikeRecording`. The client keeps a
rolling JFR recording (15 minutes, up to 128 MB) and saves it to
`build/physics-spike-recordings/` on normal exit. Close the client soon after
a spike. The `tawami.PhysicsStep` events cover preparation and worker completion
and include barrier wait, publication, stage times, and contact counts.
Compare the slow step and its neighbors with JVM pauses in that recording.

## Experimental soft-contact velocity limiter

Run `gradlew.bat --offline runClient -PcontactVelocityLimit` for one development
session, or pass `-Dtawami.contactVelocityLimit=true` to the game JVM. Omit the
flag to restore the default. Requires the ordinary buffered solver with delayed
contacts disabled. The limiter scales accumulated velocity impulses together
within each connected contact group, including vehicle-to-vehicle contacts.
It minimizes kinetic energy along the proposed change, retaining the existing
position correction and terrain response. This can change rebound, subsequent
penetration and contact counts. It does not bound spring energy or node speed.
