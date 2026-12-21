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

For intermittent overruns, start the development client with
`gradlew.bat --offline runClient -PphysicsSpikeRecording`. The client keeps a
rolling JFR recording (15 minutes, up to 128 MB) and saves it to
`build/physics-spike-recordings/` on normal exit. Close the client soon after
a spike. The `tawami.PhysicsStep` events cover preparation and worker completion
and include barrier wait, publication, stage times, and contact counts.
Compare the slow step and its neighbors with JVM pauses in that recording.
