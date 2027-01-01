# Inter-vehicle edge contacts

Question: can interior edge pairs close a gap in point-face coverage at tolerable cost?
Experimental branch only. Keep the prototype for comparison. Do not promote it yet given
the dense-panel cost, initial overlap spike and missed fast crossings.

The existing meshlet partition, predicted node bounds, SAP keys and prefix search feed
a separate X sweep over meshlets. Each live surface edge has one owner per rebuild.
An independent 16,384-pair limit truncates excess pairs per collision manager.
After the buffered point solve, a serial frictionless projection updates the four endpoints.
It handles nonparallel interior closest points inside 25 mm and uses previous positions
to choose the side. No edge CCD, edge self-collision, structural beam or terrain changes.
The experimental branch enables it unless the JVM gets `-Dtawami.disableEdgeContacts=true`.

## Reproduction

Run `gradlew.bat -p libraries --offline :regression:edgeBench` with and without
`-PdisableEdges=true`. Add `-PedgeMode=audit` for the separate crossing checks.
The Java 21.0.10 run used four visible processors, Windows Balanced, no game in the rig.
Power source, GHelper and background load were unverified. These are exploratory timings.

## Crossing checks

Two synthetic leading edges at 10 through 170 degrees in 5 degree increments.
Count a failure if the signed midpoint gap becomes negative after solving.
Ten initial phases per angle, ten 0.5 ms steps, one predictive rebuild, free Z motion.
No vehicle stiffness, gravity, rendering or Minecraft terrain.

| Relative m/s | Off | On |
|---|---:|---:|
| 20 | 330/330 | 0/330 |
| 60 | 330/330 | 0/330 |
| 120 | 330/330 | 66/330 |

Starting one step already 2, 6 or 18 mm across corrected all 33 angles at each depth
versus none with edges off. At 35 mm both missed all 33. These deliberately target an
edge-only blind spot and cannot estimate the fraction of all vehicle penetrations prevented.

## Collision workload

Three paired JVMs per setting in AB, BA, AB order. Each scenario warms 120 windows
then measures 300. Values are medians of process quantiles, milliseconds per 100
substeps including position replay, ten refits and candidate builds, and contact solves.
The first window per scenario includes setup effects such as JIT and lazy index creation.
Each cell lists off / on. All sampled final candidate lists had zero edge drops.

| Synthetic pair | First | p50 | p95 | p99 |
|---|---:|---:|---:|---:|
| 36 fins each, separated | 8.194 / 8.273 | 0.320 / 0.291 | 0.573 / 0.399 | 0.865 / 0.636 |
| 40 mm gap | 1.246 / 5.236 | 0.144 / 0.371 | 0.265 / 0.546 | 0.345 / 0.583 |
| 12 mm gap | 1.905 / 9.021 | 0.395 / 1.134 | 0.603 / 1.565 | 0.705 / 1.784 |
| Offset panels, 128 triangles each | 12.027 / 28.317 | 1.795 / 3.212 | 2.460 / 3.864 | 2.782 / 4.168 |

The separated result is too small to infer a speedup. At 12 mm, 36 of 324 edge
candidates responded on the last step. Panels had 256 point candidates and 833 edge
candidates with only two edge responses. Profile redundant panel candidates before
expanding coverage. The off control skips edge generation and projection work in the
same build. No proxy-point comparison or full-car throughput claim.
