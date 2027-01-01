# Repository instructions

For upstream contributions, read CONTRIBUTING.md first. Keep each branch
focused on the agreed change. Flag unrelated findings separately. Leave
version and release files to the maintainer unless explicitly requested.
Report checks actually run and any gaps for the contributor to verify.

Read ARCHITECTURE.md before code/default changes. For powertrain changes, also
read docs/MODELS.md. Keep documentation brief and tied to actual behavior.

Do not consult BeamNG implementation source, retired adaptations, or source-derived
device implementations. Use original design, mathematics, public documentation,
compatible user data and black-box observations. Preserve applicable copyright,
license notices and SOURCE_PROVENANCE.md.

When a source, attribution or provenance uncertainty changes, update the
relevant entry in docs/provenance/unreleased.md in 1–3 sentences. Cite actual
inputs and gaps. Ordinary tuning, fixes and refactors need no provenance edit.
Keep behavior in topic docs and license notices in THIRD_PARTY_NOTICES.md.
Use one file per release, with feature headings inside. At release, move
only shipped notes to the version file and update the SOURCE_PROVENANCE.md index.

Use the checked-in Gradle wrapper, Java 21 and local validation.

Never copy BeamNG or third-party assets into either repository, even in part.
This includes snippets in code, fixtures, docs, logs and outputs, including
node coordinates, beam settings, torque curves, gear ratios and material JSON.
Keep unit and regression fixtures self-contained and entirely synthetic.
Invent vehicle, part, node, material and mesh names. Before committing tests,
check for real data, original filenames, identifiers and local paths.

Keep new real-asset checks in tawami-research, even if opt-in. Only the test
logic belongs there. Read explicitly supplied originals in place, read-only,
including archive entries. Never stage copies, extracted files or game caches.

Turbo defaults must work through existing compatible fields without per-vehicle
edits, profiles or manual calibration. Unknown original units remain unknown;
project approximations must be identified as such. Experiments need a bounded
question, fixed acceptance criteria and a recorded decision. Do not add states,
models or training merely to reduce an already acceptable residual.

For collision, internal-force or turbo performance work, read the matching topic
brief under ../tawami-research/docs/knowledge/ first: it records what was already
tried and rejected. Documentation only; main builds stay independent of that repo.

Run optional read-only checks with `gradlew.bat -p config/quality qualityReport`
on Java 21. See `build/reports/quality/summary.txt` and the adjacent reports.
After dependencies are cached, add `--offline`. Production and test sources
are scanned separately. CPD ignores identifier names (100-token minimum).
Review matches and PMD warnings in context before refactoring. Compare reports
before and after a change if you need to isolate new findings.
Use `spotlessCheck` in the same build for strict formatting checks.
`spotlessApply` rewrites production and test sources across the repository.
Keep bulk formatting separate from functional changes.
