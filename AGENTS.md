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
license notices and SOURCE_PROVENANCE.md. Do not bundle third-party vehicle assets.

Use the checked-in Gradle wrapper, Java 21 and local validation. Unit tests must
not require private research archives. Asset-dependent checks are optional and
must use explicitly supplied local data. Never commit those assets or game caches.

Turbo defaults must work through existing compatible fields without per-vehicle
edits, profiles or manual calibration. Unknown original units remain unknown;
project approximations must be identified as such. Experiments need a bounded
question, fixed acceptance criteria and a recorded decision. Do not add states,
models or training merely to reduce an already acceptable residual.

For collision, internal-force or turbo performance work, read the matching topic
brief under ../tawami-research/docs/knowledge/ first: it records what was already
tried and rejected. Documentation only; main builds stay independent of that repo.
