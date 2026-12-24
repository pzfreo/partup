# UpPart development

Read [CLEAN_ROOM.md](CLEAN_ROOM.md) and [HANDOVER.md](HANDOVER.md) before technical work. Use PROVENANCE.md, docs/language-audit.md, docs/place.md and the independent conformance evidence notes.

Public Partdown files and the matching STEP files published with them may inform compiler and conformance work. Record links, commit, access date and licence under the [public evidence policy](CLEAN_ROOM.md#public-evidence). Private test results and output from any compiler we run ourselves are excluded as language evidence.

[Private feedback procedure](CLEAN_ROOM.md#what-may-cross-back) — For topics originating in private testing, accept only independently justified conformance reports. Verify the evidence and reproduce the defect before changing code.

Never load partdown-compatibility, private comparison reports, validation prompts or associated scratch files. If this conversation or workspace exposes such data, stop affected implementation and research and follow the exposure procedure in CLEAN_ROOM.md. Update the local HANDOVER.md after each milestone without including restricted details.

Keep the implementation independent. Use the project compatibility notes and original tests. Do not use Claude, ShapeKit, extracted bundles, Downpart internals or other Partdown compiler code to develop this project. Do not send files to external modelling services.

Record evidence and assumptions in PROVENANCE.md and docs/compatibility.md. Do not vendor external designs without confirming redistribution rights. Use original minimal test fixtures. Preserve unsupported-input diagnostics and never silently drop a feature.

Use stable Rust. Run cargo fmt --check, cargo clippy --locked --all-targets -- -D warnings and cargo test --locked. Keep the CLI thin. Isolate geometry dependencies from parsing. Update README coverage when extending the subset.
