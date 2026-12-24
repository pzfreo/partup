# UpPart development

Read [CLEAN_ROOM.md](CLEAN_ROOM.md) and [HANDOVER.md](HANDOVER.md) before technical work. Choose a single role for this session. Use PROVENANCE.md, docs/language-audit.md, docs/place.md and the independent conformance evidence notes. Keep research and implementation in separate sessions.

[Feedback procedure](CLEAN_ROOM.md#what-may-cross-back) — For compatibility-related work, accept only independently justified conformance reports. Verify the evidence and reproduce the defect before changing code.

Never load partdown-compatibility, paired public STEP exports, comparison reports, validation prompts or associated scratch files. If this conversation or workspace exposes such data, stop affected implementation and research and follow the exposure procedure in CLEAN_ROOM.md. Update the local HANDOVER.md after each milestone without including restricted details.

Keep the implementation independent. Use the project compatibility notes and original tests. Do not use Claude, ShapeKit, extracted bundles, Downpart internals or other Partdown compiler code to develop this project. Do not send files to external modelling services.

Record evidence and assumptions in PROVENANCE.md and docs/compatibility.md. Keep public source research separate from implementation. Do not vendor external designs without confirming redistribution rights. Use original minimal test fixtures. Preserve unsupported-input diagnostics and never silently drop a feature.

Use stable Rust. Run cargo fmt --check, cargo clippy --locked --all-targets -- -D warnings and cargo test --locked. Keep the CLI thin. Isolate geometry dependencies from parsing. Update README coverage when extending the subset.
