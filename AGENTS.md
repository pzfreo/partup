# Partwright development

Keep the implementation independent. Use the project compatibility notes and original tests. Do not use Claude, ShapeKit, extracted bundles, Downpart internals or other Partdown compiler code to develop this project. Do not send files to external modelling services.

Record evidence and assumptions in PROVENANCE.md and docs/compatibility.md. Keep public source research separate from implementation. Do not vendor external designs without confirming redistribution rights. Use original minimal test fixtures. Preserve unsupported-input diagnostics and never silently drop a feature.

Use stable Rust. Run cargo fmt --check, cargo clippy --locked --all-targets -- -D warnings and cargo test --locked. Keep the CLI thin. Isolate geometry dependencies from parsing. Update README coverage when extending the subset.
