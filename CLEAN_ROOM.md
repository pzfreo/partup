# Clean-room policy

This is a working procedure for independent development. It gives no legal certification. It applies to people, AI agents, delegated work, build jobs and shared storage.

## Roles and information flow

| Role | Permitted inputs | Output |
| --- | --- | --- |
| Language research | Publicly available Partdown source text and public documentation, independent mathematics | Cited notes distinguishing observed syntax, established behaviour and unresolved assumptions |
| Compiler development in `uppart` | Reviewed independent notes, standards, mathematics and original fixtures | Compiler code, provenance and frozen executable |
| Mathematical testing in `partdown-conformance` | Publicly evidenced constructs, original designs, independent calculations and pinned benchmark contracts | Reproducible tests, readers, judge reports and independently derived diagnostics |
| Black-box testing in `partdown-compatibility` | Frozen executables, pinned public source files and permitted published exports | Isolated comparison reports and screening records |

Send independent evidence and frozen tools downstream. Keep compatibility results in the testing environment. A public file can be a valid research source when selected independently. Its association with a reference export must never guide implementation.

## Before starting a session

1. Choose one role. Start a fresh conversation and a role-specific workspace with only the required repositories, files and credentials. Read the local AGENTS.md, this policy and the local HANDOVER.md. Keep implementation and validation histories separate.
2. Restrict comparison storage and repository access to testers. Do not mount it in research, implementation or mathematical test jobs. Exclude it from search indexes, shared caches, memory, logs, prompts, artifacts, CI and subagents used by those roles. Separate folders alone cannot enforce this.
3. Never use proprietary runtimes, extracted bundles, private references or another Partdown compiler's implementation. Do not upload designs to modelling services. Respect redistribution rights.

## What may cross back

A tester can propose only a general question for independent review. A reviewer must remove design identities, links, examples, results, failure details, dimensions, coordinates, measurements, screenshots, geometry, suggested behaviour, code and proposed fixes. A safe question asks how an independently defined language feature can be tested from first principles. If the question would disclose the target behaviour, send nothing.

Record who reviewed the wording, when, the exact released question and the recipient role in the restricted workspace. Do not automatically forward findings or open linked issues. The recipient must independently establish the specification from permitted evidence and record that basis before creating an original test. Leave uncertain behaviour explicitly inferred. Never turn reference observations into expected answers, tolerances, fixtures, compiler choices or scores.

## Exposure and review

If a person or session sees restricted material, stop affected research, implementation and benchmark design. Keep the material isolated. Document the event without copying its contents into clean repositories. Assign the affected work to an unexposed contributor or fresh isolated AI session with no inherited history. Review any affected changes for independent provenance before accepting them. A new folder or a change of instructions cannot erase exposure.

Before sharing changes, inspect staged files, links and logs for boundary violations. Record decisions and next steps in the local handover. This policy applies prospectively. Preserve truthful historical disclosures.

## Local compiler rules

Use separate sessions for public design research and coding. Record source citations, alternatives and confidence in PROVENANCE.md and docs/compatibility.md. Keep implementation tests original and independently dimensioned. The public-design smoke tests and STEP readback of UpPart's own output remain available. Run any comparison against another producer only in the isolated testing environment with frozen tools. Do not fetch comparison artifacts, even to investigate a suspected defect.
