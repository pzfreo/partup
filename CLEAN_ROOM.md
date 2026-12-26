# Clean-room policy

This is a working procedure for independent development. It gives no legal certification. It applies to people, AI agents, delegated work, build jobs and shared storage.

## Public evidence

Compiler and conformance contributors may directly inspect publicly available Partdown designs and the matching STEP files published with them. Use these sources to interpret language behaviour, improve the compiler and design conformance tests. Public evidence can be discussed directly in either project without a separate research session or private feedback review.

Read-only review covers public Partdown parts and assemblies, including files with a .txt suffix, and publisher-provided STEP files. Check the licence and relevant notices for restrictions on the proposed inspection. A missing or unidentified licence alone does not prevent reading. Respect any term that forbids the intended use and record the limitation.

Keep the design at its source. Link to it and describe the observation in your own words. Do not copy design text, STEP data or design assets into the project, tests, examples or publications. Write original reductions and derive expected geometry independently. Public visibility does not grant redistribution rights. These rules do not expand access to the excluded evidence below.

Record one source entry per design in PartUp’s PROVENANCE.md or the conformance evidence notes. Cite the entry when reusing it.

`Partdown link | published STEP link (if used) | commit(s) | access date (YYYY-MM-DD) | licence(s) | observation and limits`

Link directly to the publisher’s files. Verify that the STEP export matches the design revision and parameters. If the pairing is uncertain, use the source text alone. Record missing commit or licence information explicitly and pin a release or file hash where possible. Respect redistribution rights. Explain what the pair distinguishes and leave ambiguous behaviour inferred.

## Excluded evidence

Private test results and outputs of **any compiler we run ourselves** are excluded from language evidence, even if later published. This includes derived comparisons and measurements of those outputs. Use our runs only to check an implementation against an independently established expectation. Never use them, benchmark answers or scores to infer rules or set test targets. Preserve existing answers, checks and tolerances.

Do not use other Partdown compiler implementations, proprietary runtimes, extracted bundles or private references. Do not upload designs to modelling services. Keep private compatibility reports, logs, prompts and scratch files in an isolated testing workspace. Keep that workspace and its credentials separate from development and conformance. Exclude private materials from shared caches, search indexes, prompts, CI and delegated work. Obtain public evidence directly from its publisher.

## What may cross back

This procedure applies only to feedback originating in private testing. It does not restrict public evidence.

**One question, one reviewer, one private log entry.** No ticket, new agent or automated transfer is required.

1. **Tester.** Privately propose a broad question about an independently documented feature. Use the form “How can we test [feature] from first principles?” Keep all findings private. Never contact compiler development directly.
2. **Reviewer.** Someone other than the tester, such as the project owner, checks only the proposed wording without opening the report. Could the same question have been asked without seeing a comparison? Remove design identities, links, examples, results, failure details, dimensions, coordinates, measurements, screenshots, geometry, suggested behaviour, code and fixes. If the topic itself hints at the answer or identifies the case, send nothing. Anyone who sees restricted details stays out of the affected technical work.
3. **Handoff.** The tester records the reviewer’s approval on one line in the private compatibility HANDOVER.md using `date | reviewer | conformance | exact approved question`. The reviewer manually copies only the question into a fresh conformance session. Never forward the log, conversation or attachments, link issues across the boundary or automate delivery.
4. **Conformance.** Treat the question as a topic only. Independently establish and record the rule from permitted language evidence and mathematics before writing an original test. If evidence is insufficient, record the uncertainty and stop. For a reproducible defect, give PartUp only the independent test, derivation and reproduction steps. An ordinary compiler issue is optional.
5. **Compiler and retest.** Verify that independent basis before making a change. Compatibility testers may rerun their private checks when the next frozen build is available. Keep retest results private. Never use private observations or our own compiler outputs to set expectations, change tolerances, design fixtures, choose fixes or alter scores.

## Exposure and review

If a person or session sees restricted material, stop affected research, implementation and benchmark design. Keep the material isolated. Document the event without copying its contents into clean repositories. Assign the affected work to an unexposed contributor or fresh isolated AI session with no inherited history. Review any affected changes for independent provenance before accepting them. A new folder or a change of instructions cannot erase exposure.

Before sharing changes, inspect staged files, links and logs for boundary violations. Record decisions and next steps in the local handover. This policy applies prospectively. Preserve truthful historical disclosures.

## Local compiler rules

Record alternatives and confidence in PROVENANCE.md and docs/compatibility.md. Use original minimal fixtures. Keep implementation checks separate from the evidence for each rule.
