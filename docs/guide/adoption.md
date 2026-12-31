# Adoption and ecosystem

PartUp is a local, independent implementation of Partdown. This page collects public examples of other projects using PartUp, building tooling around it, or drawing on its documentation. It is not a list of customers or endorsements; the links below describe the work in the authors' own words.

## Projects using PartUp

### PartDownClone: from CAD to mechanical animation

[Sean Dotson's PartDownClone](https://github.com/seandotsonama/PartDownClone) uses PartUp to turn editable Partdown parts and assemblies into STEP geometry for interactive viewers and films. The CAD defines the parts, joints and named poses; a separate motion file supplies timing, cameras and process requirements.

- **Swing clamp:** the [assembly loader merged on 31 December 2026](https://github.com/seandotsonama/PartDownClone/commit/3d62739) uses PartUp 0.2.23's assembly information and instance IDs to drive the mechanism without clamp-specific JavaScript. The project reports comparing viewer bounds against PartUp at three poses and checking intermediate motion and contacts.
- **Minifigure packaging line:** the author [reports checking 75 part designs and 22 assemblies](https://github.com/seandotsonama/PartDownClone/pull/5) with PartUp 0.2.19. Editable CAD, motion and viewer source, and verification scripts are available.
- **Try the workflow:** the [Partdown Animation skill](https://github.com/seandotsonama/PartDownClone/blob/dbab2b0/partdown-animation/SKILL.md) and its [downloadable ZIP](https://github.com/seandotsonama/PartDownClone/blob/dbab2b0/partdown-animation.zip) walk through a mechanism and explain how to separate geometry from timing.

These are the project's reported CAD and sampled playback checks, not independent certification of a physical machine or continuous clearance.

### PartParam: catalogues and dependent parameters

[PartParam](https://github.com/jeanole/partparam) is a separate text language for describing part families, with lookup tables, dependent choices, formulae and validation rules. It resolves input values into numeric parameters that can be passed to an ordinary Partdown file using PartUp's `--set` options. The author [documents tests that build a sleeve in five sizes](https://github.com/jeanole/partparam/commit/3f3e185e64bee9d10f1eb03357fbcaaef54f231e).

### PartDim: describing the drawing separately from the part

[PartDim](https://github.com/jeanole/partdim) describes dimensions and their placement as text alongside an ordinary Partdown model. Its current implementation focuses on turned parts, measures and checks rather than rendering a drawing, and optionally runs PartUp when testing its example parts. See its [documented scope and examples](https://github.com/jeanole/partdim#readme).

PartParam and PartDim are independent early-stage projects; neither is required to use PartUp.

## Influence on other CAD tools

### BaroCAD

[BaroCAD](https://github.com/barocss/cad) cites PartUp's public language reference and changelog as design inspiration for its own CAD language and kernel. Its [v0.5.117 release](https://github.com/barocss/cad/releases/tag/v0.5.117) is linked to [the typed-parameter and formula proposal](https://github.com/barocss/cad/issues/5493). Subsequent issues explicitly reference PartUp for:

- [Pattern filling and modular imports](https://github.com/barocss/cad/issues/6079).
- [Language versioning, checks and diagnostic messages](https://github.com/barocss/cad/issues/6080).
- [Stable AP242 identifiers and exact geometric queries](https://github.com/barocss/cad/issues/6081).
- [Precise edge selection](https://github.com/barocss/cad/issues/6082).

This is use of ideas from the documentation; BaroCAD does not claim to use the PartUp compiler.

## Articles and listings

- **29 December 2026, 3Druck:** [PartUp makes Claude 3D Builds' CAD language usable outside Anthropic](https://3druck.com/en/programs/partup-open-source-compiler-makes-claudes-cad-language-for-3d-builds-usable-outside-anthropic-too-14168206/).
- **30 December 2026, Stampare in 3D:** [PartUp porta la lingua CAD di Claude 3D Builds sul proprio computer](https://stamparein3d.it/partup-porta-la-lingua-cad-di-claude-3d-builds-sul-proprio-computer/) (Italian).
- **CADCAM Tracker:** [PartUp catalogue entry](https://cadcamtracker.com/tools/partup), with sources checked on 28 December 2026.

These are articles and catalogue entries, not independent benchmark results or evidence of adoption.

## Using PartUp in your own project?

We would like to hear what you are building. To add your project to this page, [raise a pull request](https://github.com/pzfreo/partup/edit/main/docs/guide/adoption.md) with a public link, a short description of the workflow and the PartUp version you used. If you prefer, [open an issue](https://github.com/pzfreo/partup/issues/new) and tell us about it. Please share only material you are comfortable making public.

Last reviewed: 31 December 2026.
