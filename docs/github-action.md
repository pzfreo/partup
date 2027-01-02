# PartUp GitHub Action

Drop-in CI/CD for any Partdown (`.part` / `.asm`) or Claude 3D Builds repository. With **five lines of YAML and zero required inputs**, every pull request and push automatically:

- Discovers all `.part`, `.part.txt`, `.asm`, and `.asm.txt` files and builds their dependency graph
- Compiles **AP214/AP242 STEP**, watertight **STL**, and **3MF** files
- Renders orthographic 2×2 **sheet** previews, 7/8 **cutaway** views, and assembly **exploded** & **pose** views
- Runs `partup audit` (including inter-solid clashes & mechanism checks) and emits **inline GitHub file/line annotations** directly on the PR diff
- Verifies declared `param` `min`/`max` bounds on changed parts (`partup check --set`)
- Diffs every changed design (and assemblies transitively importing changed parts) against the PR base branch using **`partup diff`** and **`specify-pmi diff`** — even on default shallow `actions/checkout@v4` (`fetch-depth: 1`) clones
- Publishes PR preview & diff PNGs to an orphan `_partup-previews` branch without dirtying your PR branch (works in both **public and private** repositories!)
- Generates a Bill of Materials (`bom.csv`), structured `report.json`, Workflow Artifact, and a **sticky PR engineering review comment** with **1-click 3D Playground links** (`#code=z:...`)

---

## 5-line quickstart

Create `.github/workflows/cad.yml` in your repository:

```yaml
name: CAD Build & Review

on:
  pull_request:
    types: [opened, synchronize, reopened, closed]
  push:
    branches: [main]

permissions:
  contents: write
  pull-requests: write

jobs:
  cad:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - uses: pzfreo/partup@v0
```

> [!TIP]
> Including `closed` in `pull_request.types` lets the action automatically prune stale `pr-<N>/` preview images from `_partup-previews` when a PR is merged or closed.

---

## Permissions & private repositories

| Permission | Why it is used | What happens if omitted |
| --- | --- | --- |
| `contents: write` | Pushes PR comment PNGs to the orphan `_partup-previews` branch (and commits `output-dir` when `commit-outputs: true`). | Build & artifact upload still succeed; inline PR comment images are skipped with a warning and remain available in the workflow artifact. |
| `pull-requests: write` | Posts and updates the sticky PR engineering review comment (`<!-- partup-action-sticky -->`). | Build & `$GITHUB_STEP_SUMMARY` still succeed; PR comment is skipped with a warning (safe for fork PRs). |

Because preview images are referenced via `https://github.com/<owner>/<repo>/blob/_partup-previews/pr-<N>/<sha>/<img.png>?raw=true`, GitHub authenticates image loads using the viewer's session — so inline PR images render reliably in **both public and private repositories**.

---

## Optional: Commit outputs for GitHub's native 3D STL viewer

If you want GitHub's built-in interactive 3D `.stl` file viewer directly inside the PR Files tab (or want checked-in CAD exports on your branch), opt in to `commit-outputs: true`:

```yaml
- uses: pzfreo/partup@v0
  with:
    commit-outputs: true
    output-dir: cad-build
```

---

## Tag & Release bundles

When triggered on a Git tag (`refs/tags/*`) or `release` event, the action automatically packages the entire `output-dir` (`.step`, `.stl`, `.3mf`, `renders/`, `bom.csv`, `report.json`) into `partup-release-bundle.zip` and exposes its path in `outputs.release-zip`:

```yaml
name: CAD Release

on:
  push:
    tags: ['v*']

permissions:
  contents: write

jobs:
  release:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - id: cad
        uses: pzfreo/partup@v0
      - uses: softprops/action-gh-release@v2
        with:
          files: |
            ${{ steps.cad.outputs.release-zip }}
            ${{ steps.cad.outputs.bom-path }}
```

---

## Inputs

All inputs are optional.

| Input | Default | Description |
| --- | --- | --- |
| `paths` | `""` | Glob or newline/space-separated `.part`/`.asm` files or directories. Defaults to auto-discovering across the repo. |
| `exclude` | `""` | Extra glob/directory patterns to ignore (always excludes `.git`, `node_modules`, `target`, `dist`, `build`, `.venv`, `venv`, `__pycache__`, and `output-dir`). |
| `formats` | `"step,stl,3mf"` | Comma-separated export formats (`step`, `stl`, `3mf`). Uses native `partup build --3mf` when available, with an automatic millimetre 3MF fallback on older `partup` binaries. |
| `output-dir` | `"build"` | Destination folder for `step/`, `stl/`, `3mf/`, `renders/`, `diffs/`, `bom.csv`, `report.json`, and `summary.md`. |
| `comment` | `"true"` | Post or update the sticky PR engineering review comment on pull requests. |
| `preview-branch` | `"_partup-previews"` | Orphan branch used to host PR comment PNGs (set `""` to disable pushing previews). |
| `commit-outputs` | `"false"` | Commit built files in `output-dir` back to the current branch. |
| `specify-diff` | `"true"` | Run `specify-pmi diff` and `partup diff` against the PR base branch. |
| `audit` | `"true"` | Run `partup audit` and emit inline GitHub file/line annotations. |
| `fail-on-error` | `"true"` | Fail the workflow step when any design fails compilation or inline `check`s. |
| `fail-on-audit` | `"false"` | Fail the workflow step when `partup audit` reports critical geometry errors. |
| `verify-bounds` | `"true"` | Check declared `param` `min` and `max` bounds on changed `.part` files (or all parts when `<= 20`). |
| `playground-url` | `"https://pzfreo.github.io/partup/playground/"` | Base URL for 1-click `#code=z:...` playground links (`""` or `"none"` disables links). |
| `partup-version` | `"auto"` | PyPI version to install (`"auto"` matches the action's `Cargo.toml` with fallback to latest, `"latest"`, `"skip"`, or a version spec like `"0.2.35"`). |
| `partup-bin` | `""` | Optional path to a prebuilt `partup` binary (skips PyPI install). |
| `specify-version` | `"latest"` | PyPI version spec for `specify-pmi` (or `"skip"`). |
| `upload-artifact` | `"true"` | Upload `output-dir` as a GitHub Workflow Artifact. |
| `artifact-name` | `"partup-build"` | Name of the uploaded workflow artifact. |
| `github-token` | `${{ github.token }}` | Token for PR comments and `_partup-previews` pushes. |

## Outputs

| Output | Description |
| --- | --- |
| `parts-built` | Number of `.part` files built successfully. |
| `assemblies-built` | Number of `.asm` files built successfully. |
| `failed-count` | Number of designs that failed to build. |
| `output-dir` | Relative path to the build output directory. |
| `bom-path` | Relative path to generated `bom.csv`. |
| `report-json` | Relative path to generated `report.json`. |
| `summary-markdown` | Relative path to generated `summary.md`. |
| `release-zip` | Relative path to `partup-release-bundle.zip` on tag/release runs (empty otherwise). |
