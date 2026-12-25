# Search for evidence on the remaining 65 programs

After the finishing review we screened 1,728 additional public Partdown 2 files in 38 GitHub repositories. There were 1,652 distinct byte sequences. None established the missing conditions for a promotion. These counts describe a search sample. Absence of an example does not imply a language restriction.

The [search manifest](remaining-sources.tsv) uses a separate zero-based index, pinned GitHub URLs and SHA-256 digests of the retrieved bytes. No design contents are bundled. The earlier language register and its numbering are unchanged.

## Search method

We searched GitHub for Partdown 2 text with shell, open, wall, circle, revolve, angle, deg, invalid, rejected, negative and related terms. We also searched for design files by extension and for repositories mentioning Partdown in their README. We excluded the project owner's repositories, compiler code and generated benchmark cases. We supplemented the indexed results with public design paths in repository trees.

- IDs 0–150 are additional code-search hits.
- IDs 151–1586 are sibling designs from pinned repository trees.
- IDs 1587–1727 come from the additional repository search.

To repeat the screen, check each file's digest and run the following case-insensitive Python patterns against the whole text, including comments. Inspect the surrounding history of each candidate. The keyword screen cannot rule out alternative spellings or other languages.

| Pattern | Files | Finding |
|---|---:|---|
| `\bshell\s*\(` | 2 | Both sketches start without a hole. |
| `\brevolve\s*\(` | 222 | 247 matches, none with an angle key. |
| `\bangle\s*:` | 0 | No new direction or extent evidence. |
| `\b(?:reject\w*\|invalid\w*\|unsupported\|self[- ]?(?:cross\|intersect)\w*\|compile\w*\|forbidden\|illegal)\b` | 0 | No explicit negative contract identified. |

## What the two shells establish

In the [console lid, lines 59–75](https://github.com/jonathandanforth/z3-m-coupe-parts/blob/d6ef7be2652476cac4ffab0ab5038d52f0d9c088/console-lid/source/lid/lid.part.txt#L59-L75), the author explicitly describes the underside as open. A later hinge clearance cuts the already hollowed stock. In the related [test frame, lines 53–78](https://github.com/jonathandanforth/z3-m-coupe-parts/blob/d6ef7be2652476cac4ffab0ab5038d52f0d9c088/console-lid/source/test-fit/frame.part.txt#L53-L78), the opening names both caps. A ring and braces are added afterwards. This is evidence of two-cap syntax in a design using draft. PartUp support for that combination has not been established.

The three pending shell cases name one cap on a placed extrusion with an existing circular through-hole. A decisive design would dimension the remaining floor and the sleeve around that hole. Neither new example distinguishes preserving a sleeve from allowing the cavity to meet the bore.

## Other open questions

The three partial turns still need a placed asymmetric sweep with an independent endpoint or mating feature. See the [earlier sign discrepancy](rotary.md). The 59 rejection tests require a source specifying invalid input and the required response. Engineering infeasibility or an author's choice to avoid a feature does not establish rejection. A secondary screen for fail, fails, failed, error, errors and negative found only a failed battery cell, a signed shift and label text.

The [conformance ledger](https://github.com/pzfreo/partdown-conformance/blob/8f5177d20cfe3f4e56aae959f554fe2a0b50f9d3/evidence/scores/unrewritten.csv) retains all 65 originals.
