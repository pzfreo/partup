# Native STEP reader investigation

The [published Switch tray](https://github.com/avramce/switch-case-airtag-tray/tree/296ec1342782168dcbd7c2d1cb5787c9e107ad17/source) fails before PartUp evaluates any edit. See [provenance and file hashes](../PROVENANCE.md#imported-tray-and-face-edits-2026-12-25). No author geometry is included.

Save this independent reproducer as `stock.part` beside the licensed `original_tray.step` and run `partup check stock.part --json`.

```text
partdown 2 part "Stock" { stock = import("original_tray.step") }
```

SpringRep 2.6.1 rejects solid #9 under the default read policy. Its full repair would move vertex #2381 by approximately 0.068 mm. Its maximum allowed movement is 0.05 mm. Retaining the source geometry also fails. The reader reports approximately 0.0012 mm disagreement near #4606 and approximately 0.0019 mm near #6586 after partial repair.

Independent checks on the source entities explain why one global tolerance would be unsafe.

- The file declares 0.0056 mm uncertainty at #24204. Edge #4619 runs between points #4613 and #4605 at the same X and Y. Its length is 7 − 6.999001 = 0.000999 mm. The reported local disagreement exceeds this entire edge length.
- Vertex #2381 uses point #2380. The line #2394 begins at that point and the spline #22629 ends there. The adjoining circle #2386 has centre #2382 and radius 1.9998180505333 mm. Subtracting the radius from the planar centre-to-point distance gives −0.001749077612 mm. This radial residual is separate from the much larger movement proposed by the reader.

A successor reader needs to reconcile the incident surfaces and trim curves locally while preserving short edges and shell closure. Recheck validity, solid count and the edited result against the licensed pair before claiming support. Do not enlarge the global healing limit, suppress rejected faces or substitute the published end result.
