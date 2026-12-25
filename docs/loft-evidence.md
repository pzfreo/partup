# Public loft examples, 24 December 2026

A GitHub code search for Partdown 2 designs, including searches with loft, revolve, spline and fillet, found [38 further part files](dec24-designs.tsv) in three repositories outside the previous register. The table gives each pinned URL, SHA-256 of the returned UTF-8 text and lines with loft calls. Only design text was examined. These are additional public examples, with no claim that Anthropic authored them or that they constitute a grammar.

## R085a · Observed use of named loft sections

Thirteen files include 22 calls. Twenty take two sketches, two take three. The public form is `name = loft([first, second])` with an ordered list of sketch names. The examples establish an additive solid and section order.

- The [bastion roofs](https://github.com/mildmanneredme/Hostfall/blob/d91c02556653f72004d681fcd57f0130dc0b1fa2/art-src/cad/halden-bastion/roof.part.txt#L7-L17) put the eave and smaller peak at different heights, then mirror the result. A cut cannot form the first roof from empty stock.
- The [tail armour](https://github.com/qiaob/3d-resources/blob/7ef8b58f26114c693cc755600bd385a6eb397327/print/articulated/mech-cat/source/tail_dark.part.txt#L14-L21) flares from 5.4 to 8.4 and narrows to 7.8. Consecutive lofts share the middle octagon and a subsequent socket is cut from the result.
- The [chest](https://github.com/qiaob/3d-resources/blob/7ef8b58f26114c693cc755600bd385a6eb397327/print/articulated/mech-cat/source/chest.part.txt#L10-L16) has matching polygonal outlines in two adjacent planes and uses them as the middle section pair. Its XZ offsets decrease along the body.
- The [carapace](https://github.com/mildmanneredme/Hostfall/blob/d91c02556653f72004d681fcd57f0130dc0b1fa2/art-src/cad/skein-threadling/shell.part.txt#L7-L12) stacks three rounded polygonal outlines. The [tower](https://github.com/mildmanneredme/Hostfall/blob/d91c02556653f72004d681fcd57f0130dc0b1fa2/art-src/cad/halden-watchtower/stone.part.txt#L12-L15) uses three rectangular sections. Neither supplies a general law for interpolating between them.

The earlier R084 review established straight-sided correspondence for a two-section cut. Using the observed additive list form with two simple regions composed of lines and arcs is a compositional application. The choice of a ruled surface between curved outlines is an PartUp implementation assumption. It cannot be inferred from the appearance of the call. The file count does not establish general smooth interpolation, arbitrary placement, the 128-section limit or shell behaviour. Keep R085 inferred for those broader semantics.

## Remaining language gaps

The [cradle](https://github.com/kylebrussell/nuno-player/blob/f1fa350d8deee7b6c0228d655da728e4b7ab09c1/dock/housing/source/cradle.part.txt#L1) uses spline points and a smoothing option. It does not define degree or knot control. These files supplied no independently established form for a G2 corner patch, three-edge setback, conic fillet weight or STEP import. No benchmark score or generated geometry was used as evidence of syntax.
