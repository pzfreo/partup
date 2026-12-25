# Public evidence for rotary stock

We verified the 314 registered design hashes and screened 143 distinct public design URLs (including repeats from the register). GitHub searches paired “partdown 2” with “revolve” and “place” or “on place” in .part and .txt files, and with “axis”, “outside” and “cut” in .txt files, excluding pzfreo. The [register](language-sources.tsv) pins the six additional designs used here. The [search log](language-search.tsv) gives first hits in the registered set. The conclusions use design dimensions and comments alone.

## R031b · Full revolution on a placed sketch

In the antenna dish [314:7–27](https://github.com/letazancode/claude-3d-builds/blob/fa2d53449a3dfe7c8356695c60f2af1f716740a7/builds/boulder-climbing-rover/source/dish.part.txt#L7-L27), the meridian origin is (−30,0,230), X = (cos 35°,0,sin 35°) and Z = (0,−1,0). Its local y line therefore follows (−sin 35°,0,cos 35°). The two axial points at u = 0 span −16 to −6. The feed starts at −12, inside this thickness. Its separately declared normal is precisely that local y direction and its tip starts 104 along it, overlapping the rod ending at 105. A world Y axis or the sketch normal misses this alignment. A full turn alone cannot settle rotation sense.

## R079a · Adding and removing material

The valve's two bosses and neck must coexist for the two blind ports and stem bore [57:35–71](https://github.com/TurkisiEngineering/turkisi-cad-hub/blob/72548e63bdf1fef19d58997028090b7b4cbf10eb/yayinlar/2026-12-22-p26-igne-valf/kaynak/valve_body.part.txt#L35-L71). The crankshaft needs both journals for oil drillings at opposite X coordinates [198:20–51](https://github.com/rjbarbour/aprilia-450/blob/16dd17da084a10324cf8bce4050a8233ef8d1dce/model/source/crank.part.txt#L20-L51). Replacement or intersection would discard a journal.

The oil groove [190:6–17](https://github.com/rjbarbour/aprilia-450/blob/16dd17da084a10324cf8bce4050a8233ef8d1dce/model/source/main_shell.part.txt#L6-L17) must feed the journal at every angle. On XZ its rectangle spans radii 18.925–19.825, crossing the bore at 19.025 and leaving 0.675 to the outside at 20.5. A partial sweep interrupts the channel. Addition fills part of the bore. Intersection removes the rest of the bearing. The omitted offset locates the axis at zero. The screw mouth [2:19–28](https://github.com/TurkisiEngineering/turkisi-cad-hub/blob/72548e63bdf1fef19d58997028090b7b4cbf10eb/yayinlar/2026-12-22-p26-igne-valf/kaynak/set_screw.part.txt#L19-L28) requires the same nonzero centre as the socket, and the tail cavity [27:12–23](https://github.com/TurkisiEngineering/turkisi-cad-hub/blob/72548e63bdf1fef19d58997028090b7b4cbf10eb/yayinlar/2026-12-22-opus-56-cad/dragonfly-x4/cad/kaynak/kuyruk_bolumu.part.txt#L12-L23) leaves end walls of 0.2 around an offset x axis.

## R074a · Retaining a rotary envelope

The head cover [317:7–24](https://github.com/louzhang15/Turret/blob/d1bf3b94b84645d7ae13fcfdd3b920af57571f76/Bubble-machine/source/head_cover.part#L7-L24) reuses its outer drum section after hollowing and adding posts. At x = 0 the shell spans radii 61–64. Subtracting the original drum would erase that shell. A post at (x,z) = (37,36) reaches y = 64.2, beyond even the maximum radius. Keeping the common volume trims the protrusion while preserving the screw entry.

The two related wheels illustrate both axis names. On the exhaust wheel [316:7–15](https://github.com/jscott3201/kelva-bms/blob/d139aa40c94faf6d1e70cd8d476c6da9fb58a94b/web/part-kit/air/parts/exhaust_wheel.part.txt#L7-L15) the blades run from 250 to 369. The gap limits them to 253–368 at the nose and starts higher near the rim. Subtracting the gap removes the blade middle. Keeping stock outside the axial band would leave the unwanted first 3 mm. The other wheel [315:7–16](https://github.com/jscott3201/kelva-bms/blob/d139aa40c94faf6d1e70cd8d476c6da9fb58a94b/web/part-kit/air/parts/fan_wheel.part.txt#L7-L16) trims along world X and then adds the shroud.

## Scope and unresolved turns

Combining R030a, R031b, R078, R079a and R074a maps a full local y turn at a onto O + aX + t(Z × X). Applying stock operations to this volume is compositional. The dish itself shows neither an offset nor a rotary cut. This does not establish skew frame policies, arbitrary vector axes, explicit false flags or finite linear outside cuts.

The pool corner [318:25–33](https://github.com/Eric-Ness/fingerboard-pool-bowl/blob/a6f334b390e0fb6f7af46fa6918b45239ee2be49/source/hip.part#L25-L33) [318:69–80](https://github.com/Eric-Ness/fingerboard-pool-bowl/blob/a6f334b390e0fb6f7af46fa6918b45239ee2be49/source/hip.part#L69-L80) and wave [319:12–15](https://github.com/Eric-Ness/fingerboard-pool-bowl/blob/a6f334b390e0fb6f7af46fa6918b45239ee2be49/source/wave_curve.part#L12-L15) [319:29–37](https://github.com/Eric-Ness/fingerboard-pool-bowl/blob/a6f334b390e0fb6f7af46fa6918b45239ee2be49/source/wave_curve.part#L29-L37) place a 90° turn over a floor in +X, −Y. On XZ, a right-handed turn from +X about local y (+Z) instead enters +Y. These related designs suggest the opposite sign. They do not settle the convention for other axes or placed partial turns. Keep those cases inferred pending independent review.

After reviewing the designs, we exported an original XZ rectangle of size 2 × 5 centred at (4,2.5), revolved through 90 deg about y. PartUp 22bf393 put the far rim endpoints at world Y = 3 and 5. This confirms the implementation side of the discrepancy only.

The [later audit](public-audit.md) checks the publisher's outside-corner
STEP at the same revision. It confirms that the XZ quarter-turn goes into
negative Y. The initial correction for local y was restricted to XZ.
[Issue #95](https://github.com/pzfreo/partup/issues/95) showed that a rigid
rotation could then invert the sweep. The local y sign now follows the sketch
on every placement, including cuts. The older export
above documents behaviour before the fix.
