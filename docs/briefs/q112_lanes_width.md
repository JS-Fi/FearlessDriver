# q112: lanes and one-way roads are read from one side of the map only; q113: the sensed width

Customer 7.12. (screenshot data/pc/screenshots/20261207_1447_i90_width.png, I-90): the AI does not use a wide road's width. Later the
road had a median barrier, so going over to the oncoming carriageway risks being trapped there.

## Evidence
- 143727, ge_t 1132-1215: I-90's own carriageway (two lanes and shoulders, ~11 m) is hw 4.0, lanes unknown, every pass mode
  "oncoming": skipped for sight / window / model / fit ("room 0.86, need 2.92") behind cars at 40-60 km/h.
- `path` rows without lanes: 143727 72 %, 112945 27 %, 101707 24 %.
- Cause: the game keeps an edge on ONE node (reference/beamng/lua/ge/map.lua:2130 convertToSingleSided: nodes[out].links[in]).
  main.lua edgeLanes, firstEdge look only at nodes[a].links[b]: driving in -> out (every one-way road driven the right way) finds
  nothing. SNAP's map.edge already looks both ways. isJunction and WIN.junctionLegs count nodes[n].links: too few legs.

## q112 (first, small)
1. One helper `M.mapEdge(nodes, a, b)` (both sides), used by edgeLanes, firstEdge and SNAP's map.edge. LANES.forTravel keeps inNode.
2. isJunction and junctionLegs: the two-sided neighbours (map.getGraphpath().graph[n], else nodes[n].links). More real junctions
   will be seen (slower approach, crossing yields): measure on the fake maps and report; behind its own commit.
3. Tests with a SINGLE-SIDED fake map: a one-way "++" road driven forward gives lf 2, lb 0 and a pass that needs no oncoming sight;
   a two-way "-+" road from both ends; a T junction's three legs. The existing double-sided fakes stay green.

## q113 (after q110's roadline)
- A known one-way carriageway whose paved surface is sensed wider than the map's: hw (per side) from the surface, at most to the
  carriageway's own edge. Never into the other carriageway, even where the asphalt continues: a limit in code (the barrier).
  With another road's centre line beside it, the limit is half way between the two.
- Two-way and unknown roads: as today (matext, +3 m at most).
