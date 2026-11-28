# map_builder

Builds a Lanelet2 HD map of a CARLA town from its point cloud map (`.pcd`, x y z only), and scores the result against CARLA's own lane data.

The point cloud is the builder's only input. CARLA's lane data is read only by the scorer, so the scores measure the map against data the builder never saw.

## Pipeline

```
build_map.py       town.pcd (x, y, z; no intensity, labels or colour) -> Lanelet2 map
  pcd              reads ascii / binary / binary_compressed (LZF) .pcd, no PCL needed;
                   --carla-frame negates y for CARLA's own HDMaps/*.pcd
  pcd_ground       road surface from shape alone: per 0.2 m cell, flat point levels;
                   neighbours within 4 cm of height join into one surface (a ramp stays
                   one surface, a 10 cm curb splits road from sidewalk); a surface whose
                   curb steps go up on at least 70 % of its border, along at least 40 m
                   of curb, and that covers at least 2000 m2, is road
  raster           road cells grouped into height levels; sheet k = k-th level from the
                   bottom; inside a sheet, cells whose heights jump > 0.4 m are cut apart
                   (a bridge road never touches the street under it); enclosed holes up to
                   12 m2, or narrower than 2 m, are filled
  skeleton         thinned road mask of each sheet -> graph of junctions and road edges;
                   spurs that end within 8 m of the road's own edge are pruned
  lanes            segments cut back where curb-to-curb width or centre stops being normal
                   (junction mouths), then grown back out while both curbs run on smoothly
                   (a lane added over a taper), re-centred between the curbs; curb offsets
                   per 1 m station, openings up to ~12 m (driveway mouths) bridged; lanes
                   from the width (round(width / 3.5 m), one lane under 5.5 m); directions
                   from right-hand traffic, split at the middle
  topology         junction movements from geometry: every road arriving at a junction
                   connects to every other road leaving it (no U-turns), lane for lane when
                   straight on, rightmost lane for a right turn, leftmost for a left;
                   line-arc-line fillets, or Beziers when nearly straight, with end headings
                   fitted over the lane's last 25 m; a road cut where it passes over or
                   under another is stitched to the lane that continues it in line
  export           Lanelet2 .osm with local_x/local_y/ele (Autoware "Local" layout)
                   + map_projector_info.yaml
ground_truth.py    CARLA's driving lanes every 0.5 m, from the town's OpenDRIVE file (no
                   server needed) or from a running CARLA
score.py           3D comparison of the built map with ground_truth.py output
tests/             synthetic point clouds and masks: a crossroads with sidewalks, yards and
                   a sunken patch; a road climbing to a 6 m deck over a street, with pillars
                   hiding a strip of it; a 40 m wide highway with a ragged edge, a side road
                   and an added lane; a street with curb openings; connector end headings;
                   the .pcd reader's three formats
```

## What the point cloud contains

CARLA's point cloud maps are the town's surfaces sampled every 10 to 15 cm. They have no intensity, so lane paint, which is flat, does not show at all.

| Map content | From the point cloud | How |
| --- | --- | --- |
| Road surface, its height, bridges and ramps | measured | flat surfaces split by curbs; height levels |
| Road edges | measured | the curb, a 10 to 30 cm step |
| Road network, junction areas | measured | skeleton of the road surface |
| Number of lanes | inferred | road width / 3.5 m |
| Lane directions | inferred | right-hand traffic, split at the middle |
| Junction movements | inferred | geometry and right-hand traffic rules |
| Lane lines, one-way roads, parking strips, turn lanes | not available | they are paint; the cloud has none |

Real point cloud maps carry LiDAR intensity, where paint shows up bright; lanes are then traced from it, by hand in Autoware's tools or by learned detectors in production pipelines. With CARLA's clouds the lanes have to come from the road's width.

## Bridges, ramps and slopes

Heights are handled in three places.

1. Surfaces: a ramp climbing at 10 % changes height by 2 cm between two 0.2 m cells, well inside the 4 cm that keeps a surface together, so a road and the ramp it climbs are one surface. A deck and the street under it are two levels of the same cells.
2. Sheets: sheet 0 is the lowest surface everywhere; neighbouring cells with a height step over 0.4 m are cut apart, so a ramp onto a bridge stays connected while the bridge and the street below never touch. Upper-level pieces shorter than 30 m (a deck patch over a crossing street) are not built as roads. Thin holes in a sheet (bridge pillars hiding a strip of the street) are filled with the height of the road around them.
3. Joining: where a road is cut by a crossing, its dead ends are joined by lining them up in direction, lateral position and slope, over gaps of up to 120 m.

`tests/test_multilevel.py` builds a synthetic point cloud: a road climbing at 10 % to a 6 m deck over a street, with pillars under the deck hiding a strip of the street. It checks that the street stays one piece at z = 0, the bridge is stitched in both directions with heights within 0.15 m, there is no false junction between the levels, and Lanelet2 routes over the bridge. The test fails with any of hole filling, height levels or the cliff split turned off.

## Run

Lanelet2 Python available (`ros-jazzy-lanelet2`). The ground truth needs CARLA's Python API (`carla` importable) but no running server.

```bash
cd src/map_builder
python3 -m map_builder.build_map    Town01.pcd /tmp/mb/map
python3 -m map_builder.ground_truth /tmp/mb/gt --town Town01 \
    --xodr ~/CARLA_0.9.16/CarlaUE4/Content/Carla/Maps/OpenDrive/Town01.xodr
python3 -m map_builder.score        /tmp/mb/map /tmp/mb/gt Town01.pcd
python3 -m pytest tests/
```

For CARLA's own `HDMaps/TownXX.pcd`, which are in CARLA's left-handed frame, add `--carla-frame` to `build_map` and `score`. Town01 builds in about 20 s, Town05 in about 90 s (2.3 GB of memory).

`bev_sheet<k>.png` in the map directory shows each sheet: road mask, lane centres (orange), junction connectors (magenta) and stitches (cyan).

## Results

Same code and parameters on every town. Town01 to Town03 are built from the ROS-frame point cloud maps in CARLA's `autoware-contents` repository, Town05 from CARLA 0.9.16's `HDMaps/Town05.pcd`. Scores come from `score.py` against CARLA's driving lanes from the town's OpenDRIVE file, sampled every 0.5 m. A CARLA lane point counts as matched when a built lane runs through it in the same direction (within 45°) and at the same height (within 1.5 m).

Town01 and Town02 are scored at lane level. Both have two-lane streets with curbs and no parking strips.

| | Town01 | Town02 |
| --- | --- | --- |
| Road recall within 0.5 m / 1.0 m | 98.7 % / 99.2 % | 93.1 % / 94.7 % |
| Centreline error, mean / p95 | 0.17 / 0.28 m | 0.18 / 0.27 m |
| Height error, mean / p95 | 0.01 / 0.02 m | 0.22 / 0.22 m (see below) |
| Lane width error, mean | 0.06 m | 0.07 m |
| Built lanes matching a CARLA lane (1.0 m) | 98.5 % | 92.2 % |
| Junction lane points within 1.0 m of a built lane | 98.9 % | 93.3 % |
| Junction movements built / in CARLA | 72 / 72 | 48 / 48 |
| Lanelet2 routing graph errors | 0 | 0 |

Town02's road surface in the point cloud is 0.215 m above the heights in its OpenDRIVE file, everywhere; that offset is in CARLA's data, and the builder reports the surface it measured.

For scale: the Autoware Town01 Lanelet2 map, put through the same scorer, gets 99.8 % road recall within 0.5 m with 0.24 / 0.40 m centreline error. Its centrelines are drawn rather than measured, so the error is the offset between its lanes and CARLA's lane centres.

Town03 and Town05 have roads on several levels and are scored by height. "Road found" is the share of CARLA lane points outside junctions that have a built lane within 2 m at the same height (within 1.5 m), whatever the lane layout:

| Road found | Town03 | Town05 |
| --- | --- | --- |
| What it tests | city grid, a roundabout, a bridge up to 8.5 m | 3+3 lane ring road on a 10 m viaduct over streets |
| All roads | 88.5 % | 90.8 % |
| Ground (below 2 m) | 88.2 % | 90.3 % |
| Ramps (2 to 6 m) | 89.0 % | 100 % |
| Decks (above 6 m) | 91.7 % | 91.8 % |
| Height error of matched lanes, mean / p95 | 0.004 / 0.009 m | 0.005 / 0.018 m |
| Stitches across levels | 0 (no road passes under another) | 18 |
| Lanelet2 routing graph errors | 0 | 0 |

The builder finds these roads at the right height but lays their lanes out wrong: the streets have parking strips, which look exactly like lanes in a point cloud (see below). At lane level Town03 gets 57.2 % road recall within 0.5 m and 32.4 % built lanes matching, Town05 50.3 % and 45.2 %; junction movements 162 / 228 and 261 / 268.

Where the misses are:

- Parking strips. Town03's 23 m streets are four lanes with 4.6 m strips on each side, its 16 m streets two lanes with 4.5 m strips; Town05's 16 m streets are four lanes. The strips are flat and level with the lanes, so a 16 m road gets five lanes of 3.2 m and a 23 m road seven, misplaced against CARLA's. One-way streets (Town03's 10.5 m roads) are built two-way.
- Raised medians 2 m wide leave a hole in the road surface, and the skeleton runs around it on both sides, so the road is cut at each end (Town03, Town05).
- A plaza at road level. Town05's central square has no curb against the streets around it, so it joins the road and the junctions around it become one large junction area.

## Limits

- Lanes come from the road's width because the cloud has no paint. Lane count and directions are inferred; one-way roads, parking strips, turn pockets and lane lines are missing. Streets with parking strips get the wrong lane layout.
- A road needs a curb. Roads that run into terrain at the same height without one, such as Town04's highway and Town07's rural roads, are not separated from the ground around them; on those towns the builder finds almost no road.
- A level area joined to the road without a curb (a plaza, a car park entrance) becomes part of the road. CARLA's own `HDMaps/Town01.pcd` differs from the `autoware-contents` copy: in one block an area level with the street, with no curb, joins the road, and Town01 built from it gets 61.6 % road recall instead of 98.7 %.
- No stop lines, traffic lights or speed limits in the map yet.
