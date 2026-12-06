# Floor plan → robot map

`floorplan.svg` is the architect's plan (CAD export, **scale 1:100**). `generate_map.py` turns it into a metric map for path planning and localisation.

```bash
python3 generate_map.py                      # robot radius 0.15 m, 2 cm grid
python3 generate_map.py --robot-radius 0.20  # bigger safety margin
python3 generate_map.py --no-furniture       # ignore tables, chairs, kitchen
```

The script needs only `numpy` and `Pillow`. It never changes `floorplan.svg`.

## Outputs

| File | Content |
|---|---|
| `floorplan_map.svg` | The original drawing plus layers `ROBOT 1…6`: floor area, drivable area, keep-out zones, 1 m grid with axes, room labels with clear dimensions, legend. The electrical setting-out layers (pink lines and dimensions) are hidden but still in the file. |
| `floorplan_map.png` | Preview of the SVG. |
| `map/occupancy.pgm` + `.yaml` | Occupancy grid in ROS `map_server` format. 0 = wall or furniture, 254 = free, 205 = outside the building. |
| `map/drivable.png` | 255 where the robot **centre** may be: free floor, at least the robot radius away from walls and furniture, connected to the open office. Plan paths on this image and treat the robot as a point. |
| `map/rooms.png` | Room id per cell (pixel value 1…9, 0 = none). |
| `map/map.json` | Frame definition, scale, rooms (areas, clear width and depth, where they were measured, bounding box, centroid), keep-out polygons, landmarks. |

## Coordinate frame

- **Units:** metres. The firmware works in mm, so multiply by 1000.
- **Origin (0, 0):** lower-left corner of the map grid. The red/green arrows in `floorplan_map.svg` mark it.
- **x:** to the right in the drawing, parallel to the long top facade.
- **y:** up in the drawing.
- **Heading θ:** counter-clockwise from +x. This frame is right-handed, like the robot frame (x forward, y left).
- **Grid cell of a point:** `col = floor(x / 0.02)`, `row = 1104 - floor(y / 0.02)`. Row 0 is the top row of the image.
- **SVG units to map:** `x = (u - 95) * 0.0264583`, `y = (1200.2756 - v) * 0.0264583`.

The firmware's pose is relative to the homebase. To put it on this map, measure where the homebase is and which way it faces, for example from one of the landmark corners in `map.json`, and store that as the map pose of the homebase. Then:

```
x_map = x0 + x_odo·cos θ0 − y_odo·sin θ0
y_map = y0 + x_odo·sin θ0 + y_odo·cos θ0
θ_map = θ0 + θ_odo
```

## Rooms (robot radius 0.15 m, furniture is an obstacle)

"Clear" is the wall-to-wall distance along the dimension line drawn in the SVG. For irregular rooms (the open office, the lounge and the corridor) it is the size at that line only. `map.json` gives the bounding box as well.

| id | Room | clear W × D | floor m² | drivable (centre) m² |
|---|---|---|---|---|
| 1 | Open office | 11.22 × 6.78 | 90.9 | 53.1 |
| 2 | Meeting B4.02 | 5.28 × 5.28 | 27.8 | 16.2 |
| 3 | Meeting B4.03 | 5.16 × 5.28 | 27.2 | 15.6 |
| 4 | Corridor | 10.56 × 1.36 | 29.7 | 23.5 |
| 5 | Lift lobby | 2.38 × 3.46 | 9.1 | 7.5 |
| 6 | Storage (core) | 3.12 × 1.58 | 4.8 | 0 (the open door leaf blocks the entrance) |
| 7 | WC / shower | 3.12 × 2.78 | 7.6 | 4.0 |
| 8 | Side room | 4.60 × 1.64 | 7.5 | 5.7 |
| 9 | Lounge / kitchen | 7.78 × 7.88 | 155.9 | 120.5 |

## How the drawing is read

- **Scale:** 1 SVG unit = 1 px at 96 dpi = 0.2646 mm on paper = **26.458 mm** in reality. This matches the plan's own dimensions to within one grid cell. For example, B4.02 is drawn as 235 + 60 + 235 cm = 5.30 m and measures 5.28 m.
- **Obstacles:** black lines in the layers `01_BVL` (walls), `01_SVL` (facade, stairs), `01_STL` (wall cuts), `KO-GIP-S`, and black straight lines in `01_SSVL` (glazing, door leaves, lifts). Black furniture in `_001_Einrichtung Neu` is a separate class, so `--no-furniture` can leave it out.
- **Not obstacles:** door swing arcs, and grey dashed lintel and beam lines. The lintel lines mark the door openings, so they are used as room boundaries.
- **Set by hand in `generate_map.py`:** the building envelope, which closes the exterior doors; the keep-out zones (staircase, lift shafts); the room seed points and names.
- **Furniture:** chairs and tables are drawn where the plan places them. If they move, change the plan or run with `--no-furniture`.
