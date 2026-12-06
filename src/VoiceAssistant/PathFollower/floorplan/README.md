# Floor plan → robot map

`floorplan.svg` is the architect's plan (CAD export, **scale 1:100**). `generate_map.py` turns it into a metric map for path planning and localisation.

```bash
python3 generate_map.py                      # robot radius 0.15 m, 2 cm grid
python3 generate_map.py --robot-radius 0.20  # bigger safety margin
python3 generate_map.py --no-furniture       # ignore tables, chairs, kitchen
```

The script needs only `numpy` and `Pillow`. It reads `floorplan.svg` but never changes it. Every run writes all outputs again and updates the room table in this README.

## Outputs

| File | Content |
|---|---|
| `floorplan_map.svg` | The original drawing plus layers `ROBOT 1…6`: floor area, drivable area, keep-out zones, 1 m grid with axes, room labels with clear dimensions, legend. The electrical setting-out layers (pink lines and dimensions) are hidden but still in the file. |
| `floorplan_map.png` | Preview of the SVG. Written only if Inkscape is installed (see below). |
| `map/occupancy.pgm` + `.yaml` | Occupancy grid in ROS `map_server` format. 0 = wall or furniture, 254 = free, 205 = outside the building. |
| `map/drivable.png` | 255 where the robot **centre** may be: free floor, at least the robot radius away from walls and furniture, connected to the open office. Plan paths on this image and treat the robot as a point. |
| `map/rooms.png` | Room id per cell (pixel value 1…9, 0 = none). |
| `map/map.json` | Frame definition, scale, rooms (areas, clear width and depth, where they were measured, bounding box, centroid), keep-out polygons, landmarks. |

## Editing the floor plan

Edit **`floorplan.svg`** in Inkscape, save it, and run `python3 generate_map.py`. Do not edit `floorplan_map.svg`: the next run overwrites it.

### Adding furniture (tables, cabinets, …)

1. In the Layers panel (Shift+Ctrl+L), select the layer **`_001_Einrichtung Neu`**. The script ignores objects in any other layer.
2. Draw the object with any tool: rectangle, circle/ellipse, line, polyline, polygon or path. Groups work too.
3. Make it **black**: a black outline (stroke `#000000`), or a black fill without an outline. Other colours are ignored, for example the purple electrical symbols in that layer.
   - **Outline only:** the outline is an obstacle. The robot cannot get inside it, so a closed outline still blocks the whole table.
   - **Black fill:** the whole area is marked occupied in `occupancy.pgm` as well.
4. Draw the object at real size. The plan is 1:100: 1 SVG unit (px) = 26.458 mm, so 1 m = 37.8 px. Inkscape's rulers and the X/Y/W/H fields in the toolbar show px. Alternatively, set the document's display units to mm (Document Properties); then 1 mm in Inkscape = 10 cm in reality.
5. Save and run `generate_map.py`.

To remove furniture, delete it. To keep it in the drawing without making it an obstacle, give it a non-black colour or hide its layer. Hidden objects (`display:none`) are ignored.

### Adding or changing walls

- Draw new walls as black lines or black shapes in the layer **`01_BVL`**.
- A black line blocks the robot, whatever its stroke width. Openings must be real gaps in the line.
- A **grey** line in the wall layers is treated as a lintel (the dashed line over a door). It splits rooms but does not block the robot.
- A new room needs a **seed point** in `ROOMS` at the top of `generate_map.py` (see below). Otherwise its floor is added to the room it is open to.

### Settings at the top of `generate_map.py`

These values are in SVG units (px of `floorplan.svg`). To read a position, hover the mouse in Inkscape and read the cursor coordinates in the status bar. Inkscape's y axis must point down for these numbers to match: in Inkscape preferences, *Interface → "Origin at upper left with y-axis pointing down"* (the default since Inkscape 1.0).

| Setting | Purpose |
|---|---|
| `ROOMS` | Name and one point inside each room. Add a line for a new room, change the text to rename one. The order sets the room ids. |
| `KEEPOUT` | Polygons the robot must never enter (staircase, lift shafts). Add one for anything else, for example a hidden step. |
| `ENVELOPE` | Outline of the building along the outer walls. Everything outside is "outside", even behind an open door. |
| `ENV_INNER` | Landmark corners written to `map.json`. |
| `FURNITURE_LAYER` | Name of the furniture layer. |
| `HIDE_LAYERS` | Drawing layers hidden in `floorplan_map.svg`. |

### Don't

- **Move, scale or rotate the whole drawing, or change the page size or viewBox.** The settings above and the map origin are fixed SVG coordinates and would no longer match. Adding, moving or deleting single objects is fine.
- **Rename the layers.** The script finds walls and furniture by layer name.

### Check the result

- Watch the console output. A line such as `note: "Meeting B4.02" is not reachable …` usually means new furniture blocks a doorway or passage.
- Look at `floorplan_map.png`, or at `floorplan_map.svg` in Inkscape. The darker green area is where the robot can drive.
- Commit `floorplan.svg` together with the regenerated files, so the map always matches the plan.

## Preview PNG

If `inkscape` is on the `PATH`, the script also writes `floorplan_map.png`. Otherwise, export it by hand: open `floorplan_map.svg` → Export → PNG.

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

## Rooms

"Clear" is the wall-to-wall distance along the dimension line drawn in the SVG. For irregular rooms (the open office, the lounge and the corridor) it is the size at that line only. `map.json` gives the bounding box as well. Storage (core) is not reachable because the open door leaf drawn in its doorway blocks the entrance.

<!-- rooms-table:begin (generated by generate_map.py, do not edit) -->
Robot radius 0.15 m, furniture is an obstacle. Total floor 360.5 m², drivable (centre) 246.2 m².

| id | Room | clear W × D (m) | floor m² | drivable (centre) m² |
|---|---|---|---|---|
| 1 | Open office | 11.22 × 6.78 | 90.8 | 53.1 |
| 2 | Meeting B4.02 | 5.28 × 5.28 | 27.8 | 16.2 |
| 3 | Meeting B4.03 | 5.16 × 5.28 | 27.1 | 15.6 |
| 4 | Corridor | 10.56 × 1.36 | 29.7 | 23.4 |
| 5 | Lift lobby | 2.38 × 3.46 | 9.1 | 7.5 |
| 6 | Storage (core) | 3.12 × 1.58 | 4.8 | 0.0 (not reachable) |
| 7 | WC / shower | 3.12 × 2.78 | 7.6 | 4.0 |
| 8 | Side room | 4.60 × 1.64 | 7.5 | 5.7 |
| 9 | Lounge / kitchen | 7.78 × 7.88 | 155.9 | 120.5 |
<!-- rooms-table:end -->

## How the drawing is read

- **Scale:** 1 SVG unit = 1 px at 96 dpi = 0.2646 mm on paper = **26.458 mm** in reality. This matches the plan's own dimensions to within one grid cell. For example, B4.02 is drawn as 235 + 60 + 235 cm = 5.30 m and measures 5.28 m.
- **Shapes:** paths (including arcs and curves), rectangles, circles, ellipses, lines, polylines and polygons. Transforms and styles inherited from groups are applied. Text is ignored.
- **Obstacles:** black lines in the layers `01_BVL` (walls), `01_SVL` (facade, stairs), `01_STL` (wall cuts), `KO-GIP-S`, and black straight lines in `01_SSVL` (glazing, door leaves, lifts). Black furniture in `_001_Einrichtung Neu` is a separate class, so `--no-furniture` can leave it out.
- **Not obstacles:** door swing arcs, and grey dashed lintel and beam lines. The lintel lines mark the door openings, so they are used as room boundaries.
- **Set by hand in `generate_map.py`:** the building envelope, which closes the exterior doors; the keep-out zones (staircase, lift shafts); the room seed points and names.
