# Floor plan → robot map

`floorplan.svg` is the architect's plan (CAD export, **scale 1:100**). `generate_map.py` turns it into a metric map for path planning and localisation.

```bash
python3 generate_map.py                      # robot radius 0.15 m, 2 cm grid
python3 generate_map.py --robot-radius 0.20  # bigger safety margin
python3 generate_map.py --no-furniture       # ignore tables, chairs, kitchen
```

The script needs only `numpy` and `Pillow`. It reads `floorplan.svg` but never changes it. (The only script that does is `scan_overlay.py --install`, which adds one layer; see "Correcting the plan with the robot's sensor".) Every run writes all outputs again and updates the room table in this README.

## Outputs

| File | Content |
|---|---|
| `floorplan_map.svg` | The original drawing plus layers `ROBOT 1…6`: floor area, drivable area, keep-out zones, 1 m grid with axes, room labels with clear dimensions, legend. The electrical setting-out layers (pink lines and dimensions) are hidden but still in the file. |
| `floorplan_map.png` | Preview of the SVG. Written only if Inkscape is installed (see below). |
| `map/occupancy.pgm` + `.yaml` | Occupancy grid in ROS `map_server` format. 0 = wall or furniture, 254 = free, 205 = outside the building. |
| `map/drivable.png` | 255 where the robot **centre** may be: free floor, at least the robot radius away from walls and furniture, connected to the open office. Plan paths on this image and treat the robot as a point. |
| `map/rooms.png` | Room id per cell (pixel value 1…9, 0 = none). |
| `map/map.json` | Frame definition, scale, rooms (areas, clear width and depth, where they were measured, bounding box, centroid), keep-out polygons, landmarks, and the CRC of the `floorplan.svg` it was made from (`source_crc`: the navigation editor sees from it that the plan has changed). |

## Correcting the plan with the robot's sensor

Furniture gets moved and the architect's plan is not always right. The robot can record what its distance sensor sees while it drives, and `scan_overlay.py` lays these points over the plan, so the drawing can be corrected where it differs.

```bash
python3 scan_overlay.py --install     # once: adds the layer "ROBOT SCAN" to floorplan.svg
python3 scan_overlay.py               # after new recordings: updates the overlay
```

1. **Record.** In the Robot tab of the voice assistant, page *Service*: *Start recording*, drive the robot, *Stop recording* (`../../AIHub/Readme.md`, section 4.5). The files go to `recordings/`.
2. **Update the overlay.** Run `python3 scan_overlay.py`, or press *Update plan overlay* in the Robot tab. It combines all recordings and prints the places where plan and sensor disagree. To only look at it, the navigation editor shows the same picture over the plan (toolbar button *Recordings*), without any command.
3. **Correct the plan.** Open `floorplan.svg` in Inkscape. The locked layer **ROBOT SCAN** on top shows the points in the right place; move or redraw the furniture underneath. The layer links the picture `map/scan_overlay.png`, so it is up to date whenever the drawing is opened. Hide the layer with the eye symbol when it is in the way.
4. **Regenerate the map**: start the navigation editor (or switch back to it). It sees the changed `floorplan.svg` and makes the map again (`generate_map.py`). Check the paths and the guide walls there, export, and upload the map to the robot.

| Colour | Meaning |
|---|---|
| red | Seen at wall height (10 cm above the floor and more). Pale: one recording saw it and another one looked past that place, so it was moved meanwhile. |
| orange | Low objects, 4 to 10 cm high. |
| magenta | **Unknown:** something stands where the plan shows free floor, more than 15 cm away from anything drawn. |
| blue | **Seen through:** the plan shows a wall or furniture there, but the sensor looked through it. |
| grey line | The way of the robot. |

| File | Content |
|---|---|
| `map/scan_overlay.png` | Transparent picture with the size of the map grid (2 cm per pixel), shown by the layer in `floorplan.svg`. |
| `map/scan_preview.png` | The same on top of `floorplan_map.png`, to look at without Inkscape. |
| `map/scan_report.json` | The unknown and seen-through places: position in map metres, size, room. |

What to keep in mind:

- **The points are only as good as the robot's position.** They are placed where the robot believed it was: within a few centimetres near the homebase, 20 to 30 cm off after 10 to 15 m. Put the robot exactly on the homebase before recording, and use `--max-drive 8` to take only the first metres of every recording. A wall that appears shifted or rotated as a whole is drift, not a wrong plan.
- **Several recordings are better than one.** What moved between two recordings (chairs) turns pale; what stays is probably fixed.
- **The sensor sits low** and looks only about 22° upwards. It sees table and chair legs, cabinets, sofas and walls, not table tops. Tables are therefore normally "seen through".
- **"Seen through" needs something behind.** The sensor can only prove that a place is empty if it saw something further along the same ray, within its range of about 3.5 m.
- **The robot never changes the plan.** The overlay is a help for drawing; `generate_map.py` ignores the layer, and it is hidden in `floorplan_map.svg`.
- A recording made while the robot had another map is skipped, because the homebase may have been somewhere else (`--force` uses it anyway). `--uninstall` removes the layer from `floorplan.svg`.

`python3 scan_overlay_test.py` tests the script with made-up recordings: a robot with a perfect position drives the paths through a world with an extra box and a missing piece of the plan; the box must come out as unknown, the missing piece as seen through, and nothing else.

## Guide surfaces: correcting the position while driving

The idea: the distance sensor corrects the robot's position continuously while it drives, but only against
**guides**, known and stable surfaces of the plan (walls, fixed furniture with a flat face). Everything
else the sensor sees (chairs, table legs, bins, people) is ignored. The robot does this while it drives
(firmware v0.7, `../src/guide_fix.h`).

**Everything is done in the navigation editor** (see "Navigation editor" below, and the step-by-step guide
in `../README.md`, "Marking the guide walls"): it suggests the guides from the plan, shows them on the map,
switches them on and off, lets you draw your own, shows the sensor recordings, replays them with the
guides, and exports the switched-on ones as `GUIDE` lines of `nav.txt` (format below). When
`floorplan.svg` changes, it makes the map again and suggests the guides again, keeping your choices.

**The suggestion** takes every straight wall face of at least 0.4 m that faces a room (slightly slanted
facade walls included, also the short sections beside doors and at pillars) and switches it on, unless drawn furniture stands between it and the drivable area:
those pieces are listed switched off (grey). Door openings drawn as dashed lines are left out. Where furniture hides parts of a longer wall, visible parts
from 0.6 m are taken. Furniture faces from 1 m are listed switched off (orange). Faces under 0.4 m are left
out because the robot uses no shorter lines (`LINE_MIN_LEN_M`): accepting shorter ones made the position
worse in the simulation. A guide corrects the position only at right angles to its face. Its ends are not
used as marks, so a short section helps most where it crosses the driving direction. Then:

- switch **off** walls that are glass, have radiators, shelves or pictures standing out, or are usually hidden by things not in the plan;
- switch **on** fixed furniture with a straight face reaching down to the sensor height (kitchen plinths, built-in cabinets);
- draw guides where the plan has no face for them, on the **visible** face (for a kitchen run, the plinth under the worktop, not the worktop edge).

**`guides.json`** holds all suggested and drawn guides (map frame, metres), one per line: `use` (on or
off), `kind` (`wall`, `furniture` or `custom` = drawn or moved by hand), the ends `x1 y1 x2 y2`, the unit normal `nx ny`
pointing into the room, and `blocked` (hidden by furniture).
`from` is the original face of a suggested guide whose ends were moved; it is not suggested again. `plan` names the `floorplan.svg` and map the
suggestion was made from; when they change, the editor suggests again and carries `use` over to every
face that is still there (same side, less than 6 cm away, overlapping by half). The file can still be
edited by hand while the editor is closed.

**The same steps on the command line** (`guide_replay.py`; the editor uses its functions):

```bash
python3 guide_replay.py --suggest     # propose guides from the plan -> guides.json, map/guides.png
python3 guide_replay.py --show        # draw guides.json into map/guides.png
python3 guide_replay.py               # replay all recordings in recordings/ with these guides
python3 guide_replay.py --range 3.5 recordings/tof_20261207_101500.jsonl
```

An existing `guides.json` is never overwritten by `--suggest` (it writes `guides_suggested.json`), unless
`--overwrite` is given (this forgets the choices; the editor's *Reset…* does the same, with undo).

**What the replay does** (each third of a second): the wall-height points of the last 0.6 m of driving
(10 to 60 cm above the floor, up to `--range`, default 2.5 m) are searched for straight lines (RANSAC,
at least 0.4 m, no gap over 25 cm). Each line is matched to a guide that is parallel, seen from the room
side, and near where the guide should be; lines with no guide or with two possible guides are dropped.
The matched lines give a small correction of x, y and heading. The heading is corrected only from lines of at least 0.8 m, seen while the robot turned less than 5°, and once per 0.6 m of driving; other lines correct only the distance to their guide (`HEADING_*`, `TURN_MAX_DEG`; firmware v0.8.6). The counters `heading_short`, `heading_turning` and `heading_seen` in `map/guide_report.json` say how often a line was kept from turning the pose. The distance allowed between line and guide
starts at 15 cm and grows while no guide is seen, because the odometry drifts meanwhile.

**Output.** In the editor (*Test with recordings*): the measured way (grey dashed), the corrected way
(black) and the matched points (cyan) on the map, and per recording how often the position was corrected,
the longest stretch without a guide, the correction at the end, and how far the wall points lie from the
guides without and with the correction (no ground truth needed: a better pose puts the walls where they
are drawn). `guide_replay.py` prints more counters (lines found and matched, ambiguous, rejected fits)
and writes `map/guide_replay.png` (recorded track grey, corrected green, matched points magenta) and
`map/guide_report.json`.

**What the simulation shows** (`python3 guide_replay_test.py`: drives of 50 to 60 m through the plan with
chair legs, bins and a moved sideboard, odometry drifting about 1.5 m):

- The mean position error drops from 0.78 m to 0.10 m in this test. Over 12 other random drives it drops from 0.58 m to 0.12 m, and to 0.17 m if only walls from 1 m are used: short sections shorten the longest stretch without a guide from about 17 m to 10 m.
- Up to 1.5 m after a match the error across the way is about 4 cm, along the way about 6 cm. A side wall cannot tell how far the robot has driven; only crossing surfaces (corners, door jambs, a wall ahead) can.
- The sensor looks forward with a 45° field of view, so a wall 1 m to the side only comes into view about 2.4 m ahead, at a flat angle. Along many paths through open rooms no guide is in view for 15 m and more; there the odometry alone carries the pose.

Whether the real sensor delivers clean enough lines at 2 to 3.5 m and at flat angles is what the real
recordings must show: record a few drives along corridors and walls, press *Test with recordings* in the
editor, or run `guide_replay.py` and compare `--range 2.5` with `--range 3.5`. The constants at the top of `guide_replay.py` and in `../src/guide_fix.h`
belong together: change both, so the replay keeps showing what the robot does.

## Navigation editor: homebase, locations and paths

```bash
python3 nav_editor.py                 # opens nav_project.json if it exists
python3 nav_editor.py other.json
```

The editor needs Python 3 with Tkinter (`sudo apt install python3-tk` if it is missing), numpy and Pillow. It makes the files in `map/` itself (with `generate_map.py`) when they are missing or older than `floorplan.svg`: at the start, when you switch back to it after saving the plan in Inkscape, or with *File, Make the map again from floorplan.svg*. The Robot tab of the AI hub starts it with *Open editor*. On Linux, Tkinter and Pillow come from the system packages; `ImageTk` is not needed.

### What you define

- **Homebase:** where the robot starts and charges, and the direction it faces there. Its pose defines the robot's odometry frame, so set it to match the real homebase as closely as you can.
- **Locations:** named places such as *Kitchen* or *Living room*. Each has an optional heading: the direction the robot should face on arrival. A caption may be 1 to 15 bytes long (umlauts count as 2).
- **Paths:** drivable connections between two locations, or between a location and the homebase. A path can be driven in both directions. Together the paths form a graph, and the robot drives the shortest chain of paths to its goal. You don't need a path between every pair of locations; connect neighbours (home – office – kitchen – living room) and the robot combines them.

### Tools (toolbar or keyboard)

| Tool | Key | How |
|---|---|---|
| Select / edit | S | Drag locations or the bend points of the selected path. Double-click a path to add a bend point. Right-click for rename, heading, re-plan, straighten and delete. Drag empty space to pan; the mouse wheel zooms. |
| Set homebase | H | Press at the homebase and drag in the direction the robot faces. |
| Add location | W | Press at the spot, optionally drag to give an arrival heading, then type the caption. |
| Draw path | D | Click a start location, then points along the way, then the end location. Backspace removes the last point; Esc cancels. |
| Auto path | A | Click a start location, then an end location. The editor plans a path on the drivable area that stays near the middle of passages, then straightens it. |
| Draw guide wall | G | Press on one end of a fixed, straight face and drag along it to the other end. The arrow shows the room side (the side with more drivable floor); right-click → *Flip the room side* if it is wrong. Clicking a guide wall selects it, and its end points can be dragged as in Select. Hold Shift to start a new wall on an end point of the selected one. |
| Measure | M | Click, or press Space, to set the origin at the mouse pointer. The distance from there is shown while you move the mouse. Esc or a right-click ends measuring and returns to Select. |

The selected location is drawn larger with a yellow ring. On a selected path the active bend point is a large yellow square, and both end locations are circled.

The editor switches to **Select** on its own when you press an existing item in another tool, as long as that press can't mean something else there:

- **Add location:** pressing an existing location selects it, so you can drag it right away.
- **Set homebase:** the same, except on the homebase itself, which you can still press and drag to change its heading.
- **Draw path and Auto path:** clicking a location still starts or ends a path. Dragging it moves it in Select. Clicking a path selects it, unless you are in the middle of drawing one.

Path lines never switch the tool in Add location or Set homebase, so you can still place a location on a path.

**Measuring.** The field at the right of the status bar shows lengths in cm: of the selected guide wall or path (on a bend point also the two segments beside it), of the line being drawn, and the distance from the origin with its x and y parts. While you draw or measure, the length also stands beside the mouse pointer. Space sets an origin in the other tools too, unless a guide wall is selected: there Space switches the wall on or off. Esc, a right-click or changing the tool ends measuring.

Other keys: Ctrl+Z / Ctrl+Y undo and redo, Del deletes the selection, Space switches the selected guide wall on or off, 0 fits the building to the window (as at the start; it stays fitted when the window size changes, until you zoom or pan), + and − zoom. Ctrl+S saves, Ctrl+E exports.

- **Guide walls:** the toolbar button *Guide walls* shows them: teal = switched on (arrow to the room side, number), orange dashed = switched off, grey dashed = hidden behind drawn furniture, violet = new since the floor plan changed. Click one to select it; double-click it (or its entry in the list *Guide walls*, or press Space) to switch it on or off; right-click for more. Drag the round end points of the selected one to move them: near the wall's own line an end slides along it, farther away it moves freely. *Reset…* suggests them again and forgets the choices. The *View* menu can hide the switched-off ones.
- **Doors:** brown lines with their swing, `D` and a number. They are found in the plan by the swing arc and the open leaf, and are selected and switched like guide walls. Right-click: *Stop distance*, *Spoken name*, *Door opener*. See "Doors" in `../README.md`.
- **Recordings:** the toolbar button *Recordings* lays the sensor recordings of `recordings/` over the plan, in the colours of "Correcting the plan with the robot's sensor". *Test with recordings* (under the guide list) replays them with the switched-on guide walls; see "Guide surfaces" above. Only recordings made with the map that is on the robot now are used (*View, Recordings: also those made with another map* takes the others too).

- **Exact positions:** right-click a location, the homebase or a path point → *Set position…*, or use the *Position…* button under the location list. Either type map coordinates (metres), or type the distance you measured in the room with a tape measure from the point to the nearest wall or furniture: to the left or right, and below or above in the plan. Fill at most one per axis; for example, 120 cm to the left wall and 80 cm to the wall below. The *plan now* column shows the current distances in the plan, which is useful for checking a spot without moving it. The distance is measured straight along the plan axes from where the point is now, so drag it roughly into place first, and correct the floor plan first if the wall or furniture you measure from is drawn in the wrong place. Undo works as usual.
- **Colours:** path segments that leave the drivable area are red and dashed. The **Check** panel lists all problems, and **Test a route** shows the route the robot would take between two locations, with its length.
- **Status bar:** shows the cursor position in map metres and in the homebase frame (mm), plus the room under the cursor.

### Files

| File | Content |
|---|---|
| `nav_project.json` | The editor project: homebase, locations and paths in **map** coordinates (metres, degrees). Commit this file. |
| `guides.json` | All guide walls (suggested and drawn, on and off) and the doors, map frame. Saved with the project (Ctrl+S) and on export. Commit this file. |
| `nav/nav.txt` | **Export for the robot** (File → Export for robot): the graph and the switched-on guide walls, in the **homebase frame**, millimetres. |
| `nav/grid.bin` | Export for the robot: a 10 cm drivable grid, 6.6 KB. |

### Strategy on the robot

The firmware's pose comes from odometry and the gyro, in a frame anchored at the homebase. The export already uses that frame, so the robot never has to convert coordinates to follow a route:

1. Load `nav.txt` into a `NavGraph` (`src/nav_map.h`) once at boot, about 11 KB of RAM.
2. For "go to Kitchen", start at the point of the paths nearest to the robot and find the shortest chain of paths with Dijkstra (`navRouteFromPose()`).
3. Join the path polylines and resample them into breadcrumbs 50 mm apart, the same as a taught route.
4. Drive the breadcrumbs with the existing pure-pursuit follower, with obstacle and stairs stops and scan-based pose correction at locations.

`grid.bin` is not needed for driving. It lets the robot check whether a pose is plausible, for example after manual driving, or plan a detour later. `MAPPOSE` in `nav.txt` places the homebase frame on the grid.

The map gets to the robot from the **Robot tab** of the voice assistant (`../../AIHub/Readme.md`, section 4.5): *Upload map to robot* sends `nav.txt` and `grid.bin`, and the tab shows the robot on this floor plan. It reads the exported files, so export again after every change; the tab notices a new export by itself. See `../README.md`, "Driving by the map", for what the robot does with it.

**Junctions.** A location named `wp` plus a number (`wp1`, `wp12`) counts as a plain junction of the paths. The robot can still drive there, but the Robot tab draws it small, without its name, and leaves it out of the *Go to* list.

### `nav.txt` format (version 3)

A plain text file with one record per line. The robot parses it line by line with `sscanf`, so no JSON library is needed and the file can be read in small pieces.

```
NAV 3                                      2 if there are no DOOR lines
MAPPOSE <x_mm> <y_mm> <heading_deg>        homebase pose in the map frame (for grid.bin and display)
NODE <id> <x_mm> <y_mm> <heading_deg|-> <name>
EDGE <id> <from_id> <to_id> <n>            followed by n lines:
V <x_mm> <y_mm>                            polyline, from and to locations included
GRID grid.bin                              optional
GUIDE <x1> <y1> <x2> <y2> <nx> <ny>       guide surface: visible face of a wall from (x1, y1) to (x2, y2),
                                           (nx, ny) = unit normal pointing into the room
DOOR <x1> <y1> <x2> <y2> <nx> <ny> <stop_mm> <opener>|<name>|<room>|<room>
                                           closed door leaf from the hinge (x1, y1) to (x2, y2), (nx, ny) = the side
                                           it swings to, waiting distance. The rest is for the hub only (may be empty):
                                           device in skills.yaml, spoken name, room on the swing side, room behind
END
```

- **Frame:** all `NODE` and `V` coordinates are in the homebase frame: x = the direction the robot faces on the homebase, y = to its left, headings counter-clockwise.
- **Nodes:** `NODE 0` is always `home` at `0 0 0`. Node ids run from 0 without gaps.
- **Names:** the name is the rest of the line, so it may contain spaces. Lines starting with `#` are comments (of any length).
- **Guides** (version 2): at least 10 cm long, the normal a unit vector at right angles to the face. Version 1 files (no `GUIDE` lines) are still read; `GUIDE` in a version 1 file is an error.
- **Doors** (version 3, firmware v0.8): the line is the face on the side the door swings to; the other face lies one leaf (5 cm) behind it. Stop distance 0 to 2000 mm, opener and name up to 24 bytes, rooms up to 32. The export writes version 2 while no door is switched on, so firmware v0.7 can still read it.
- **Limits** (defined once in `src/nav_limits.h`; the firmware and the editor both read that file, and the editor checks them): 32 nodes (home included), 50 edges, 1024 path vertices, names of up to 15 bytes, routes of up to 75 m (1500 breadcrumbs), 64 guide surfaces, 24 doors.

### `grid.bin` format

- **Header**, 16 bytes, little endian: `"NAVG"`, u16 version (1), u16 width, u16 height, u16 cell size in mm (100), u32 reserved.
- **Rows:** then `height` rows of ceil(width / 8) bytes.
  - Row 0 is the bottom row (map y = 0). Bit 0 of each byte is the leftmost cell.
  - A bit is 1 if at least half of that cell is drivable for the robot centre.
  - The grid is in the map frame. Use `navHomeToMap()` with `MAPPOSE` to look up an odometry pose; `navGridFree()` does this for you.

### Test

From the `PathFollower` folder:

```bash
g++ -std=gnu++17 -O1 -Wall -I src navtest.cpp -o navtest && ./navtest floorplan/nav
```

`python3 nav_model_test.py` tests the guide walls of the editor: carrying the choices over when the plan changes (a moved, a new and a removed face), `guides.json`, the check whether the map is older than `floorplan.svg`, and the export of guide walls that are not saved yet.

`navtest` runs fixed tests of the parser and the router: names with spaces, headings, both directions, the shortest route, buffer limits, disconnected nodes, guide surfaces (version 2, limits, normals), and thirteen broken files that must be rejected. With an export folder, it also loads `nav.txt` and `grid.bin`, plans a route between every pair of locations, and checks the start and goal, the 50 mm spacing, and that every breadcrumb is on a free grid cell.

## Editing the floor plan

Edit **`floorplan.svg`** in Inkscape, save it, and start the navigation editor (or switch back to it): it runs `generate_map.py` for you. `python3 generate_map.py` does the same by hand. Do not edit `floorplan_map.svg`: the next run overwrites it.

### Adding furniture (tables, cabinets, …)

1. In the Layers panel (Shift+Ctrl+L), select the layer **`_001_Einrichtung Neu`**. The script ignores objects in any other layer.
2. Draw the object with any tool: rectangle, circle/ellipse, line, polyline, polygon or path. Groups work too.
3. Make it **black**: a black outline (stroke `#000000`), or a black fill without an outline. Other colours are ignored, for example the purple electrical symbols in that layer.
   - **Outline only:** the outline is an obstacle. The robot cannot get inside it, so a closed outline still blocks the whole table.
   - **Black fill:** the whole area is marked occupied in `occupancy.pgm` as well.
4. Draw the object at real size. The plan is 1:100: 1 SVG unit (px) = 26.458 mm, so 1 m = 37.8 px. Inkscape's rulers and the X/Y/W/H fields in the toolbar show px. Alternatively, set the document's display units to mm (Document Properties); then 1 mm in Inkscape = 10 cm in reality.
5. Save, and start the navigation editor (or run `generate_map.py`).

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

If `inkscape` is on the `PATH`, or installed in its usual folder on Windows, the script also writes `floorplan_map.png`. Otherwise, export it by hand: open `floorplan_map.svg` → Export → PNG.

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
Robot radius 0.3 m, furniture is an obstacle. Total floor 360.5 m², drivable (centre) 159.7 m².

| id | Room | clear W × D (m) | floor m² | drivable (centre) m² |
|---|---|---|---|---|
| 1 | Open office | 11.22 × 6.78 | 91.0 | 36.7 |
| 2 | Meeting B4.02 | 5.28 × 5.28 | 27.8 | 12.6 |
| 3 | Meeting B4.03 | 5.16 × 5.28 | 27.1 | 12.0 |
| 4 | Corridor | 10.56 × 1.36 | 29.8 | 18.6 |
| 5 | Lift lobby | 2.38 × 3.46 | 9.1 | 6.1 |
| 6 | Storage (core) | 2.86 × 1.58 | 4.7 | 0.0 (not reachable) |
| 7 | WC / shower | 3.12 × 2.78 | 7.6 | 2.6 |
| 8 | Side room | 4.60 × 1.64 | 7.5 | 4.2 |
| 9 | Lounge / kitchen | 7.78 × 7.88 | 155.9 | 66.7 |
<!-- rooms-table:end -->

## How the drawing is read

- **Scale:** 1 SVG unit = 1 px at 96 dpi = 0.2646 mm on paper = **26.458 mm** in reality. This matches the plan's own dimensions to within one grid cell. For example, B4.02 is drawn as 235 + 60 + 235 cm = 5.30 m and measures 5.28 m.
- **Shapes:** paths (including arcs and curves), rectangles, circles, ellipses, lines, polylines and polygons. Transforms and styles inherited from groups are applied. Text is ignored.
- **Obstacles:** black lines in the layers `01_BVL` (walls), `01_SVL` (facade, stairs), `01_STL` (wall cuts), `KO-GIP-S`, and black straight lines in `01_SSVL` (glazing, door leaves, lifts). Black furniture in `_001_Einrichtung Neu` is a separate class, so `--no-furniture` can leave it out.
- **Not obstacles:** door swing arcs, and grey dashed lintel and beam lines. The lintel lines mark the door openings, so they are used as room boundaries.
- **Set by hand in `generate_map.py`:** the building envelope, which closes the exterior doors; the keep-out zones (staircase, lift shafts); the room seed points and names.
