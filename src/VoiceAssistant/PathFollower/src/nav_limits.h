// Limits of the navigation data shared by the robot firmware (main.cpp, nav_map.h) and the
// floor-plan editor (floorplan/nav_model.py reads the NAV_* values from this file).
// Change them here only. Memory on the robot: about 40 bytes per location, 12 bytes per path, 8 bytes per
// path vertex, 24 bytes per guide surface.
#pragma once

#define NAV_MAX_NODES      32     // locations, homebase included (also the number of marks of a taught route)
#define NAV_MAX_EDGES      50     // paths between locations
#define NAV_MAX_VERTS      1024   // polyline vertices of all paths together
#define NAV_MAX_NAME_BYTES 15     // location names (UTF-8 bytes, without the terminating 0)
#define NAV_MAX_ROUTE_PTS  1500   // breadcrumbs of one route (50 mm apart: 75 m)
#define NAV_MAX_GUIDES     64     // guide surfaces (walls the position is corrected against while driving)
#define NAV_MAX_DOORS      24     // doors (guide surfaces while they are closed; the robot waits in front of them)
