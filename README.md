# StarDroid SC2-Style Pathfinding

A clean extraction of the pathfinding work from the StarDroid CN engine
(`engine-sync-wip`, versionName **1.9.81**, versionCode **553**, commit
`3f6b02a`). The package contains a small, reusable grid pathfinding library and
reference copies of the OpenBW-specific integration code.

See [`CHANGELOG.md`](CHANGELOG.md) for the latest engine-integration fix
(dense-group departure yielding, versionCode 553).

The implementation is **SC2-style**, meaning it uses the same family of
techniques as modern RTS pathing—group slots, flow fields/C fluxes, navmesh
regions, local yielding and deterministic watchdogs—not a port of Blizzard's
code and not a claim of identical SC2 behavior.

## Contents

```text
src/
  sc2_path.h        public C API
  sc2_path.cpp      A* + flow field implementation
tests/
  test_sc2_path.cpp host-side smoke/regression test
reference/
  order_move.inc    OpenBW host: movement watchdog, yielding, nudging
  cdt_navmesh.inc   OpenBW host: 32 px CDT navmesh and corridor routing
  pathfinder_find.inc host: global navmesh-first route selection
  pathfinder_short_path.inc host: same-region CDT-first route selection
  group_slots.inc   OpenBW host: formation slots and shared flow fields
  flow_caches_and_sc2_path.inc host: per-unit caches and sp_* flow-field use
  smoothing.inc     OpenBW host: footprint-validated string pulling
  line_fits.inc     OpenBW host: 8 px segment footprint validation
LICENSE             MIT license for the standalone module
NOTICE.md           provenance and OpenBW/StarCraft notices
```

The `.inc` files are excerpts, not compilation units. See
[`reference/README.md`](reference/README.md) and [`NOTICE.md`](NOTICE.md).

## What the standalone module provides

### 1. Per-unit grid A*

`sp_find_path()` performs 8-direction A* over a caller-owned walkable grid:

- binary min-heap open list;
- octile heuristic (`10/14`-style diagonal metric in floating point);
- **no diagonal corner cutting**: both orthogonal cells must be walkable;
- optional per-cell extra cost (`sp_grid_set_cost`, useful for ramps and
  terrain/crowd cost);
- optional line-of-sight string pulling (`smooth=true`);
- path length in world units, given `cell_size`;
- caller frees the result with `sp_path_free()`.

The A* path cost is computed as `step_cost * cost[neighbour]`; the heuristic is
admissible when cost multipliers are at least 1.

### 2. Radius-aware line of sight

`sp_line_walkable()` samples a segment and checks a circular footprint of
`radius_cells`. It is used by the string-pulling pass and can be reused for
placement or unit-radius checks. It is a sampled approximation, not an exact
polygon intersection test.

### 3. Group flow field

`sp_flow_build()` runs a reverse Dijkstra from the goal using integer
`10/14` costs:

- 8 directions;
- a **radius clearance** pass blocks cells whose disk contains an unwalkable
  cell;
- `dir[]` stores the next direction toward the goal;
- the goal cell itself has distance 0 and direction `-1`;
- unreachable cells have `INF` distance and `-1` direction.

`sp_flow_dir()` converts the stored direction index into a normalized `(dx,dy)`
vector. The standalone flow builder uses uniform step costs; per-cell `cost[]`
is currently used by A*, not by the flow builder.

### 4. Memory ownership

All state is in caller-owned structs; there is no global state, no hidden
allocator, no file access and no randomness.

- `sp_grid_init()` allocates grid arrays; `sp_grid_free()` releases them.
- `sp_find_path()` allocates `sp_path_t.cells`; `sp_path_free()` releases it.
- `sp_flow_build()` allocates `sp_flow_t.dist/dir`; `sp_flow_free()` releases
  them.
- The object pointers must not be reused after their free call.

## Build and test

The module is C-compatible source, but the included test uses C++17:

```sh
g++ -std=c++17 -O2 -Wall -Wextra -Wno-missing-field-initializers \
    -Isrc tests/test_sc2_path.cpp src/sc2_path.cpp -o test_sc2_path
./test_sc2_path
```

The test covers:

- A* around a wall with a gap;
- unreachable-goal failure;
- string pulling;
- flow-field goal distance and direction;
- radius-aware line-of-sight rejection;
- memory freeing.

The library can also be compiled as C11/C++ with a normal translation-unit
build; it has no external dependencies beyond the C standard library.

## API sketch

```cpp
#include "sc2_path.h"

sp_grid_t grid{};
sp_grid_init(&grid, width, height, 0.5f);
sp_grid_set_walkable(&grid, x, y, true);
sp_grid_set_cost(&grid, x, y, 1.5f);

sp_path_t path{};
if (sp_find_path(&grid, sx, sy, gx, gy, &path, true)) {
    // path.cells[i] == y * grid.w + x
    sp_path_free(&path);
}

sp_flow_t flow{};
if (sp_flow_build(&grid, gx, gy, 1.0f, &flow)) {
    float dx = 0, dy = 0;
    sp_flow_dir(&flow, x, y, &dx, &dy);
    sp_flow_free(&flow);
}
sp_grid_free(&grid);
```

## How the host engine uses these ideas

The StarDroid CN engine runs on an OpenBW-derived simulation and has a larger
pathing stack than the 376-line standalone module. The reference excerpts show
the four host-side layers.

### 1. Constrained triangulation (CDT) navmesh

`cn_cdt_build_mesh()` (`reference/cdt_navmesh.inc`) turns the 32 px walkable
tile grid into a triangulated navigation mesh:

- each walkable square cell is split into two triangles;
- cell boundaries are retained as constraints, so no route crosses an
  unwalkable cell;
- building footprints are removed from the walkability input before meshing;
- triangle adjacency is built explicitly from the grid;
- an A* search over triangle centers finds a corridor;
- shared-edge midpoints become corridor waypoints;
- the host's string-pulling pass tightens those waypoints with the real unit
  footprint.

The current implementation is a **per-cell constrained triangulation**, not a
general-purpose Delaunay triangulation of arbitrary polygon obstacles, and it
does not expose a generic funnel-simplification API. The mesh/A* buffers are
reused and the mesh is rebuilt when the map/game owner changes, the building
signature changes, or more than 600 simulation frames have passed.

`pathfinder_find()` uses this CDT route for all ground units—not just
same-region units—and falls back to the legacy region/contour pathfinder when
the CDT cannot produce a footprint-valid route.

### 2. Deterministic formation slots

`calc_group_move()` (`reference/group_slots.inc`) builds a non-overlapping grid
of destination slots:

- slot spacing is at least the largest selected unit footprint + 28 px margin;
- each group order gets its own slot set (a per-owner set caused one group to
  overwrite another group's candidates);
- units and slots are sorted by forward/lateral rank along the movement axis
  and paired by rank, so front units take far slots and lanes stay stable;
- ties are resolved by unit ID, where available, keeping assignment
  deterministic;
- a per-owner + per-target flow field shares the region-hop potential for the
  whole group, with a bounded field table.

##
