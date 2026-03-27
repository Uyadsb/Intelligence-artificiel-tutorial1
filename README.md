# TP 1 — Real-World Search Algorithms
## Shortest Path in the Constantine Road Network

Implementation of BFS, UCS, and A* search algorithms for pathfinding in real-world road networks using OpenStreetMap data.

---

## Project Structure

```
tp1/
├── bfs.py       ← Breadth-First Search implementation
├── ucs.py       ← Uniform Cost Search implementation  
├── astar.py     ← A* Search with Haversine heuristic
├── main.py      ← Main script: downloads graph, runs experiments, generates visualizations
├── output/      ← Generated PNG visualizations (auto-created by location pairs)
├── cache/       ← OSMnx cache directory (auto-created)
└── README.md
```

---

## Installation

```bash
pip install osmnx networkx matplotlib
```

> Python ≥ 3.9 recommended.

---

## Usage

```bash
python main.py
```

That's it. The script will:
1. Download the **Constantine, Algeria** drive network from OpenStreetMap via OSMnx.
2. Run **BFS**, **UCS** and **A\*** on **5 city pairs**.
3. Save individual path PNGs and side-by-side comparison PNGs to `output/`.
4. Print a formatted results table to stdout.

---

## Module API

Each module exposes a single function with a **unified interface**:

```python
from bfs   import bfs
from ucs   import ucs
from astar import astar

result = bfs(G, start_node, goal_node)   # same signature for ucs / astar

# result is a dict:
# {
#   "path"          : [node_id, ...],   # empty list if no path found
#   "path_length_m" : float,            # total road distance in metres
#   "nodes_expanded": int,              # frontier pops
#   "time_s"        : float,            # wall-clock seconds
# }
```

You can import and use any algorithm independently:

```python
import osmnx as ox
from ucs import ucs

G = ox.graph_from_place("Constantine, Algeria", network_type="drive")

# nearest_nodes(G, X, Y) — X = longitude, Y = latitude
start = ox.distance.nearest_nodes(G, 6.6147, 36.3650)
goal  = ox.distance.nearest_nodes(G, 6.6916, 36.2659)

r = ucs(G, start, goal)
print(r["path_length_m"], "metres")
```

---

## Algorithm Notes

| Algorithm | Optimal? | Why |
|-----------|----------|-----|
| BFS       | ✗ (weighted graphs) | Ignores edge weights — minimises hops, not distance |
| UCS       | ✓ | Expands lowest cumulative cost first (Dijkstra-style) |
| A\*       | ✓ (admissible h) | f = g + h; Haversine h is admissible & consistent |

### Heuristic (A\*)
Haversine straight-line distance in metres.
- **Admissible**: road distance ≥ straight-line distance → h never overestimates.  
- **Consistent**: h(u) ≤ cost(u,v) + h(v) by the triangle inequality → optimal without re-expansion.

---

## Test Cases

The script automatically selects **5 random node pairs** across Constantine and performs reverse geocoding via Nominatim to generate human-readable location names. Each run produces different pairs for varied testing.

---

## Output

For each location pair tested, the script creates a dedicated folder with:
- `BFS.png` — BFS path visualization
- `UCS.png` — UCS path visualization  
- `Astar.png` — A* path visualization
- `COMPARE.png` — side-by-side comparison of all three algorithms

Example output structure:
```
output/
  ├── Sidi_Mabrouk_to_Bardo/
  │   ├── BFS.png
  │   ├── UCS.png
  │   ├── Astar.png
  │   └── COMPARE.png
  └── [other location pairs]/
```

---

## Features

✅ **Real OSM Data**: Downloads actual Constantine road network via OSMnx  
✅ **Memory Optimized**: Uses parent-pointer dictionaries (O(n) instead of O(n²))  
✅ **Automatic Geocoding**: Reverse geocodes coordinates to location names  
✅ **Visual Comparison**: Side-by-side algorithm comparison charts  
✅ **Performance Metrics**: Tracks path length, nodes expanded, and execution time  

---

*École Supérieure en Sciences et Technologies de l'Informatique et du Numérique (ESTiN) — 1CS AI, TP 1*
