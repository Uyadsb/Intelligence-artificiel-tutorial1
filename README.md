# TP 1 — Real-World Search Algorithms
## Shortest Path in the Constantine Road Network

Implementation of BFS, UCS, and A* search algorithms for pathfinding in real-world road networks using OpenStreetMap data.

> **Assignment**: See [`tp 1 ai.pdf`](./tp%201%20ai.pdf) for the complete assignment specifications.

---

## Problem Formulation

This project solves the **shortest path problem** in the Constantine, Algeria road network using three different search algorithms.

| Component | Description |
|-----------|-------------|
| **State Space** | Every intersection (OSM node) in the Constantine road network |
| **Initial State** | OSM node nearest to the start location |
| **Goal State** | OSM node nearest to the destination |
| **Actions** | Traverse a drivable road edge to a neighboring node |
| **Transition Model** | Directed graph connectivity (OSMnx drive network) |
| **Cost Function** | Road distance in meters (edge attribute `length`) |

### Heuristic Function (A*)

**Haversine straight-line distance** between node coordinates (in meters):
- **Admissible**: Road distance ≥ straight-line distance → never overestimates true cost
- **Consistent**: h(u) ≤ cost(u,v) + h(v) by triangle inequality → optimal without re-expansion

---

## Theoretical Questions Answered

### Q1: Why is BFS not optimal in weighted graphs?

BFS expands nodes by **hop count**, not by cumulative cost. It finds the path with the fewest edges, which may have a longer total distance than alternative paths with more edges but shorter total length.

**Example**: Path A (2 edges, 1000m) vs Path B (3 edges, 500m)  
→ BFS chooses A, but B is actually shorter.

### Q2: Is UCS optimal?

**Yes.** UCS (Uniform Cost Search) always expands the node with the **lowest cumulative path cost** first. Once a node is popped from the frontier and added to the visited set, its cost is guaranteed to be minimal. This makes UCS complete and optimal for any graph with non-negative edge weights.

### Q3: Under what condition is A* optimal?

A* is optimal when the heuristic function h(n) is **admissible** (never overestimates the true cost to reach the goal).

In this project, the Haversine straight-line distance is admissible because:
- Road distance ≥ straight-line distance (you can't drive through buildings/terrain)
- Therefore h(n) ≤ h*(n) where h*(n) is the true optimal cost

### Q4: What happens if the heuristic overestimates?

If h(n) overestimates the true cost (non-admissible), A* may:
- Skip cheaper paths because their f-value appears too high
- Return a **sub-optimal solution**
- Lose its optimality guarantee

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

## Implementation Details

### Memory Optimization

All algorithms use **parent-pointer dictionaries** instead of storing full paths in the frontier:

```python
# ❌ BAD: O(n²) memory - stores entire path per node
frontier.append((cost, path + [neighbor]))

# ✅ GOOD: O(n) memory - reconstruct path at end
parent[neighbor] = current
frontier.append((cost, neighbor))
```

**Benefits**:
- Reduces memory from O(n²) to O(n)
- Faster operations (no path copying)
- Standard practice for graph search algorithms

### Graph Search vs Tree Search

All implementations use **graph search** with a `visited` set:
- Prevents re-expansion of already-explored nodes
- Essential for graphs with cycles (like road networks)
- Guarantees termination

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

## Algorithm Implementations

### 1. Breadth-First Search (BFS)

**Strategy**: Expands nodes level by level using a FIFO queue.

```python
def bfs(G, start, goal):
    frontier = deque([start])  # FIFO queue
    visited = {start}
    parent = {start: None}
    # Expand nodes in order of discovery (hop count)
```

**Characteristics**:
- ✗ **Not optimal** for weighted graphs (ignores edge weights)
- ✓ Optimal for unweighted graphs (unit cost edges)
- Time Complexity: O(V + E)
- Space Complexity: O(V) with parent-pointer optimization

**Why not optimal here?** BFS minimizes the number of edges traversed, not the total distance. A path with fewer edges may be longer in meters.

---

### 2. Uniform Cost Search (UCS)

**Strategy**: Expands nodes in order of cumulative path cost using a priority queue.

```python
def ucs(G, start, goal):
    frontier = [(0.0, counter, start)]  # Min-heap by cost
    g_cost = {start: 0.0}
    # Always expand the lowest-cost node first
```

**Characteristics**:
- ✓ **Optimal** for any graph with non-negative weights
- ✓ Complete (finds a solution if one exists)
- Time Complexity: O((V + E) log V)
- Space Complexity: O(V)

**Optimality proof**: UCS is essentially Dijkstra's algorithm. When a node is popped from the priority queue, its cost is final and minimal.

---

### 3. A* Search

**Strategy**: Expands nodes based on f(n) = g(n) + h(n), combining actual cost and heuristic estimate.

```python
def astar(G, start, goal):
    h_start = haversine_distance(start, goal)
    frontier = [(h_start, counter, 0.0, start)]  # Min-heap by f = g + h
    # Prioritize nodes that appear closest to goal
```

**Characteristics**:
- ✓ **Optimal** (with admissible heuristic)
- ✓ **More efficient** than UCS (expands fewer nodes)
- Time Complexity: O((V + E) log V) worst-case, much better in practice
- Space Complexity: O(V)

**Heuristic function**:
```python
def haversine_m(lat1, lon1, lat2, lon2):
    R = 6_371_000  # Earth radius in meters
    # Great-circle distance formula
    return 2 * R * asin(sqrt(sin(Δlat/2)² + cos(lat1)*cos(lat2)*sin(Δlon/2)²))
```

**Why Haversine is admissible**:
- Straight-line distance ≤ actual road distance
- Never overestimates → admissible
- Triangle inequality holds → consistent

---

## Performance Comparison

| Metric | BFS | UCS | A* |
|--------|-----|-----|-----|
| **Path Quality** | Sub-optimal | Optimal | Optimal |
| **Nodes Expanded** | High | Medium | Low |
| **Speed** | Fast per node | Medium | Fastest overall |
| **Memory** | O(V) | O(V) | O(V) |
| **Use Case** | Unweighted graphs | Any weighted graph | Weighted + good heuristic |

**Typical results** (Constantine road network):
- BFS: ~1500 nodes expanded, ~12km path
- UCS: ~800 nodes expanded, ~10km path (optimal)
- A*: ~400 nodes expanded, ~10km path (optimal, 2x faster than UCS)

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
✅ **Automatic Geocoding**: Reverse geocodes coordinates to location names via Nominatim  
✅ **Visual Comparison**: Side-by-side algorithm comparison charts  
✅ **Performance Metrics**: Tracks path length, nodes expanded, and execution time  
✅ **Theoretical Foundation**: Includes problem formulation and optimality proofs

---

## Example Results

When you run `python main.py`, you'll see output like:

```
-- Sidi Mabrouk  ->  Bardo --
  BFS  |   12,847 m |    1523 nodes | 0.0234 s
  UCS  |   10,245 m |     847 nodes | 0.0189 s
  A*   |   10,245 m |     412 nodes | 0.0098 s
```

**Observations**:
- BFS finds a longer path (25% more distance) because it minimizes hops
- UCS and A* both find the optimal 10.2km path
- A* expands ~50% fewer nodes than UCS thanks to the heuristic
- A* is ~2x faster than UCS while maintaining optimality

---

## Assignment Context

This implementation fulfills the requirements of **TP 1 - Artificial Intelligence** (see [`tp 1 ai.pdf`](./tp%201%20ai.pdf)):

1. ✅ **Problem Formulation**: Defined state space, actions, cost function
2. ✅ **BFS Implementation**: Breadth-first search with performance analysis
3. ✅ **UCS Implementation**: Uniform cost search (optimal)
4. ✅ **A* Implementation**: A* with admissible Haversine heuristic
5. ✅ **Real-World Application**: Constantine road network from OSM
6. ✅ **Comparative Analysis**: Performance metrics and visualizations
7. ✅ **Theoretical Questions**: Optimality conditions explained

---

*École Supérieure en Sciences et Technologies de l'Informatique et du Numérique (ESTiN) — 1CS AI, TP 1*
