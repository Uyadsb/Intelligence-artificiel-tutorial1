"""
astar.py — A* Search with Euclidean (straight-line) heuristic.

Heuristic h(n):
    Straight-line distance (metres) between node n and the goal node,
    computed from their (lat, lon) coordinates using the Haversine formula.

Admissibility:
    Road distance >= straight-line distance  =>  h(n) never overestimates.

Consistency:
    For any edge (u,v) with road cost c:
        h(u) <= c(u,v) + h(v)          (triangle inequality holds geometrically)
    Consistency implies admissibility and guarantees no re-expansion is needed.
"""

import heapq
import math
import time


# ---------------------------------------------------------------------------
# Heuristic
# ---------------------------------------------------------------------------

def _haversine_m(lat1, lon1, lat2, lon2):
    """Great-circle distance in metres between two (lat, lon) points."""
    R = 6_371_000          # Earth radius in metres
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlam = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2) ** 2
    return 2 * R * math.asin(math.sqrt(a))


def _heuristic(G, node, goal):
    """Euclidean (Haversine) straight-line distance from node to goal (metres)."""
    n_data = G.nodes[node]
    g_data = G.nodes[goal]
    return _haversine_m(n_data["y"], n_data["x"], g_data["y"], g_data["x"])


# ---------------------------------------------------------------------------
# A* Search
# ---------------------------------------------------------------------------

def astar(G, start, goal):
    """
    A* Search on graph G from start to goal.

    Parameters
    ----------
    G     : NetworkX graph (OSMnx road network, nodes must have 'x'/'y' attrs)
    start : source node id
    goal  : destination node id

    Returns
    -------
    dict with keys:
        path            - list of node ids ([] if no path)
        path_length_m   - total distance in metres (g-cost of goal)
        nodes_expanded  - number of nodes popped from the frontier
        time_s          - wall-clock seconds
    """
    t0 = time.perf_counter()

    h_start = _heuristic(G, start, goal)

    # FIX: use a parent-pointer dict instead of storing the full path inside
    # every heap entry.  Appending path + [neighbor] on every push is O(n^2)
    # memory; a parent dict is O(n) — the standard approach for A*.
    parent = {start: None}
    g_cost = {start: 0.0}

    # priority queue: (f = g + h, tie-break counter, g, node)
    counter = 0
    frontier = [(h_start, counter, 0.0, start)]
    heapq.heapify(frontier)

    visited = set()
    nodes_expanded = 0

    while frontier:
        f, _, g, current = heapq.heappop(frontier)
        nodes_expanded += 1

        if current in visited:
            continue
        visited.add(current)

        if current == goal:
            return {
                "path": _reconstruct_path(parent, start, goal),
                "path_length_m": g,
                "nodes_expanded": nodes_expanded,
                "time_s": time.perf_counter() - t0,
            }

        for neighbor in G.neighbors(current):
            if neighbor not in visited:
                edge_data = G.get_edge_data(current, neighbor)
                edge_cost = min(d.get("length", 0) for d in edge_data.values())
                g_new = g + edge_cost
                # Only push if this is a cheaper route to neighbor
                if neighbor not in g_cost or g_new < g_cost[neighbor]:
                    g_cost[neighbor] = g_new
                    parent[neighbor] = current
                    h_new = _heuristic(G, neighbor, goal)
                    counter += 1
                    heapq.heappush(frontier, (g_new + h_new, counter, g_new, neighbor))

    return {
        "path": [],
        "path_length_m": float("inf"),
        "nodes_expanded": nodes_expanded,
        "time_s": time.perf_counter() - t0,
    }


# ---------------------------------------------------------------------------
# Helper
# ---------------------------------------------------------------------------

def _reconstruct_path(parent, start, goal):
    """Walk the parent-pointer dict backwards from goal to start."""
    path = []
    node = goal
    while node is not None:
        path.append(node)
        node = parent[node]
    path.reverse()
    return path
