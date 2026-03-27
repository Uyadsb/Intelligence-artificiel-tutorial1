"""
ucs.py — Uniform Cost Search (optimal, weighted graph search)
Expands nodes in order of cumulative path cost (distance in metres).

Optimality:
    UCS always expands the node with the lowest cumulative g-cost.
    Once a node is popped it is finalised (graph-search with visited set),
    so the first time goal is reached its cost is provably minimal.
"""

import heapq
import time


def ucs(G, start, goal):
    """
    Uniform Cost Search on graph G from start to goal.

    Parameters
    ----------
    G     : NetworkX graph (OSMnx road network)
    start : source node id
    goal  : destination node id

    Returns
    -------
    dict with keys:
        path            - list of node ids ([] if no path)
        path_length_m   - total distance in metres
        nodes_expanded  - number of nodes popped from the frontier
        time_s          - wall-clock seconds
    """
    t0 = time.perf_counter()

    # FIX: use a parent-pointer dict instead of storing the full path inside
    # every heap entry.  Storing path + [neighbor] copies the entire path list
    # on every push — O(n^2) memory for a graph of n nodes.  A parent dict is
    # O(n) and is the standard approach for priority-queue searches.
    parent = {start: None}
    g_cost = {start: 0.0}

    # priority queue entries: (cumulative_cost, tie-break counter, node)
    counter = 0
    frontier = [(0.0, counter, start)]
    heapq.heapify(frontier)

    visited = set()          # graph-search: once popped, node is finalised
    nodes_expanded = 0

    while frontier:
        cost, _, current = heapq.heappop(frontier)
        nodes_expanded += 1

        if current in visited:
            continue
        visited.add(current)

        if current == goal:
            return {
                "path": _reconstruct_path(parent, start, goal),
                "path_length_m": cost,
                "nodes_expanded": nodes_expanded,
                "time_s": time.perf_counter() - t0,
            }

        for neighbor in G.neighbors(current):
            if neighbor not in visited:
                edge_data = G.get_edge_data(current, neighbor)
                edge_cost = min(d.get("length", 0) for d in edge_data.values())
                new_cost = cost + edge_cost
                # Only push if this is a cheaper route to neighbor
                if neighbor not in g_cost or new_cost < g_cost[neighbor]:
                    g_cost[neighbor] = new_cost
                    parent[neighbor] = current
                    counter += 1
                    heapq.heappush(frontier, (new_cost, counter, neighbor))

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
