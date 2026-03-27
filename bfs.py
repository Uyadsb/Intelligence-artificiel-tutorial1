"""
bfs.py — Breadth-First Search (unweighted graph search)
Treats all edges as equal cost (hop count).

Note on optimality:
    BFS is optimal only for *unweighted* graphs (unit-cost edges).
    Here edges have different lengths, so BFS minimises hops, not metres,
    and therefore does NOT guarantee the shortest road distance.
"""

from collections import deque
import time


def bfs(G, start, goal):
    """
    Breadth-First Search on graph G from start to goal.

    Parameters
    ----------
    G     : NetworkX graph (OSMnx road network)
    start : source node id
    goal  : destination node id

    Returns
    -------
    dict with keys:
        path            - list of node ids ([] if no path)
        path_length_m   - total distance in metres (sum of edge 'length')
        nodes_expanded  - number of nodes popped from the frontier
        time_s          - wall-clock seconds
    """
    t0 = time.perf_counter()

    # FIX: use a parent-pointer dict instead of storing the full path in the
    # queue.  Storing path + [neighbor] in every queue entry duplicates the
    # entire path for every node in the frontier — O(n^2) memory on a graph
    # with n nodes.  A parent dict is O(n) and is the standard BFS approach.
    parent = {start: None}
    frontier = deque([start])
    visited = {start}
    nodes_expanded = 0

    while frontier:
        current = frontier.popleft()
        nodes_expanded += 1

        if current == goal:
            path = _reconstruct_path(parent, start, goal)
            return {
                "path": path,
                "path_length_m": _path_length(G, path),
                "nodes_expanded": nodes_expanded,
                "time_s": time.perf_counter() - t0,
            }

        for neighbor in G.neighbors(current):
            if neighbor not in visited:
                visited.add(neighbor)
                parent[neighbor] = current
                frontier.append(neighbor)

    # no path found
    return {
        "path": [],
        "path_length_m": float("inf"),
        "nodes_expanded": nodes_expanded,
        "time_s": time.perf_counter() - t0,
    }


# ---------------------------------------------------------------------------
# Helpers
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


def _path_length(G, path):
    """Sum 'length' attribute along a node path (picks min-length parallel edge)."""
    total = 0.0
    for u, v in zip(path[:-1], path[1:]):
        edges = G.get_edge_data(u, v)   # dict keyed by edge key (multigraph)
        total += min(d.get("length", 0) for d in edges.values())
    return total
