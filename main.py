"""
main.py - PW 1: Real-World Search Algorithms
Region: Constantine, Algeria

Output structure:
    output/
        Sidi_Mabrouk_to_Bardo/
            BFS.png
            UCS.png
            Astar.png
            COMPARE.png
        ...
"""

import os
import sys
import warnings

sys.stdout.reconfigure(encoding="utf-8")
warnings.filterwarnings("ignore")

import osmnx as ox
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

from bfs   import bfs
from ucs   import ucs
from astar import astar

# =============================================================================
# PROBLEM FORMULATION
# =============================================================================
print("""
Problem Formulation - Shortest Path in Constantine Road Network
===============================================================
State Space      : Every intersection (OSM node) in the road network.
Initial State    : OSM node nearest to the start location.
Goal State       : OSM node nearest to the destination.
Actions          : Traverse a drivable road edge to a neighbour node.
Transition Model : Directed graph connectivity (OSMnx drive network).
Cost Function    : Road distance in metres (edge attribute 'length').

Heuristic (A*)   : Haversine straight-line distance between coordinates.
  Admissible  - road distance >= straight-line distance (never overestimates).
  Consistent  - h(u) <= cost(u,v) + h(v) by the triangle inequality.
""")

print("""
Theoretical Questions
=====================
Q1. Why is BFS not optimal in weighted graphs?
    BFS expands by hop count, not cost. Fewer hops can mean more metres.

Q2. Is UCS optimal?
    Yes. It expands the lowest cumulative cost node first (complete & optimal).

Q3. Under what condition is A* optimal?
    When the heuristic is admissible (never overestimates the true cost).

Q4. What happens if the heuristic overestimates?
    A* may return a sub-optimal path by skipping cheaper routes.
""")

# =============================================================================
# CONSTANTS
# =============================================================================
PLACE      = "Constantine, Algeria"
OUTPUT_DIR = "output"
os.makedirs(OUTPUT_DIR, exist_ok=True)

ALGO_COLORS = {"BFS": "cyan", "UCS": "orange", "A*": "blue"}

# =============================================================================
# GRAPH
# =============================================================================
def load_graph(place):
    print(f"[INFO] Downloading road network for: {place}")
    G = ox.graph_from_place(place, network_type="drive")
    try:
        G = ox.add_edge_lengths(G)
    except AttributeError:
        pass
    print(f"[INFO] Graph ready - {G.number_of_nodes()} nodes, {G.number_of_edges()} edges")
    return G


def get_node_name(G, node):
    """
    Try to get a human-readable name for a node using reverse geocoding.
    Falls back to coordinates if Nominatim returns nothing useful.
    """
    data = G.nodes[node]
    lat, lon = data["y"], data["x"]
    try:
        result = ox.geocode_to_gdf(f"{lat},{lon}", by_osmid=False)
        # result is a GeoDataFrame; address is in display_name
        addr = result.iloc[0].get("display_name", "")
        if addr:
            # Keep only the first meaningful part (neighbourhood / street)
            parts = [p.strip() for p in addr.split(",")]
            # Skip pure numbers and very generic parts
            name_parts = [p for p in parts[:3]
                          if p and not p.lstrip("-").isdigit() and p != "Algeria"]
            if name_parts:
                return name_parts[0]
    except Exception:
        pass
    # fallback
    return f"Node_{node}"


def reverse_geocode_name(lat, lon):
    """Reverse geocode a coordinate to a short place name via Nominatim."""
    try:
        import urllib.request, json, time
        url = (
            f"https://nominatim.openstreetmap.org/reverse"
            f"?lat={lat}&lon={lon}&format=json&zoom=16&addressdetails=1"
        )
        req = urllib.request.Request(url, headers={"User-Agent": "AI-TP1-Constantine/1.0"})
        with urllib.request.urlopen(req, timeout=5) as resp:
            data = json.loads(resp.read())
        addr = data.get("address", {})
        # Priority order for name extraction
        for key in ("neighbourhood", "suburb", "quarter", "city_district",
                    "road", "pedestrian", "residential"):
            val = addr.get(key)
            if val:
                return val
        # fallback to display_name first segment
        display = data.get("display_name", "")
        if display:
            return display.split(",")[0].strip()
    except Exception:
        pass
    return None


def safe_folder_name(name):
    """Turn a place name into a safe folder name."""
    import re
    name = name.replace(" ", "_").replace("/", "-").replace("\\", "-")
    name = re.sub(r"[^\w\-.]", "", name)
    return name[:50]  # cap length


def pick_pairs(G, n_pairs=5):
    """
    Sample n_pairs of distinct (start, goal) nodes spread across the graph.
    Names each node via reverse geocoding, falls back to coords.
    Returns list of (start_label, start_node, goal_label, goal_node, folder_name).
    """
    nodes = list(G.nodes())
    total = len(nodes)
    step  = max(1, total // (n_pairs * 2))

    pairs = []
    used_folders = set()

    for i in range(n_pairs):
        s_idx  = i * step * 2
        g_idx  = s_idx + step
        s_node = nodes[s_idx % total]
        g_node = nodes[g_idx % total]
        if s_node == g_node:
            g_node = nodes[(g_idx + max(1, step // 2)) % total]

        s_data = G.nodes[s_node]
        g_data = G.nodes[g_node]

        print(f"[INFO] Reverse geocoding pair {i+1}...")
        s_name = reverse_geocode_name(s_data["y"], s_data["x"])
        g_name = reverse_geocode_name(g_data["y"], g_data["x"])

        # fallback if geocoding fails or returns None
        if not s_name:
            s_name = f"Loc{i+1}A_lat{s_data['y']:.3f}"
        if not g_name:
            g_name = f"Loc{i+1}B_lat{g_data['y']:.3f}"

        s_label = s_name
        g_label = g_name

        # Build unique folder name
        raw_folder = f"{safe_folder_name(s_name)}_to_{safe_folder_name(g_name)}"
        folder = raw_folder
        suffix = 2
        while folder in used_folders:
            folder = f"{raw_folder}_{suffix}"
            suffix += 1
        used_folders.add(folder)

        pairs.append((s_label, s_node, g_label, g_node, folder))
        print(f"  Pair {i+1}: [{s_label}] -> [{g_label}]  =>  {folder}/")

    return pairs


def pair_folder(folder_name):
    path = os.path.join(OUTPUT_DIR, folder_name)
    os.makedirs(path, exist_ok=True)
    return path


# =============================================================================
# EXPERIMENT
# =============================================================================
def run_experiment(G, start_label, start_node, goal_label, goal_node, folder_name):
    print(f"\n-- {start_label}  ->  {goal_label} --")

    if start_node == goal_node:
        print("  [WARN] Same node - skipping.")
        return None

    results = {}
    for name, fn in [("BFS", bfs), ("UCS", ucs), ("A*", astar)]:
        r = fn(G, start_node, goal_node)
        results[name] = r
        status = f"{r['path_length_m']:,.0f} m" if r["path"] else "NO PATH"
        print(f"  {name:4s} | {status:>12} | {r['nodes_expanded']:>7} nodes | {r['time_s']:.4f} s")

    return {
        "start_name":  start_label,
        "goal_name":   goal_label,
        "start_node":  start_node,
        "goal_node":   goal_node,
        "folder_name": folder_name,
        "results":     results,
    }


# =============================================================================
# VISUALISATION
# =============================================================================
def _node_style(G, exp):
    nc = {n: ("green" if n == exp["start_node"] else
               "red"   if n == exp["goal_node"]  else "#aaaaaa")
          for n in G.nodes()}
    colors = [nc[n] for n in G.nodes()]
    sizes  = [80 if nc[n] in ("green", "red") else 0 for n in G.nodes()]
    return colors, sizes


def visualise(G, exp, algo_name):
    r = exp["results"][algo_name]
    folder = pair_folder(exp["folder_name"])

    if not r["path"]:
        print(f"  [SKIP] No path for {algo_name}.")
        return

    node_colors, node_sizes = _node_style(G, exp)

    fig, ax = ox.plot_graph_route(
        G, r["path"],
        route_color=ALGO_COLORS[algo_name], route_linewidth=3,
        node_color=node_colors, node_size=node_sizes,
        bgcolor="#1a1a2e", edge_color="#333355", edge_linewidth=0.4,
        show=False, close=False, figsize=(14, 10),
    )
    ax.set_title(
        f"{algo_name}: {exp['start_name']}  ->  {exp['goal_name']}\n"
        f"Distance: {r['path_length_m']:,.0f} m | "
        f"Nodes expanded: {r['nodes_expanded']} | Time: {r['time_s']:.4f} s",
        color="white", fontsize=10,
    )
    patches = [
        mpatches.Patch(color="green",                label=f"Start: {exp['start_name']}"),
        mpatches.Patch(color="red",                  label=f"Goal:  {exp['goal_name']}"),
        mpatches.Patch(color=ALGO_COLORS[algo_name], label=f"{algo_name} path"),
    ]
    ax.legend(handles=patches, loc="lower left", framealpha=0.6, fontsize=9)

    safe_algo = algo_name.replace("*", "star")
    fname = os.path.join(folder, f"{safe_algo}.png")
    fig.savefig(fname, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"  [SAVED] {fname}")


def visualise_comparison(G, exp):
    folder = pair_folder(exp["folder_name"])
    fig, axes = plt.subplots(1, 3, figsize=(21, 8), facecolor="#1a1a2e")

    for ax, (algo_name, color) in zip(axes, ALGO_COLORS.items()):
        r = exp["results"][algo_name]
        ox.plot_graph(G, ax=ax, bgcolor="#1a1a2e", edge_color="#333355",
                      edge_linewidth=0.3, node_size=0, show=False, close=False)
        if r["path"]:
            xs, ys = [], []
            for u, v in zip(r["path"][:-1], r["path"][1:]):
                data = list(G.get_edge_data(u, v).values())[0]
                if "geometry" in data:
                    gxs, gys = data["geometry"].xy
                    xs.extend(gxs); ys.extend(gys)
                else:
                    xs.extend([G.nodes[u]["x"], G.nodes[v]["x"]])
                    ys.extend([G.nodes[u]["y"], G.nodes[v]["y"]])
            ax.plot(xs, ys, c=color, linewidth=2.5, alpha=0.9, zorder=3)

        for node, c, lbl in [
            (exp["start_node"], "lime", exp["start_name"]),
            (exp["goal_node"],  "red",  exp["goal_name"]),
        ]:
            ax.scatter(G.nodes[node]["x"], G.nodes[node]["y"],
                       c=c, s=120, zorder=5, label=lbl)

        status = f"{r['path_length_m']:,.0f} m" if r["path"] else "NO PATH"
        ax.set_title(
            f"{algo_name}\n{status} | {r['nodes_expanded']} nodes | {r['time_s']:.3f}s",
            color="white", fontsize=10,
        )
        ax.legend(fontsize=7, loc="lower left", framealpha=0.5)

    fig.suptitle(
        f"Comparison: {exp['start_name']}  ->  {exp['goal_name']}",
        color="white", fontsize=12,
    )
    fig.tight_layout()
    fname = os.path.join(folder, "COMPARE.png")
    fig.savefig(fname, dpi=150, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"  [SAVED] {fname}")


# =============================================================================
# SUMMARY TABLE
# =============================================================================
def print_summary(all_experiments):
    print("\n" + "=" * 90)
    print("RESULTS SUMMARY")
    print("=" * 90)
    print(f"{'Pair':<38} {'Algo':>5}  {'Length(m)':>12}  {'Nodes':>8}  {'Time(s)':>9}")
    print("-" * 90)
    for exp in all_experiments:
        if exp is None:
            continue
        pair = f"{exp['start_name'][:17]} -> {exp['goal_name'][:17]}"
        for algo in ("BFS", "UCS", "A*"):
            r = exp["results"][algo]
            length = f"{r['path_length_m']:>12,.0f}" if r["path"] else f"{'NO PATH':>12}"
            print(f"{pair:<38} {algo:>5}  {length}  {r['nodes_expanded']:>8}  {r['time_s']:>9.4f}")
        print()


# =============================================================================
# MAIN
# =============================================================================
def main():
    G = load_graph(PLACE)

    print("\n[INFO] Selecting and naming node pairs...")
    pairs = pick_pairs(G, n_pairs=5)

    all_experiments = []
    for (sl, sn, gl, gn, folder) in pairs:
        exp = run_experiment(G, sl, sn, gl, gn, folder)
        all_experiments.append(exp)
        if exp:
            for algo in ("BFS", "UCS", "A*"):
                visualise(G, exp, algo)
            visualise_comparison(G, exp)

    print_summary(all_experiments)

    print("\n[INFO] Output folder structure:")
    for root, dirs, files in os.walk(OUTPUT_DIR):
        level = root.replace(OUTPUT_DIR, "").count(os.sep)
        indent = "  " * level
        print(f"{indent}{os.path.basename(root)}/")
        for f in sorted(files):
            print(f"{indent}  {f}")

    print(f"\n[DONE] All output saved to '{OUTPUT_DIR}/'")


if __name__ == "__main__":
    main()
