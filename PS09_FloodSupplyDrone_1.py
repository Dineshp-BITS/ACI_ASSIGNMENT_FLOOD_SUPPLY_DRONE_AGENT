"""
AIMLCZG557 - Assignment 1 - PS09 : Flood supply drone agent
Algorithm : Recursive Best-First Search (RBFS)
Heuristic : h(n) = average total cost over ALL simple paths from n to goal
Single-file implementation (no external libraries).

Usage : python PS09_FloodSupplyDrone.py [inputPS09.txt] [outputPS09.txt]
Input file format (see inputPS09.txt):
    EDGE u v cost | START x | GOAL y | '#' comments
If START / GOAL are missing in the file they are read from the keyboard.
"""
import sys
import time

INF = float("inf")


# --------------------------------------------------------------------------
# Output helper : print to console and to the output file at the same time
# --------------------------------------------------------------------------
class Tee:
    def __init__(self, path):
        self.f = open(path, "w", encoding="utf-8")

    def write(self, text=""):
        print(text)
        self.f.write(text + "\n")

    def close(self):
        self.f.close()


# --------------------------------------------------------------------------
# Input handling with error checking
# --------------------------------------------------------------------------
def read_input(path):
    """Parse the input file. Returns (graph, start, goal); raises ValueError."""
    graph, start, goal = {}, None, None
    try:
        with open(path, "r", encoding="utf-8") as fh:
            lines = fh.readlines()
    except OSError as e:
        raise ValueError(f"Cannot open input file '{path}': {e}")

    for no, raw in enumerate(lines, 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        tok = line.split()
        key = tok[0].upper()
        if key == "EDGE":
            if len(tok) != 4:
                raise ValueError(f"Line {no}: EDGE needs 'EDGE u v cost' -> '{raw.strip()}'")
            u, v = tok[1].upper(), tok[2].upper()
            try:
                c = float(tok[3])
            except ValueError:
                raise ValueError(f"Line {no}: cost '{tok[3]}' is not a number")
            if c <= 0:
                raise ValueError(f"Line {no}: edge cost must be positive (got {c})")
            if u == v:
                raise ValueError(f"Line {no}: self loop {u}-{v} not allowed")
            if v in graph.get(u, {}) and graph[u][v] != c:
                raise ValueError(f"Line {no}: conflicting duplicate edge {u}-{v}")
            graph.setdefault(u, {})[v] = c
            graph.setdefault(v, {})[u] = c
        elif key in ("START", "GOAL"):
            if len(tok) != 2:
                raise ValueError(f"Line {no}: '{key}' needs exactly one node")
            if key == "START":
                start = tok[1].upper()
            else:
                goal = tok[1].upper()
        else:
            raise ValueError(f"Line {no}: unknown keyword '{tok[0]}'")
    if not graph:
        raise ValueError("Input file contains no edges (empty / malformed graph)")
    return graph, start, goal


def ask_node(prompt, graph):
    """Prompt user until a valid node name is given."""
    while True:
        try:
            n = input(prompt).strip().upper()
        except EOFError:
            raise ValueError("No input available for " + prompt.strip())
        if n in graph:
            return n
        print(f"  '{n}' is not in the graph. Valid nodes: {sorted(graph)}")


# --------------------------------------------------------------------------
# Heuristic : average cost of all simple paths from every node to the goal
# --------------------------------------------------------------------------
def all_path_costs(graph, node, goal):
    """Costs of every simple path node -> goal (DFS with visited set)."""
    costs = []

    def dfs(cur, visited, total):
        if cur == goal:
            costs.append(total)
            return
        for nb, c in graph[cur].items():
            if nb not in visited:
                visited.add(nb)
                dfs(nb, visited, total + c)
                visited.remove(nb)

    dfs(node, {node}, 0)
    return costs


def build_heuristic(graph, goal):
    """h(goal)=0 ; h(n)=mean of all simple-path costs ; INF if unreachable."""
    h = {}
    for n in sorted(graph):
        if n == goal:
            h[n] = 0
            continue
        costs = all_path_costs(graph, n, goal)
        h[n] = round(sum(costs) / len(costs), 2) if costs else INF
    return h


# --------------------------------------------------------------------------
# RBFS
# --------------------------------------------------------------------------
class RBFS:
    def __init__(self, graph, h, goal, out):
        self.g, self.h, self.goal, self.out = graph, h, goal, out
        self.frontier = {}      # path-string -> f-value  (the "open list")
        self.closed = []        # nodes expanded so far, in order
        self.steps = 0
        self.max_open = 0       # space measure : largest open list
        self.max_depth = 0      # recursion depth reached

    def show(self):
        """Print the open and closed list for the current step."""
        self.steps += 1
        op = sorted(self.frontier.items(), key=lambda kv: (kv[1], kv[0]))
        op = [(''.join(p), round(f, 2)) for p, f in op]
        self.max_open = max(self.max_open, len(op))
        self.out.write(f"Step {self.steps}")
        self.out.write(f"Current Open List\n{op}")
        self.out.write(f"Visited (Closed) Nodes until Now\n{self.closed}\n")

    def search(self, start):
        f0 = self.h[start]
        self.frontier = {(start,): f0}
        self.show()
        res, _ = self._rbfs(start, (start,), 0, f0, INF, 1)
        return res

    def _rbfs(self, node, path, g, f_node, f_limit, depth):
        self.max_depth = max(self.max_depth, depth)
        if node == self.goal:
            return (path, g), f_node
        # successors (cycle-free along current path)
        succ = []
        for nb, c in self.g[node].items():
            if nb in path:
                continue
            g2 = g + c
            f2 = max(g2 + self.h[nb], f_node)      # inherit parent's f
            if f2 == INF:
                continue                           # nb cannot reach goal
            succ.append([f2, g2, nb, path + (nb,)])
        # expand `node`: it leaves open, children enter open, node becomes closed
        self.frontier.pop(path, None)
        if node not in self.closed:
            self.closed.append(node)
        if not succ:
            return None, INF
        for f2, _, _, p in succ:
            self.frontier[p] = f2
        self.show()

        while True:
            succ.sort(key=lambda s: (s[0], s[3]))
            best = succ[0]
            if best[0] > f_limit:
                return None, best[0]
            alt = succ[1][0] if len(succ) > 1 else INF
            res, best[0] = self._rbfs(best[2], best[3], best[1], best[0],
                                      min(f_limit, alt), depth + 1)
            # backed-up value : forget subtree of best, remember only its f
            for k in [k for k in self.frontier if k[:len(best[3])] == best[3] and k != best[3]]:
                del self.frontier[k]
            if best[0] != INF:
                self.frontier[best[3]] = best[0]
            else:
                self.frontier.pop(best[3], None)
            if res:
                return res, best[0]
            self.show()


# --------------------------------------------------------------------------
# Hill climbing (used only for the comparative analysis)
# --------------------------------------------------------------------------
def hill_climbing(graph, h, start, goal):
    cur, path, cost, max_b = start, (start,), 0, 0
    while cur != goal:
        nbrs = [(h[n], n) for n in graph[cur] if n not in path]
        max_b = max(max_b, len(nbrs))
        if not nbrs:
            return None, max_b
        hv, nxt = min(nbrs)
        if hv >= h[cur] and nxt != goal:           # local minimum
            return None, max_b
        cost += graph[cur][nxt]
        path, cur = path + (nxt,), nxt
    return (''.join(path), cost), max_b


# --------------------------------------------------------------------------
def main():
    in_path = sys.argv[1] if len(sys.argv) > 1 else "inputPS09.txt"
    out_path = sys.argv[2] if len(sys.argv) > 2 else "outputPS09.txt"
    out = Tee(out_path)
    try:
        graph, start, goal = read_input(in_path)
        if start is None:
            start = ask_node("Input Start Node : ", graph)
        if goal is None:
            goal = ask_node("Input Goal Node : ", graph)
        for label, n in (("Start", start), ("Goal", goal)):
            if n not in graph:
                raise ValueError(f"{label} node '{n}' is not in the graph")
    except ValueError as e:
        out.write(f"ERROR: {e}")
        out.close()
        return

    out.write(f"Input Start Node : {start}")
    out.write(f"Input Goal Node : {goal}\n")
    out.write("RBFS Algorithm")

    h = build_heuristic(graph, goal)
    out.write(f"Heuristic values (avg cost of all simple paths to {goal}):\n{h}\n")

    if h[start] == INF:
        out.write(f"No path exists between {start} and {goal} (disconnected nodes).")
        out.close()
        return

    # RBFS
    solver = RBFS(graph, h, goal, out)
    t0 = time.perf_counter()
    result = solver.search(start)
    t_rbfs = (time.perf_counter() - t0) * 1000

    if result is None:
        out.write("RBFS failed to find a path.")
        out.close()
        return
    path_t, cost_t = result
    result = (''.join(path_t), cost_t)
    out.write(f"Final Path : {result}   (path, total cost)")

    # Hill climbing for comparison
    t0 = time.perf_counter()
    hc, hc_b = hill_climbing(graph, h, start, goal)
    t_hc = (time.perf_counter() - t0) * 1000

    V = len(graph)
    E = sum(len(v) for v in graph.values()) // 2
    b = max(len(v) for v in graph.values())
    d = len(path_t) - 1
    out.write("\nComparative Analysis:")
    out.write(f"Hill Climbing result : {hc if hc else 'stuck in local optimum / no path'}")
    out.write(f"Time  : Hill Climbing {t_hc:.6f} ms as compared to RBFS {t_rbfs:.6f} ms")
    out.write(f"Space : Hill Climbing branching factor seen {hc_b} (O(1) memory) as compared to "
              f"RBFS max open-list length {solver.max_open}, max recursion depth {solver.max_depth}")
    out.write("\nComplexity Analysis:")
    out.write(f"Graph: |V|={V}, |E|={E}, max branching factor b={b}, solution depth d={d} (edges)")
    out.write(f"RBFS  time  : O(b^d) worst case (nodes re-expanded) -> ~{b}^{d} = {b**d}; "
              f"actual expansions = {len(solver.closed)} distinct nodes, {solver.steps} steps")
    out.write(f"RBFS  space : O(b*d) -> ~{b*d} nodes (linear in depth)")
    out.write(f"Heuristic   : O(V!) worst case (all simple paths enumerated) for each of {V} nodes")
    out.write("Hill Climbing: time O(b*d), space O(1), incomplete")
    out.close()


if __name__ == "__main__":
    main()
