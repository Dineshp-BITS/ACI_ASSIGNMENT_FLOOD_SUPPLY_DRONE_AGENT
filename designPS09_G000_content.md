# PS09 – Flood Supply Drone Agent (RBFS) – Design Document (≤ 4 pages; copy by hand, then scan to designPS09_G000.pdf)

## 1. Problem modelling
- **Graph**: undirected, weighted. Nodes = relief camps/depot (A–H), edge weight = approximate travel cost.
  Edges: A-B 15, A-C 10, A-G 5, A-D 17, B-D 12, D-E 2, D-F 10, D-H 4, C-G 7, G-H 25, H-F 11.
- **State** = current node (plus the path travelled, to avoid cycles). **Action** = move along an edge. **Step cost** = edge weight.
  **Initial state** = start node (depot/drone position), **Goal test** = node == goal camp.
- **Heuristic**: h(goal)=0; h(n)= mean of total cost of every simple path n→goal (DFS enumeration). If no path exists, h=∞ (disconnected node).
  Example (goal F): A 41.5, B 54.4, C 46.5, D 50.17, E 52.17, G 43.9, H 49.5, F 0.
  Note: this heuristic is *not admissible* (it over-estimates), so RBFS is complete but not guaranteed optimal.

## 2. Algorithm – RBFS (AIMA Fig. 3.22)
f(n) = max(g(n)+h(n), f(parent)). RBFS(node, f_limit): if goal → return solution; generate children (not on current path);
loop: take best child (lowest f); if f(best) > f_limit → fail and return f(best) (backed-up value); else recurse with
limit = min(f_limit, f of 2nd best sibling); store the returned f in the child (the subtree is "forgotten").
- **Open list** = current frontier of path-strings with their (backed-up) f values; **Closed list** = nodes expanded so far. Both printed at every step.
- Pseudocode: (write the pseudocode above by hand.)

## 3. Trace (Start A, Goal F) – see outputPS09.txt
14 steps; expansions A → G → C → (back-up, forget) → D; final path **A-D-F, cost 27**. Include 3–4 of the printed open/closed lists.

## 4. Complexity
| | Time | Space |
|---|---|---|
| RBFS | O(b^d) worst case (re-expansion of forgotten nodes); b=5, d=2 here | O(b·d) – only the current path and siblings |
| Heuristic build | O(V·(V−1)!) worst case – all simple paths | O(V) |
| Hill climbing (comparison) | O(b·d) | O(1), incomplete (can stop in a local minimum) |
Measured (ms) and max open-list length are printed in the output file.

## 5. Alternate modelling and its performance implications
Model the problem as plain **A\*** / **Dijkstra** on the same graph, with h = straight-line / admissible estimate (e.g. min edge cost × hops):
- Dijkstra/A\*: time O(E log V), space O(V) (stores all frontier nodes) – optimal with admissible h, much faster than all-paths heuristic.
- RBFS: only O(b·d) memory but may re-expand nodes many times (time cost); with the non-admissible average-path heuristic optimality is not guaranteed.
- Another alternative: model as a **dynamic-cost graph** (flood levels change costs) – re-planning with D* Lite instead of recomputing from scratch.

## 6. Error handling
Missing/malformed file, unknown keyword, non-numeric/negative/zero cost, self loops, conflicting duplicate edges, empty graph, unknown start/goal, disconnected start–goal (reports "No path exists"). 

## 7. Test cases
(i) A→F (sample) (ii) A→D (iii) disconnected graph (iv) malformed cost (v) unknown node.
