"""Average-path heuristic calculations for the flood-supply drone graph."""

from collections.abc import Mapping


def _average_simple_path_cost(graph, start, goal):
    """Average the costs of all simple routes between two nodes."""
    total_cost = 0.0
    path_count = 0
    visited = {start}

    def explore(node, cost_so_far):
        nonlocal total_cost, path_count

        if node == goal:
            total_cost += cost_so_far
            path_count += 1
            return

        for neighbor, edge_cost in graph.get(node, {}).items():
            if neighbor in visited:
                continue

            visited.add(neighbor)
            explore(neighbor, cost_so_far + edge_cost)
            visited.remove(neighbor)

    explore(start, 0.0)
    if path_count == 0:
        return float("inf")
    return total_cost / path_count


def calculate_heuristics(graph: Mapping, goal: str) -> dict:
    """Calculate an average-path heuristic value for each graph node.

    Each value is the sum of all simple path costs to the goal divided by the
    number of those paths. The goal is 0; unreachable nodes have infinite cost.
    This average can exceed the cheapest route cost, so it is not admissible.
    """
    if goal not in graph:
        raise ValueError(f"Goal node '{goal}' is not in the graph")

    values = {}
    for node in graph:
        if node == goal:
            values[node] = 0.0
        else:
            values[node] = _average_simple_path_cost(graph, node, goal)

    return values