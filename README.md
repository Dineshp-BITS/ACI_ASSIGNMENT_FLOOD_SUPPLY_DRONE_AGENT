# ACI_ASSIGNMENT_FLOOD_SUPPLY_DRONE_AGENT
Implementation of a Flood Supply Drone Agent using Recursive Best First Search (RBFS) for optimal emergency supply routing in flood-affected regions. Includes heuristic design, path optimization, complexity analysis, and search visualization. 
**PS09 - Flood Supply Drone Agent using Recursive Best First Search (RBFS)**
**Overview**
This project implements an intelligent Flood Supply Drone Agent that delivers emergency supplies across flood-affected areas. The objective is to identify the optimal path from a source relief center to a target location while minimizing transmission/travel cost.

The solution uses the Recursive Best First Search (RBFS) algorithm, an informed search technique that employs heuristic guidance while maintaining memory efficiency.

**Problem Statement**
During flood emergencies, critical supplies must be transported through a network of connected locations. Each connection has an associated transmission cost.

The agent must:

Read source and destination nodes from an input file.
Construct the supply network graph.
Calculate heuristic values for all nodes.
Apply Recursive Best First Search (RBFS).
Find the optimal path from source to destination.
Display Open and Closed lists during search.
Generate the final path and associated cost.
Algorithm Used
Recursive Best First Search (RBFS)
RBFS is a memory-efficient best-first search algorithm that:

Uses heuristic information to guide the search.
Expands the most promising node first.
Backtracks when a path exceeds the current cost bound.
Consumes significantly less memory than A*.
Evaluation Function:

f(n) = g(n) + h(n)

where:

g(n) = Actual path cost from start node
h(n) = Estimated cost from current node to goal
Heuristic Design
For every node:

Identify all possible paths from the node to the goal.
Compute the total transmission cost of each path.
Calculate the average of all path costs.
The resulting average path cost is used as:

h(n)

This heuristic guides the RBFS search towards the destination.

Project Structure
PS09/ │ ├── src/ │ ├── graph.py │ ├── heuristic.py │ ├── rbfs.py │ └── main.py │ ├── input/ │ └── inputPS09.txt │ ├── output/ │ └── outputPS09.txt │ ├── docs/ │ └── designPS09.pdf │ ├── GroupID_Contribution.xlsx │ └── README.md

Input Format
inputPS09.txt

Source_Node Destination_Node

Example:

A N

Sample Output
OPEN : A CLOSED : NULL

OPEN : B, C CLOSED : A

OPEN : D, E CLOSED : A, B

Goal Reached

Optimal Path: A -> B -> E -> J -> N

Total Cost: 27

Installation
Clone Repository
git clone https://github.com/your-repo/PS09-RBFS.git

cd PS09-RBFS

Install Dependencies
pip install networkx
pip install numpy
