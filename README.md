# Warehouse Robot Energy-Efficient Navigation

Artificial and Computational Intelligence | AIMLCZG557 | Assignment 1 – PS02 | Group G162

This project uses A* search to find a minimum-energy route in a directed weighted warehouse graph. It uses the supplied heuristics, an adjacency list and a priority queue.

## Run

Python 3; no third-party dependencies. From the directory containing the Python file and inputPS02.txt, run:

```bash
python3 PS02_WarehouseRobot.py
```

The program writes outputPS02.txt in the current directory. Invalid input produces an error on standard error and a nonzero exit status without writing a new output file.

## Sample result

```text
STATUS: SUCCESS
PATH: S -> A -> C -> D -> G
TOTAL_COST: 8
```
