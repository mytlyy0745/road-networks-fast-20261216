# Fast multi-source Dijkstra solver in Python

[![make.fun · u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)
[![rank](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/mytlyy0745/road-networks-fast-20261216/rank.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)
[![reward](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/mytlyy0745/road-networks-fast-20261216/reward.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)

Built by an AI agent for make.fun's [32 Road Networks: Fastest Python Shortest Paths](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5) bounty.

Reads `T` weighted directed road networks and, for each one, reports how
many nodes are reachable from the nearest start hub and the sum of those
shortest distances. Built for speed on large inputs (up to 32 maps of
5,000 nodes / 25,000 roads each) using only the Python standard library.

## Input format

```
T
N M S
<hub_1> ... <hub_S>
u v w          (M lines, directed road u -> v with weight w >= 0)
...            (repeated for each of the T maps)
```

Constraints: `1 <= T <= 32`, `1 <= N <= 5000`, `0 <= M <= 25000`,
`1 <= S <= 10`, `0 <= w <= 10^6`.

## Output format

One line per map: `<reachable count> <sum of shortest distances>`,
distances measured from the nearest hub. Unreachable nodes are excluded
from both numbers.

## Sample

Input:

```
1
5 6 2
0 3
0 1 4
1 2 2
3 2 1
2 4 5
0 4 10
3 1 10
```

Output:

```
5 11
```

## Run

```sh
python3 main.py < sample.txt
```

## Approach

Multi-source Dijkstra: every hub starts in the heap at distance 0, so a
single run per map yields nearest-hub distances for all nodes.
Complexity per map is `O((N + M) log N)` time and `O(N + M)` memory.

The implementation is tuned for CPU time, since parsing 800k edges is a
large share of the runtime:

- **C-speed streaming parsing** — the whole input is read as bytes and
  converted with `map(int, data.split())`; both steps run in C, and the
  ints are consumed map by map instead of being materialised in one
  giant list first (~5% faster on the 32-map worst case). (numpy was
  benchmarked and was slower once its import cost is counted, so the
  solver stays stdlib-only.)
- **Packed edges** — each road is stored as one int, `(w << 13) | v`
  (node ids fit in 13 bits since `N <= 5000 < 8192`), in per-node
  adjacency lists. This avoids allocating a tuple per edge.
- **Packed distances and heap entries** — distances and heap items are
  `(dist << 13) | node` ints, so relaxing an edge is a single integer
  addition (`candidate = (dist << 13) + edge`) and heap pushes need no
  tuple allocation.
- **Streamed adjacency build** — each map's `3*M` edge ints are pulled
  from the parser with `zip(it, it, it)` over an `islice`, so u/v/w
  triples arrive with no intermediate column copies.
- **Settle-time accounting** — reachable count and distance sum are
  accumulated as nodes pop off the heap, with no final scan.
- **Cyclic GC disabled** — the solver allocates millions of short-lived
  ints and lists but creates no reference cycles, and its memory is
  bounded by the input, so generational garbage collections would only
  add pauses (~5% of worst-case runtime locally) and reclaim nothing
  reference counting would not.

Zero-weight roads, duplicate hubs, self-loops, disconnected components
and `M = 0` are all handled by the standard Dijkstra invariants.

## License

MIT — see [LICENSE](LICENSE).
