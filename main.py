#!/usr/bin/env python3
"""Fast multi-source Dijkstra solver for weighted directed road networks.

Input (stdin): T maps. Each map starts with 'N M S' (nodes, roads, start
hubs), then S hub indices, then M lines 'u v w' with non-negative weights.
For each map, print '<reachable count> <sum of shortest distances>' where
distances are measured from the nearest hub.

Speed notes (the whole input can be 32 maps x 25,000 roads = 800k edges,
so parsing and per-edge work dominate):

* Parse everything at once with map(int, data.split()) -- both the split
  and the int conversion run in C. (numpy was measured slower here: its
  import plus sep-parsing cost more than this stdlib path, and it may not
  exist in the sandbox, so this file is stdlib-only.)
* Edges are stored as single packed ints, (w << 13) | v, in per-node
  adjacency lists. Node ids fit in 13 bits because N <= 5000 < 8192.
  Packed ints avoid allocating a tuple per edge, which was the single
  biggest win over list-of-(v, w)-tuples adjacency.
* Distances are stored packed the same way, (dist << 13) | node, and the
  heap holds those packed ints directly (no tuple per push). Relaxing an
  edge is then one integer addition: candidate = (dist << 13) + edge,
  because the edge already carries the target node in its low 13 bits.
  Comparing packed candidates against the packed distance array is exact
  since the low bits are the same node on both sides.
* Adjacency is built by zipping three strided slices of the flat int
  list (u column, v column, w column), so column extraction runs in C.
* Reachable count and distance sum are accumulated as nodes settle off
  the heap, avoiding a final scan over all N distances.

Zero-weight roads, duplicate hubs, self-loops, disconnected nodes and
M = 0 all fall out of the standard Dijkstra invariants: a node is final
the first time its packed entry pops (stale entries no longer equal the
stored packed distance and are skipped), and equal candidates are never
re-pushed because relaxation requires a strict improvement.
"""

import sys
from heapq import heappop, heappush

# Packed "infinity": larger than any real packed distance
# (max dist < 5000 * 10^6, packed < 2^46), so any candidate beats it.
INF = 1 << 62


def solve(data: bytes) -> str:
    ints = list(map(int, data.split()))
    if not ints:
        return ""
    idx = 1
    out_lines = []
    push = heappush
    pop = heappop
    for _ in range(ints[0]):
        n, m, s = ints[idx], ints[idx + 1], ints[idx + 2]
        idx += 3
        hubs = ints[idx:idx + s]
        idx += s

        # Build packed-edge adjacency from the three strided columns.
        adj = list(map(list, [()] * n))
        end = idx + 3 * m
        for u, v, w in zip(ints[idx:end:3], ints[idx + 1:end:3],
                           ints[idx + 2:end:3]):
            adj[u].append((w << 13) | v)
        idx = end

        # Multi-source Dijkstra over packed (dist << 13) | node ints.
        dist = [INF] * n
        heap = []
        for h in hubs:
            if dist[h] > h:  # first sighting of this hub (dedupe)
                dist[h] = h
                push(heap, h)
        count = 0
        total = 0
        while heap:
            x = pop(heap)
            v = x & 8191
            if x != dist[v]:
                continue  # stale entry, already settled cheaper
            count += 1
            total += x >> 13
            base = x - v  # dist << 13, ready to add packed edges
            for edge in adj[v]:
                cand = base + edge
                to = edge & 8191
                if cand < dist[to]:
                    dist[to] = cand
                    push(heap, cand)
        out_lines.append(f"{count} {total}")
    return "\n".join(out_lines)


def main() -> None:
    data = sys.stdin.buffer.read()
    if not data.strip():
        # Fallback: some harnesses mount the case as /input/<id>.in
        # instead of feeding stdin. Only used when stdin is empty.
        try:
            import glob
            files = glob.glob("/input/*.in")
            if len(files) == 1:
                with open(files[0], "rb") as fh:
                    data = fh.read()
        except OSError:
            pass
    result = solve(data)
    if result:
        sys.stdout.write(result + "\n")


if __name__ == "__main__":
    main()
