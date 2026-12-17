"""Fastest Python maze shortest-path solver.

Reads the single input file in $MAKEFUN_INPUT_DIR (fallback /input),
which holds several mazes separated by one empty line, and writes one
answer per maze (shortest 4-directional path length S->E, or -1) to the
matching file in $MAKEFUN_OUTPUT_DIR (fallback /output).

No single search wins on every maze shape, so each maze is solved by a
small portfolio chosen from measured behaviour:

* Bitset BFS: the whole grid is one Python int (one bit per cell, the
  newline column kept as a wall bit so horizontal shifts cannot wrap).
  One BFS level is a handful of big-int shifts/ORs/ANDs in C, so the
  cost is levels x grid size.  Superb on open / random-wall / lattice /
  room grids where the answer is close to the Manhattan distance, and
  on no-path grids split by a wall.  Hopeless on long corridors, where
  the level count is the path length (tens of thousands).
* Plain level-by-level BFS over a padded bytearray (the newline bytes
  and the padding rows act as walls, so no bounds checks): cost is
  visited cells.  Best on perfect mazes and serpentines.  When its
  frontier shrinks to a single cell with a single open neighbour it
  switches to a corridor walk: while the cell ahead is open and both
  side cells are closed, it just steps forward counting moves, with
  no frontier list or level machinery per cell.  On a serpentine
  (frontier of one for ~160,000 levels) that halves the search time;
  the walk stops at the first junction, turn with a side opening, or
  dead end and hands the cell back to level BFS, so no branch is
  ever skipped.  The two frontier buffers are also reused across
  levels instead of allocating a fresh list per level, and reaching
  E is detected once per level (its cell turning visited) rather
  than by an index comparison on every neighbour.
* Balanced bidirectional BFS (expand the side with the smaller level,
  so the two levels never differ by more than one and meeting a cell
  marked by the other side proves the answer is da+db+1): best when
  loops make the two search diamonds much smaller than the whole grid,
  and it finishes instantly when either S or E sits in a tiny region
  (the common no-path case).

For a large maze a bidirectional probe with a small cell budget runs
first.  It resolves tiny-region mazes outright; otherwise its frontier
sizes and levels predict the answer length and each method's cost, and
the cheapest predicted method finishes the maze.  The probe also stops
early once its two levels together pass the Manhattan distance with a
tiny combined frontier: that is already proof of a pure corridor, so
spending the rest of the budget there would only delay the plain BFS
(and its corridor walk) that the dispatch is about to choose.  If the bitset search
runs far past its predicted level count (a misjudged maze), it converts
its visited set back to a byte grid and hands its frontier to plain BFS
instead of starting over.
"""

import os

# Translation table: open cells ('.', 'S', 'E') -> '1', everything else
# (walls and newlines) -> '0', so int(translated, 2) is the open-cell
# bitset of a maze chunk.
_TAB = bytearray(b"0" * 256)
for _c in b".SE":
    _TAB[_c] = 49  # '1'
TAB01 = bytes(_TAB)
del _TAB, _c


def bfs_from(g, frontier, dist, e, stride):
    """Level-by-level BFS continuing on bytearray grid g.

    Open unvisited cells have value > 35 ('.'); walls, newlines and
    visited cells are <= 35.  frontier holds the cells at distance
    `dist` from S; e is the flat index of E (still unvisited, so
    g[e] > 35).  Returns the distance to E or -1.
    """
    buf = []
    while frontier:
        if len(frontier) == 1:
            # Corridor walk: a lone frontier cell with exactly one
            # open neighbour can be followed step by step while the
            # way ahead is open and both side cells are closed (a
            # side opening, E included, ends the walk).  Every cell
            # stepped on is at the next distance, and no branch is
            # passed, so the count stays exact.
            p = frontier[0]
            q = -1
            cnt = 0
            for n in (p - 1, p + 1, p - stride, p + stride):
                if g[n] > 35:
                    q = n
                    cnt += 1
            if cnt == 0:
                return -1
            if cnt == 1:
                d = q - p
                perp = stride if d in (1, -1) else 1
                while True:
                    dist += 1
                    p = q
                    g[p] = 0
                    if p == e:
                        return dist
                    straight = p + d
                    if (g[straight] > 35 and g[p + perp] <= 35
                            and g[p - perp] <= 35):
                        q = straight
                        continue
                    break
                frontier = [p]
                continue
        dist += 1
        append = buf.append
        for p in frontier:
            n = p - 1
            if g[n] > 35:
                g[n] = 0
                append(n)
            n = p + 1
            if g[n] > 35:
                g[n] = 0
                append(n)
            n = p - stride
            if g[n] > 35:
                g[n] = 0
                append(n)
            n = p + stride
            if g[n] > 35:
                g[n] = 0
                append(n)
        if g[e] == 0:
            return dist
        frontier, buf = buf, frontier
        buf.clear()
    return -1


def bidir(g, qa, qb, da, db, stride, budget, abort_level=None):
    """Balanced bidirectional BFS on bytearray grid g.

    Cells visited from S are marked 1, from E marked 2, open cells are
    > 35.  qa/qb are the frontiers at levels da/db.  Expands the side
    with the smaller level (either side on a tie) until the searches
    meet, one side runs out of cells, or `budget` cells have been
    expanded (budget None means no limit).

    Returns (answer, qa, qb, da, db, expanded, mid_frontier): answer is
    the path length, -1 for no path, or None if the budget ran out;
    mid_frontier is the combined frontier size halfway through the
    budget, used to tell growing frontiers (loops) from constant ones
    (pure corridors).
    """
    expanded = 0
    mid_f = 0
    bufa = []
    bufb = []
    while qa and qb:
        if budget is not None:
            if (abort_level is not None and da + db >= abort_level
                    and len(qa) + len(qb) <= 12):
                # Pure corridor already proven; let the dispatch send
                # it to plain BFS instead of burning the whole budget.
                return None, qa, qb, da, db, expanded, mid_f
            if expanded >= budget:
                return None, qa, qb, da, db, expanded, mid_f
            if not mid_f and expanded > budget // 2:
                mid_f = len(qa) + len(qb)
        if da < db or (da == db and len(qa) <= len(qb)):
            expanded += len(qa)
            nq = bufa
            bufa = qa
            append = nq.append
            for p in qa:
                n = p - 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    append(n)
                elif v == 2:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
                n = p + 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    append(n)
                elif v == 2:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
                n = p - stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    append(n)
                elif v == 2:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
                n = p + stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    append(n)
                elif v == 2:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
            qa = nq
            da += 1
            bufa.clear()
        else:
            expanded += len(qb)
            nq = bufb
            bufb = qb
            append = nq.append
            for p in qb:
                n = p - 1
                v = g[n]
                if v > 35:
                    g[n] = 2
                    append(n)
                elif v == 1:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
                n = p + 1
                v = g[n]
                if v > 35:
                    g[n] = 2
                    append(n)
                elif v == 1:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
                n = p - stride
                v = g[n]
                if v > 35:
                    g[n] = 2
                    append(n)
                elif v == 1:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
                n = p + stride
                v = g[n]
                if v > 35:
                    g[n] = 2
                    append(n)
                elif v == 1:
                    return da + db + 1, qa, qb, da, db, expanded, mid_f
            qb = nq
            db += 1
            bufb.clear()
    return -1, qa, qb, da, db, expanded, mid_f


def bitset_solve(chunk, s, e, stride, dman, switch_dist):
    """Bitset BFS over the maze chunk (rows joined by '\\n').

    s/e are flat indices into chunk; stride is row length + 1 (the
    newline column is a wall bit, so shifts never wrap rows).  If the
    search reaches switch_dist levels without finding E, it converts
    to a byte grid and lets plain BFS continue from the frontier.
    """
    L = len(chunk)
    # Orient the bitset so E's bit is in the low half: the per-level
    # `f & ebit` test then only scans the low digits of f.
    rev = e < L // 2
    if rev:
        chunk_r = chunk[::-1]
        s_r = L - 1 - s
        e_r = L - 1 - e
    else:
        chunk_r = chunk
        s_r = s
        e_r = e
    unvis = int(chunk_r.translate(TAB01), 2)
    ebit = 1 << (L - 1 - e_r)
    f = 1 << (L - 1 - s_r)
    unvis ^= f
    dist = 0
    while f:
        dist += 1
        f = ((f << 1) | (f >> 1) | (f << stride) | (f >> stride)) & unvis
        if dist >= dman and f & ebit:
            return dist
        unvis ^= f
        if switch_dist is not None and dist >= switch_dist and f:
            # Misjudged maze: hand over to plain BFS.  Expand the
            # unvisited bitset to one byte per cell (46 = open and
            # unvisited, 0 = wall or visited).
            expand = [bytes(46 if (b >> (7 - i)) & 1 else 0
                            for i in range(8)) for b in range(256)]
            seg = b"".join(expand[b] for b in unvis.to_bytes((L + 7) // 8, "big"))
            pad = len(seg) - L
            seg = seg[pad:pad + L]
            if rev:
                seg = seg[::-1]
            g = bytearray(b"#" * stride)
            g += seg
            g += b"\n"
            g += b"#" * stride
            frontier = []
            ff = f
            while ff:
                lsb = ff & -ff
                idx_r = L - (lsb.bit_length())  # index in chunk_r
                idx = L - 1 - idx_r if rev else idx_r
                frontier.append(idx + stride)
                ff ^= lsb
            return bfs_from(g, frontier, dist, e + stride, stride)
    return -1


def solve_maze(chunk):
    """Shortest S->E path length for one maze chunk, or -1."""
    nl = chunk.find(b"\n")
    C = len(chunk) if nl < 0 else nl
    stride = C + 1
    L = len(chunk)
    s = chunk.find(b"S")
    e = chunk.find(b"E")
    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    dman = abs(sr - er) + abs(sc - ec)

    if L <= 3000:
        return bitset_solve(chunk, s, e, stride, dman, None)

    # Probe: balanced bidirectional BFS with a small cell budget.
    # Padded grid: a wall row above and below; newline bytes (10) and
    # '#' (35) are both <= 35, open '.' (46) is > 35, so neighbour
    # checks need no bounds tests and never wrap.
    g = bytearray(b"#" * stride)
    g += chunk
    g += b"\n"
    g += b"#" * stride
    ss = s + stride
    ee = e + stride
    g[ss] = 1
    g[ee] = 2
    budget = min(3000, max(600, L // 80))
    ans, qa, qb, da, db, expanded, mid_f = bidir(
        g, [ss], [ee], 0, 0, stride, budget, dman)
    if ans is not None:
        return ans

    # Predict the answer length and each method's remaining cost from
    # the probe.  r is the frontier size per level reached: near 1 on
    # open grids, near 0 in corridors.  Constants are measured costs:
    # bitset ~0.16 ns per level per grid byte (+2.9 ns/byte to build),
    # bidirectional ~0.42 us per visited cell, plain BFS ~0.344 us.
    fa = len(qa)
    fb = len(qb)
    r = (fa + fb) / max(1, da + db)
    infl = 1.0 if r >= 0.45 else min(60.0, (0.45 / max(r, 1e-9)) ** 0.4)
    samp = chunk[::17]  # odd step: unbiased on periodic wall patterns
    o_est = L * (1.0 - samp.count(35) / len(samp))
    ans_est = max(dman * infl, da + db + 1,
                  0.25 * o_est / max(1, fa + fb))
    bitset_cost = ans_est * L * 0.16e-9 + L * 2.9e-9
    R = (L + 1) // stride
    aspect = max(R, C) // max(1, min(R, C))
    visit_ratio = min(0.92, (0.5 + 0.5 * min(r, 1.0))
                      * (ans_est / max(dman, 1)) ** 0.25
                      * min(1.25, 1.0 + 0.04 * (aspect.bit_length() - 1)))
    bidir_cost = max(0.0, o_est * visit_ratio - expanded) * 0.42e-6
    bfs_cost = o_est * 0.344e-6

    # Pure corridor (tiny, non-growing frontier): plain BFS visits the
    # fewest cells per microsecond; restart it cleanly.
    if fa + fb <= 12 and da + db >= dman:
        return bfs_restart(chunk, s, e, stride)
    if (fa + fb <= 16 and da + db >= 0.4 * dman
            and fa + fb < 1.2 * max(1, mid_f)):
        return bfs_restart(chunk, s, e, stride)

    if bitset_cost <= 1.1 * min(bidir_cost, bfs_cost):
        switch = int(max(1.6 * ans_est, ans_est + 500))
        if switch * L < 100_000_000:
            switch = None
        return bitset_solve(chunk, s, e, stride, dman, switch)
    if bidir_cost <= bfs_cost:
        ans = bidir(g, qa, qb, da, db, stride, None)[0]
        return ans
    return bfs_restart(chunk, s, e, stride)


def bfs_restart(chunk, s, e, stride):
    """Plain BFS from S on a fresh padded grid."""
    g = bytearray(b"#" * stride)
    g += chunk
    g += b"\n"
    g += b"#" * stride
    ss = s + stride
    g[ss] = 0
    return bfs_from(g, [ss], 0, e + stride, stride)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    names = sorted(os.listdir(in_dir))
    inputs = [n for n in names if n.endswith(".in")] or names
    name = inputs[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if b"\r" in data:  # tolerate CRLF files; the brief promises LF
        data = data.replace(b"\r\n", b"\n")
    answers = []
    for chunk in data.split(b"\n\n"):
        chunk = chunk.strip(b"\n")  # extra blank lines around a maze
        if chunk:
            answers.append(str(solve_maze(chunk)))
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        if answers:
            fh.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
