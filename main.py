import posix

GOAL_R = (3, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3)
GOAL_C = (3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2)
P5 = (125, 25, 5, 1)

# Exact base-5 4-slot Linear Conflict table offset by ord('0') = 48.
# _LC0[c] = 48 + lc(c) and _LC2[c] = 46 + lc(c), so lco[old] - _LC0[new]
# yields (lc(old) - lc(new)) when mdd == -1 and (lc(old) - lc(new) - 2) when mdd == +1.
_LC_BYTES = (
    b"00000000000200002200022200000000000000000020000220020002002200000"
    b"02000020200220020202240020000002200022202022024020244000000000000"
    b"00000000000020000220000000000000000000000000000000000000000000000"
    b"00020002000000020002000000020000220000002002020400000000200020022"
    b"00000020000202020022000000000020002200400000000000000000000000000"
    b"02000200020000000000020000202020040000002400000000022002020224002"
    b"00000022002020200000200020000020400240024000400000000002400000000"
    b"00000000000000000000022002040024000000000000002220202202402024400"
    b"00000202200000020020204000000024020400400000024000000002440040400"
    b"4600000000000000000000000000000000000000"
)

_LC0 = ()
_START = ()
_B = [0] * 25


def _init():
    global _LC0, _START
    lc0 = tuple(_LC_BYTES)
    lc2 = tuple([x - 2 for x in _LC_BYTES])
    _LC0 = lc0
    _dfs.__defaults__ = (_B, lc0)

    by_z = [[] for _ in range(16)]
    for z in range(16):
        zr, zc = z >> 2, z & 3
        for op, opp, dr, dc, ch in ((0, 3, 1, 0, "D"), (1, 2, 0, -1, "L"), (2, 1, 0, 1, "R"), (3, 0, -1, 0, "U")):
            nr, nc = zr + dr, zc + dc
            if 0 <= nr < 4 and 0 <= nc < 4:
                if dr:
                    gl, ogl, l0, l1, oc, base, pln, ds = GOAL_R, GOAL_C, zr, nr, zc, 16, 20 + zc, dr
                else:
                    gl, ogl, l0, l1, oc, base, pln, ds = GOAL_C, GOAL_R, zc, nc, zr, 20, 16 + zr, dc
                sp, dp = P5[oc], P5[l0] - P5[l1]
                td = [None]
                for t in range(1, 16):
                    g, og = gl[t], ogl[t]
                    lco = lc0 if (l0 - g) * ds >= 0 else lc2
                    if g == l0:
                        al, sm = base + l0, (og + 1) * sp
                    elif g == l1:
                        al, sm = base + l1, -(og + 1) * sp
                    else:
                        al, sm = 24, 0
                    td.append((lco, al, sm, (g + 1) * dp if og == oc else 0))
                by_z[z].append((op, opp, ((nr << 2) | nc, [], ch, pln, tuple(td))))

    for es in by_z:
        for _, opp, e in es:
            e[1].extend(ne for nop, _, ne in by_z[e[0]] if nop != opp)
    _START = tuple(tuple(e for _, _, e in es) for es in by_z)


def _dfs(z, edges, rem2, sl, _b=_B, _lc=_LC0):
    for nz, nxt, ch, pln, td in edges:
        lco, al, sm, pm = td[t := _b[nz]]
        if (nsl := sl + lco[old_c := _b[al]] - _lc[nc := old_c + sm]) >= 0:
            if not rem2:
                return ch + ("D" if nz == 11 else "R")
            _b[z] = t
            _b[al] = nc
            _b[pln] = (old_p := _b[pln]) + pm
            if res := _dfs(nz, nxt, rem2 - 1, nsl):
                return ch + res
            _b[pln] = old_p
            _b[al] = old_c
            _b[nz] = t


def solve_board(b):
    _b = _B
    _b[16:] = (0, 0, 0, 0, 0, 0, 0, 0, 0)
    inv = seen = z0 = md0 = 0
    for i, t in enumerate(b):
        _b[i] = t
        if t:
            inv ^= (seen >> t).bit_count()
            seen |= 1 << t
            r, c = i >> 2, i & 3
            gr, gc = GOAL_R[t], GOAL_C[t]
            md0 += abs(r - gr) + abs(c - gc)
            if gr == r:
                _b[16 + r] += (gc + 1) * P5[c]
            if gc == c:
                _b[20 + c] += (gr + 1) * P5[r]
        else:
            z0 = i
    if ((inv + (z0 >> 2)) & 1) == 0:
        return "unsolvable"
    if md0 <= 1:
        return "" if not md0 else ("D" if z0 == 11 else "R")

    if not _LC0:
        _init()

    h0 = md0 + sum(map(_LC0.__getitem__, _b[16:24])) - 384
    es0 = _START[z0]
    bound = h0
    while True:
        if res := _dfs(z0, es0, bound - 2, bound - h0):
            return res
        bound += 2


def main():
    env = posix.environ
    in_dir = env.get(b"MAKEFUN_INPUT_DIR", b"/input")
    out_dir = env.get(b"MAKEFUN_OUTPUT_DIR", b"/output")
    for e in posix.listdir(in_dir):
        if e.endswith(b".in"):
            in_name = e
            break
    else:
        posix._exit(0)

    fd = posix.open(in_dir + b"/" + in_name, 0)
    raw = posix.read(fd, 65536)
    posix.close(fd)

    nums = tuple(map(int, raw.split()))
    cache = {}
    ans = []
    for idx in range(1, 1 + (nums[0] << 4), 16):
        k = nums[idx:idx + 16]
        res = cache.get(k)
        if res is None:
            res = solve_board(k)
            cache[k] = res
        ans.append(res)

    out_bytes = ("\n".join(ans) + "\n").encode()
    out_path = out_dir + b"/" + in_name[:-3] + b".out"
    flags = posix.O_WRONLY | posix.O_CREAT | posix.O_TRUNC
    try:
        ofd = posix.open(out_path, flags, 0o644)
    except FileNotFoundError:
        import os
        os.makedirs(out_dir, exist_ok=True)
        ofd = posix.open(out_path, flags, 0o644)
    while out_bytes:
        out_bytes = out_bytes[posix.write(ofd, out_bytes):]
    posix.close(ofd)
    posix._exit(0)


if __name__ == "__main__":
    main()
