import os

GOAL_STATE = 0x123456789ABCDEF0
GOAL_R = (3, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3)
GOAL_C = (3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2)
SHIFTS = (60, 56, 52, 48, 44, 40, 36, 32, 28, 24, 20, 16, 12, 8, 4, 0)

# Seed Canonical Goal-Ball at radius 1 (3 states, zero startup cost)
_S1 = GOAL_STATE ^ (0xC << 16) ^ 0xC
_S2 = GOAL_STATE ^ (0xF << 4) ^ 0xF
BALL = {GOAL_STATE: "", _S1: "D", _S2: "R"}
_CUR_R = 1
_BUCKETS = ([(_S1, 11, "D")], [], [(_S2, 14, "R")], [])

_READY = False
LC_TBL = ()
MOVES = ()
LEAF_MOVES = ()
LM_TBL = ()
RSLOT = ()
CSLOT = ()
_BACK_SPECS = ()


def _init():
    global _READY, LC_TBL, MOVES, LEAF_MOVES, LM_TBL, RSLOT, CSLOT, _BACK_SPECS
    if _READY:
        return

    m_m4, m_p1, m_m1, m_p4 = [0] * 16, [0] * 16, [0] * 16, [0] * 16
    for p in range(16):
        if p >= 4:
            m_m4[p] = 0xF << ((19 - p) * 4)
        if (p & 3) < 3:
            m_p1[p] = 0xF << ((14 - p) * 4)
        if (p & 3) > 0:
            m_m1[p] = 0xF << ((16 - p) * 4)
        if p < 12:
            m_p4[p] = 0xF << ((11 - p) * 4)
    _BACK_SPECS = (
        (0, 3, -4, "D", tuple(m_m4), 16, 0),
        (1, 2, 1, "L", tuple(m_p1), 0, 4),
        (2, 1, -1, "R", tuple(m_m1), 4, 0),
        (3, 0, 4, "U", tuple(m_p4), 0, 16),
    )

    # Sparse exact Linear Conflict table over reachable 4-slot codes (2 * (k - LIS))
    lc = [0] * 4096
    vals = (1, 2, 3, 4)
    for s0 in (9, 6, 3):
        for s1 in (6, 3, 0):
            if s0 > s1:
                for a in vals:
                    for b in range(1, a):
                        lc[(a << s0) | (b << s1)] = 2
    triples = ((9, 6, 3), (9, 6, 0), (9, 3, 0), (6, 3, 0))
    for a in vals:
        for b in vals:
            if b != a:
                for c in vals:
                    if c != a and c != b and not (a < b < c):
                        v = 4 if (a > b > c) else 2
                        for s0, s1, s2 in triples:
                            lc[(a << s0) | (b << s1) | (c << s2)] = v
    for a in vals:
        for b in vals:
            if b != a:
                for c in vals:
                    if c != a and c != b:
                        d = 10 - a - b - c
                        if not (a < b < c < d):
                            t0, t1, t2 = a, 9, 9
                            for x in (b, c, d):
                                if x < t0:
                                    t0 = x
                                elif x < t1:
                                    t1 = x
                                elif x < t2:
                                    t2 = x
                            lc[(a << 9) | (b << 6) | (c << 3) | d] = (3 - (t1 < 9) - (t2 < 9)) << 1
    LC_TBL = tuple(lc)

    slot_sh = (9, 6, 3, 0)
    rslot, cslot = [], []
    for k in range(4):
        sh = slot_sh[k]
        rs, cs = [0] * 16, [0] * 16
        for t in range(1, 16):
            rs[t] = (GOAL_C[t] + 1) << sh
            cs[t] = (GOAL_R[t] + 1) << sh
        rslot.append(tuple(rs))
        cslot.append(tuple(cs))
    RSLOT = tuple(rslot)
    CSLOT = tuple(cslot)

    # DisjointLastMove 2-bit state transition table: LM_TBL[z][lmb][t] -> nlmb
    lm_all = []
    for z in range(16):
        b12 = 1 if z < 12 else 0
        b15 = 2 if (z & 3) != 3 else 0
        by_lmb = []
        for lmb in range(4):
            row = [lmb] * 16
            row[12] = (lmb & 2) | b12
            row[15] = (lmb & 1) | b15
            by_lmb.append(tuple(row))
        lm_all.append(tuple(by_lmb))
    LM_TBL = tuple(lm_all)

    goal_c4 = (7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6)
    all_moves = [()] * 80
    all_leaf = [()] * 80
    for z in range(16):
        zr, zc = z >> 2, z & 3
        sh_z = SHIFTS[z]
        dirs = []
        if zr < 3:
            dirs.append((0, 3, z + 4, "D", GOAL_R, zr, zr + 1, rslot[zc], 4 + zc, cslot[zr + 1], cslot[zr], goal_c4, 1))
        if zc > 0:
            dirs.append((1, 2, z - 1, "L", goal_c4, 4 + zc, 3 + zc, cslot[zr], zr, rslot[zc - 1], rslot[zc], GOAL_R, -1))
        if zc < 3:
            dirs.append((2, 1, z + 1, "R", goal_c4, 4 + zc, 5 + zc, cslot[zr], zr, rslot[zc + 1], rslot[zc], GOAL_R, 1))
        if zr > 0:
            dirs.append((3, 0, z - 4, "U", GOAL_R, zr, zr - 1, rslot[zc], 4 + zc, cslot[zr - 1], cslot[zr], goal_c4, -1))

        built, built_leaf = [], []
        for op, opp, nz, ch, gl, lto, lfr, stbl, pln, ps_fr, ps_to, pgl, dir_sign in dirs:
            sh_n = SHIFTS[nz]
            nz_op = nz * 5 + op
            min_dh = [0] * 16
            xr_t = [0] * 16
            det = [None] * 16
            for t in range(1, 16):
                gt = gl[t]
                mdd = (-1 if lto >= gt else 1) if dir_sign > 0 else (-1 if lto <= gt else 1)
                xrv = (t << sh_z) | (t << sh_n)
                xr_t[t] = xrv
                if gt == lto:
                    min_dh[t] = -1
                    aline = lto
                    sm = stbl[t]
                elif gt == lfr:
                    min_dh[t] = -1
                    aline = lfr
                    sm = stbl[t]
                else:
                    min_dh[t] = mdd
                    aline = -1
                    sm = 0
                pm = (ps_fr[t] ^ ps_to[t]) if pgl[t] == pln else 0
                det[t] = (mdd, xrv, aline, sm, pln, pm, nz_op, ch)
            mdh_tup = tuple(min_dh)
            built.append((opp, (nz, mdh_tup, tuple(det))))
            built_leaf.append((opp, (nz, mdh_tup, tuple(xr_t), ch)))

        for prev_op in range(5):
            all_moves[z * 5 + prev_op] = tuple(spec for opp, spec in built if prev_op != opp)
            all_leaf[z * 5 + prev_op] = tuple(spec for opp, spec in built_leaf if prev_op != opp)
    MOVES = tuple(all_moves)
    LEAF_MOVES = tuple(all_leaf)
    _READY = True


def expand_ball(target_r):
    """Incrementally expands exact canonical D<L<R<U Goal-Ball up to radius target_r."""
    global _CUR_R, _BUCKETS
    if target_r <= _CUR_R:
        return
    ball = BALL
    buckets = _BUCKETS
    specs = _BACK_SPECS
    for _ in range(_CUR_R + 1, target_r + 1):
        nxt = ([], [], [], [])
        for idx, skip, dp, ch, masks, rsh, lsh in specs:
            dst_add = nxt[idx].append
            if rsh:
                for b_idx in range(4):
                    if b_idx != skip:
                        for st, p, path in buckets[b_idx]:
                            m = masks[p]
                            if m:
                                x = st & m
                                nst = st ^ x ^ (x >> rsh)
                                if nst not in ball:
                                    np = ch + path
                                    ball[nst] = np
                                    dst_add((nst, p + dp, np))
            else:
                for b_idx in range(4):
                    if b_idx != skip:
                        for st, p, path in buckets[b_idx]:
                            m = masks[p]
                            if m:
                                x = st & m
                                nst = st ^ x ^ (x << lsh)
                                if nst not in ball:
                                    np = ch + path
                                    ball[nst] = np
                                    dst_add((nst, p + dp, np))
        buckets = nxt
    _BUCKETS = buckets
    _CUR_R = target_r


def solve_board(b, st0, z0, batch_size, tt):
    hit = BALL.get(st0)
    if hit is not None:
        return hit

    inv = 0
    seen = 0
    for t in b:
        if t:
            inv ^= (seen >> t).bit_count()
            seen |= 1 << t
    if ((inv + (z0 >> 2)) & 1) == 0:
        return "unsolvable"

    _init()

    md0 = p12 = p15 = 0
    codes = [0] * 8
    for i, t in enumerate(b):
        if t:
            r, c = i >> 2, i & 3
            gr, gc = GOAL_R[t], GOAL_C[t]
            md0 += abs(r - gr) + abs(c - gc)
            if gr == r:
                codes[r] |= RSLOT[c][t]
            if gc == c:
                codes[4 + c] |= CSLOT[r][t]
            if t == 12:
                p12 = i
            elif t == 15:
                p15 = i

    lc_tbl = LC_TBL
    lines = [lc_tbl[c] for c in codes]
    lc0 = sum(lines)
    lmb0 = (1 if p12 < 12 else 0) | (2 if (p15 & 3) != 3 else 0)
    lm0 = 2 if (lmb0 == 3 and not (lines[2] | lines[6])) else 0
    h0 = md0 + lc0 + lm0

    init_r = h0 if h0 <= 6 else (7 if batch_size >= 16 else 6)
    if init_r > _CUR_R:
        expand_ball(init_r)
        hit = BALL.get(st0)
        if hit is not None:
            return hit

    ball_get = BALL.get
    tt_get = tt.get
    moves_tbl = MOVES
    leaf_tbl = LEAF_MOVES
    lm_tbl = LM_TBL
    rad = _CUR_R

    def dfs(z, zop, st, rem, md, lc, lmb):
        rem1 = rem - 1
        hlc = md + lc
        if rem1 == rad:
            lim = rad - hlc
            for nz, min_dh, xr_t, ch in leaf_tbl[zop]:
                t = b[nz]
                if min_dh[t] <= lim:
                    suf = ball_get(st ^ xr_t[t])
                    if suf is not None:
                        return ch + suf
            return None

        lim = rem1 - hlc
        lm_z = lm_tbl[z][lmb]
        for nz, min_dh, det in moves_tbl[zop]:
            t = b[nz]
            if min_dh[t] > lim:
                continue
            mdd, xrv, aline, sm, pln, pm, nz_op, ch = det[t]
            nmd = md + mdd
            nlmb = lm_z[t]

            if aline >= 0:
                old_v = lines[aline]
                old_c = codes[aline]
                nc = old_c ^ sm
                nv = lc_tbl[nc]
                nlc = lc + nv - old_v
                if nlmb != 3:
                    nlm = 0
                elif aline == 2:
                    nlm = 0 if (nv | lines[6]) else 2
                elif aline == 6:
                    nlm = 0 if (lines[2] | nv) else 2
                else:
                    nlm = 0 if (lines[2] | lines[6]) else 2
                if nmd + nlc + nlm <= rem1:
                    nst = st ^ xrv
                    if rem1 <= nmd + nlc or tt_get(nst, 0) < rem1:
                        b[z], b[nz] = t, 0
                        codes[aline] = nc
                        lines[aline] = nv
                        if pm:
                            codes[pln] ^= pm
                            res = dfs(nz, nz_op, nst, rem1, nmd, nlc, nlmb)
                            codes[pln] ^= pm
                        else:
                            res = dfs(nz, nz_op, nst, rem1, nmd, nlc, nlmb)
                        lines[aline] = old_v
                        codes[aline] = old_c
                        b[z], b[nz] = 0, t
                        if res is not None:
                            return ch + res
            else:
                nlm = 0 if (nlmb != 3 or lines[2] or lines[6]) else 2
                if nmd + lc + nlm <= rem1:
                    nst = st ^ xrv
                    if rem1 <= nmd + lc or tt_get(nst, 0) < rem1:
                        b[z], b[nz] = t, 0
                        if pm:
                            codes[pln] ^= pm
                            res = dfs(nz, nz_op, nst, rem1, nmd, lc, nlmb)
                            codes[pln] ^= pm
                        else:
                            res = dfs(nz, nz_op, nst, rem1, nmd, lc, nlmb)
                        b[z], b[nz] = 0, t
                        if res is not None:
                            return ch + res

        if rem > hlc:
            tt[st] = rem
        return None

    bound = h0
    prev_tt = tt_get(st0, 0)
    if prev_tt >= bound:
        bound = prev_tt + 2
    zop0 = z0 * 5 + 4
    while True:
        slack = bound - h0
        if slack >= 6 and bound >= 22:
            tr = 11 if (slack >= 10 and bound >= 29) else (9 if (slack >= 8 and bound >= 26) else 8)
            if tr > _CUR_R:
                expand_ball(tr)
                hit = ball_get(st0)
                if hit is not None:
                    return hit
        rad = _CUR_R
        min_b = rad + 1 + (((rad + 1) ^ md0) & 1)
        if bound < min_b:
            bound = min_b
            continue
        ans = dfs(z0, zop0, st0, bound, md0, lc0, lmb0)
        if ans is not None:
            return ans
        bound += 2


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    in_name = None
    for e in os.listdir(in_dir):
        if e.endswith(".in"):
            in_name = e
            break
    if in_name is None:
        return

    fd = os.open(in_dir + "/" + in_name, os.O_RDONLY)
    raw = os.read(fd, 65536)
    if len(raw) == 65536:
        chunks = [raw]
        while True:
            more = os.read(fd, 65536)
            if not more:
                break
            chunks.append(more)
        raw = b"".join(chunks)
    os.close(fd)

    nums = list(map(int, raw.split()))
    t = nums[0]
    cache = {GOAL_STATE: ""}
    tt = {}
    ans = []
    idx = 1
    for _ in range(t):
        b = nums[idx:idx + 16]
        idx += 16
        st = 0
        z0 = 0
        for k in range(16):
            v = b[k]
            st = (st << 4) | v
            if not v:
                z0 = k
        res = cache.get(st)
        if res is None:
            res = solve_board(b, st, z0, t, tt)
            cache[st] = res
        ans.append(res)

    out_bytes = ("\n".join(ans) + "\n").encode()
    out_path = out_dir + "/" + in_name[:-3] + ".out"
    flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC
    try:
        ofd = os.open(out_path, flags, 0o644)
    except FileNotFoundError:
        os.makedirs(out_dir, exist_ok=True)
        ofd = os.open(out_path, flags, 0o644)
    pos = 0
    end = len(out_bytes)
    while pos < end:
        pos += os.write(ofd, out_bytes[pos:])
    os.close(ofd)
    os._exit(0)


if __name__ == "__main__":
    main()
