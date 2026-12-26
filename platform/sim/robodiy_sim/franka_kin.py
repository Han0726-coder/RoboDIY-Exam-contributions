"""Kinematics of the Franka Panda (frame panda_hand, in the frame of its base) for straight moves. follow(): step by step
from the present joints (damped least squares), the elbow gives way before a joint reaches its limit. route(): where that ends
at a limit, a search over all configurations of the arm along the line. Used by env.Env for tasks synced for platform 0.5.0."""
import math
import numpy as np

A = (0.0, 0.0, 0.0, 0.0825, -0.0825, 0.0, 0.088); D = (0.333, 0.0, 0.316, 0.0, 0.384, 0.0, 0.0)          # Craig's convention
AL = (0.0, -math.pi / 2, math.pi / 2, math.pi / 2, -math.pi / 2, math.pi / 2, math.pi / 2)
CA, SA = [math.cos(a) for a in AL], [math.sin(a) for a in AL]
LO = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]); HI = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])
_c = math.cos(math.pi / 4)
HAND = np.array([[_c, _c, 0.0, 0.0], [-_c, _c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.107], [0.0, 0.0, 0.0, 1.0]])
MARGIN = 0.02                       # rad: a planned path stays this far from the joint limits
I6, I7 = np.eye(6), np.eye(7)


def fk(q):
    """(4x4 pose of the hand in the base frame, joint axes, joint origins)"""
    T = np.eye(4); Z, P = np.empty((7, 3)), np.empty((7, 3))
    for i in range(7):
        c, s, ca, sa = math.cos(q[i]), math.sin(q[i]), CA[i], SA[i]
        T = T @ np.array([[c, -s, 0.0, A[i]], [s * ca, c * ca, -sa, -D[i] * sa], [s * sa, c * sa, ca, D[i] * ca], [0.0, 0.0, 0.0, 1.0]])
        Z[i] = T[:3, 2]; P[i] = T[:3, 3]
    return T @ HAND, Z, P


def rotvec(R):
    c = max(-1.0, min(1.0, (R[0, 0] + R[1, 1] + R[2, 2] - 1.0) / 2.0)); a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    if math.pi - a < 1e-4:
        w = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0)); k = int(np.argmax(w)); v = R[:, k] + np.eye(3)[:, k]
        return a * v / np.linalg.norm(v)
    return a / (2.0 * math.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def _away(q, m=0.35):
    """a push of the elbow away from every joint limit nearer than m rad"""
    lo, hi = q - LO, HI - q
    return np.where(lo < m, (m - lo) / m, 0.0) - np.where(hi < m, (m - hi) / m, 0.0)


def solve(q, p, R, iters=40, elbow=0.0, step=None):
    """Joints near q whose hand pose is (p, R) in the base frame: (joints, found?)."""
    q = np.clip(np.array(q, float), LO, HI)
    lo, hi = np.minimum(LO + MARGIN, q), np.maximum(HI - MARGIN, q)            # an arm that stands nearer to a limit may stay there
    for it in range(iters):
        T, Z, P = fk(q); e = np.concatenate([p - T[:3, 3], rotvec(R @ T[:3, :3].T)])
        if (it or not elbow) and np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < 1e-3:
            return q, True
        J = np.vstack([np.cross(Z, T[:3, 3] - P).T, Z.T]); JJ = J @ J.T + 1e-4 * I6; dq = J.T @ np.linalg.solve(JJ, e)
        if elbow and it < 3:
            dq = dq + (I7 - J.T @ np.linalg.solve(JJ, J)) @ _away(q) * elbow
        if step is not None:
            m = float(np.max(np.abs(dq))); dq = dq * min(1.0, step / m) if m > 0 else dq
        q = np.clip(q + dq, lo, hi)
    return q, False


def follow(q, poses, jump=0.25):
    """The joint path through these hand poses [(p, R)] from the joints q, as far as it goes: (joint vectors, all?)."""
    path = []; q = np.array(q, float)
    for p, R in poses:
        n, ok = solve(q, p, R, elbow=0.05)
        if not ok or float(np.max(np.abs(n - q))) > jump:
            return path, False
        path.append(n); q = n
    return path, True


# ---------------------------------------------------------------- every configuration of the arm for one hand pose
D1, D3, D5, A4, A7, DF = 0.333, 0.316, 0.384, 0.0825, 0.088, 0.107
L24, L46 = math.hypot(A4, D3), math.hypot(A4, D5)
Q7 = np.arange(LO[6] + 0.003, HI[6], 0.06)                             # the elbow's freedom, numbered by joint 7
NG, NB = len(Q7), 8


def ik_all(p, R, q7=Q7):
    """All joint vectors that put the hand at (p, R) in the base frame, for every value of joint 7 in q7, in closed form (after
    He and Liu, 2021): shape (len(q7), 8, 7), nan where there is none: two of the wrist times two of the shoulder, and the same for
    the elbow bent to the other side, which only an arm that is almost stretched out can do. And the posture, shape
    (len(q7), 8, 2): the height of the lower one of elbow and wrist (m above the base), and how far the upper arm leans away from the hand (1: level, 0: upright)."""
    q7 = np.asarray(q7, float); n = len(q7); out = np.full((n, NB, 7), np.nan); bent = np.full((n, NB, 2), np.nan); a = q7 - math.pi / 4; dot = lambda x, y: np.einsum("ij,ij->i", x, y)
    x6 = np.cos(a)[:, None] * R[:, 0] - np.sin(a)[:, None] * R[:, 1]; z = R[:, 2]
    v26 = p - DF * z - A7 * x6 - np.array([0.0, 0.0, D1]); l26 = np.linalg.norm(v26, axis=1)          # shoulder to wrist
    c4 = (L24 ** 2 + L46 ** 2 - l26 ** 2) / (2 * L24 * L46); ok = np.abs(c4) <= 1.0
    th4 = np.arccos(np.clip(c4, -1, 1)); t = np.arccos(np.clip((l26 ** 2 + L46 ** 2 - L24 ** 2) / (2 * l26 * L46), -1, 1)); bend = math.atan2(D5, A4) + math.atan2(D3, A4)
    z6 = np.cross(z, x6); z6 /= np.linalg.norm(z6, axis=1)[:, None]; y6 = np.cross(z6, x6); vx, vy = -dot(x6, v26), -dot(y6, v26); phi = np.arctan2(vy, vx)
    for e, (q4, t4) in enumerate(((th4 + bend - 2 * math.pi, t), (bend - th4, -t))):
        if e and not (ok & (q4 < HI[3])).any(): break
        s = -l26 * np.cos(math.atan2(A4, D5) + t4) / np.hypot(vx, vy); good = ok & (np.abs(s) <= 1.0); th = np.arcsin(np.clip(s, -1, 1))
        for w, q6 in enumerate((math.pi - th - phi, th - phi)):
            q6 = np.where(q6 <= LO[5], q6 + 2 * math.pi, np.where(q6 >= HI[5], q6 - 2 * math.pi, q6))
            c6, s6 = np.cos(q6)[:, None], np.sin(q6)[:, None]; z5 = s6 * x6 + c6 * y6; x5 = c6 * x6 - s6 * y6; pf = v26 - D5 * z5
            nn = np.cross(v26, z5); nn /= np.maximum(np.linalg.norm(nn, axis=1), 1e-12)[:, None]       # the elbow's axis, up to its sign
            v24 = [pf + A4 * np.cross(z5, g * nn) for g in (1.0, -1.0)]; far = np.abs(np.linalg.norm(v24[0], axis=1) - L24) > np.abs(np.linalg.norm(v24[1], axis=1) - L24)
            z4 = np.where(far[:, None], -nn, nn); e1 = np.where(far[:, None], v24[1], v24[0]) / L24
            z3 = (D3 * e1 + A4 * np.cross(z4, e1)) / L24; x3 = np.cross(-z4, z3); x4 = np.cross(z5, z4); q5 = np.arctan2(-dot(z4, x5), dot(x4, x5))
            q1a, q2a = np.arctan2(z3[:, 1], z3[:, 0]), np.arccos(np.clip(z3[:, 2], -1, 1))
            for b, (q1, q2) in enumerate(((q1a, q2a), (np.where(q1a < 0, q1a + math.pi, q1a - math.pi), -q2a))):
                c1, s1, c2, s2 = np.cos(q1), np.sin(q1), np.cos(q2), np.sin(q2)
                x2 = np.stack([c1 * c2, s1 * c2, -s2], 1); z2 = np.stack([-s1, c1, np.zeros(n)], 1)
                Q = np.stack([q1, q2, np.arctan2(dot(z2, x3), dot(x2, x3)), q4, q5, q6, q7], 1); Q[~good] = np.nan; out[:, 4 * e + 2 * w + b] = Q; bent[:, 4 * e + 2 * w + b] = np.stack([D1 + np.minimum(v26[:, 2], e1[:, 2] * L24), -(z3 * v26)[:, :2].sum(1) / np.maximum(np.hypot(v26[:, 0], v26[:, 1]), 0.05)], 1)
    return out, bent


def reachable(p, R):
    """Is there any joint vector for this hand pose, limits kept?"""
    return bool(np.isfinite(_nodes(p, R, MARGIN)[0][..., 0]).any())


def _nodes(p, R, margin, q7=Q7, floor=None):
    """The joint vectors for this hand pose that keep `margin` from the limits (nan elsewhere), and how much each is to be avoided."""
    Q, bent = ik_all(p, R, q7); Q[~(np.isfinite(Q).all(-1) & (Q > LO + margin).all(-1) & (Q < HI - margin).all(-1))] = np.nan
    return Q, _avoid(Q, bent, floor)


def _avoid(Q, bent, floor=None):
    """What a joint vector is to be avoided for, added up: up to 1 for each joint nearer than 0.3 rad to a limit; up to 1 each for joints 3 and 5 turned far from
    zero (a twisted elbow or a flipped wrist, which soon ends at a limit); up to 1 for an upper arm that leans far back; 0.5 for each 0.1 m of elbow or wrist below
    `floor` (m above the base). The posture in which an episode begins has 0."""
    m = np.minimum(Q - LO, HI - Q)
    with np.errstate(invalid="ignore"):
        c = (np.clip((0.3 - m) / 0.3, 0, None) ** 2).sum(-1) + (Q[..., 2] ** 2 + Q[..., 4] ** 2) / 8.4 + np.clip((bent[..., 1] - 0.5) / 0.5, 0, 1)
        if floor is not None: c = c + np.clip((floor - bent[..., 0]) / 0.2, 0, 2)
    return np.where(np.isfinite(c), c, np.inf)


def avoid(q, floor=None):
    """The same for one joint vector."""
    _, Z, P = fk(q); w = P[4]
    return float(_avoid(np.asarray(q, float), np.array([min(P[3][2], w[2]), -float(Z[2][:2] @ w[:2]) / max(math.hypot(w[0], w[1]), 0.05)]), floor))


def _dist(a, b):
    with np.errstate(invalid="ignore"): d = np.abs(a - b).max(-1)
    return np.where(np.isfinite(d), d, np.inf)


JUMP = 0.35                                                            # rad: neighbouring joint vectors differ by no more


def _elbow(C, Q, P, w):
    """The cheapest way to each joint vector of waypoint w by moving the elbow alone, the hand at rest."""
    for _ in range(3):
        new = False
        for rng, s in ((range(1, NG), -1), (range(NG - 2, -1, -1), 1)):
            for k in rng:
                if not np.isfinite(C[k + s]).any(): continue
                for b in range(NB):
                    if not np.isfinite(Q[k, b, 0]): continue
                    d = _dist(Q[k + s], Q[k, b]); c = np.where(d <= JUMP, C[k + s] + d + 0.02, np.inf); j = int(np.argmin(c))
                    if c[j] < C[k, b] - 1e-9: C[k, b] = c[j]; P[k, b] = (w, k + s, j); new = True
        if not new: return


def _sweep(C, Qs, Ls, order, first=JUMP):
    """Dynamic programming over the waypoints in this order, from the costs C at the first: costs and where from, per waypoint."""
    share = 1.0 / len(Qs); Cs, Ps = {}, {}; P = np.full((NG, NB, 3), -1); _elbow(C, Qs[order[0]], P, order[0]); Cs[order[0]], Ps[order[0]] = C, P
    for i, (v, w) in enumerate(zip(order[:-1], order[1:])):
        jump = first if i == 0 else JUMP
        Q, L, N, P = Qs[w], Ls[w], np.full((NG, NB), np.inf), np.full((NG, NB, 3), -1)
        for s in (0, -1, 1, -2, 2):
            a, b = max(0, s), min(NG, NG + s)                          # to row k from row k - s of the waypoint before
            for f in range(NB):
                if not np.isfinite(C[a - s:b - s, f]).any(): continue
                d = _dist(Q[a:b], Qs[v][a - s:b - s, f][:, None]); c = np.where(d <= jump, C[a - s:b - s, f][:, None] + d + share * L[a:b], np.inf); m = c < N[a:b] - 1e-9
                if m.any():
                    r, t = np.nonzero(m); N[a:b][r, t] = c[r, t]; P[a:b][r, t] = np.stack([np.full(len(r), v), r + a - s, np.full(len(r), f)], 1)
        if not np.isfinite(N).any(): break
        if w % 4 == 0 or w == order[-1]: _elbow(N, Q, P, w)
        C = N; Cs[w], Ps[w] = C, P
    return Cs, Ps


def _back(Ps, Qs, w, k, b, W):
    out = []
    while k >= 0:
        out.append((w / W, Qs[w][k, b])); w, k, b = (int(x) for x in Ps[w][k, b])
    return out


def route(q0, pose, W, safe=None, floor=None, better=False):
    """A way through the arm's configurations that keeps the hand on its line all the time: pose(u) -> (p, R) in the base frame, u from 0 to 1, looked at in W + 1
    places. Returns ([(u, joints)], None); if there is none, the way with one change of the arm's configuration off the line, for which safe(ua, qa, ub, qb) must hold:
    ([(u, joints)], index of the entry before the change); else (the way as far as the arm can go, -1). Among the ways it takes one with little movement of the
    joints that ends with room to go on: away from the joint limits, elbow and wrist above `floor` (m above the base). better: change the configuration also where
    it is not needed, if the arm ends in a clearly better posture."""
    q0 = np.asarray(q0, float); q7 = Q7.copy(); q7[int(np.argmin(np.abs(Q7 - q0[6])))] = q0[6]          # the present joints are among those looked at
    Qs, Ls = (list(x) for x in zip(*[_nodes(*pose(w / W), MARGIN if w else 0.0, q7, floor) for w in range(W + 1)]))
    k0 = int(np.argmin(np.abs(q7 - q0[6])))
    if not (_dist(Qs[0][k0], q0) < 0.05).any(): Qs[0][k0, 0] = q0; Ls[0][k0, 0] = avoid(q0, floor)       # stretched out to its limit, the arm may stand a hair off the line
    d0 = _dist(Qs[0], q0)
    if d0.min() > JUMP:                                                 # next to a singularity of the shoulder: joints 1 and 3 may differ a lot while the hand stands still
        p, _ = pose(0.0)
        for k, b in zip(*np.nonzero(d0 <= 1.5)):
            if max(float(np.linalg.norm(fk(q0 + (Qs[0][k, b] - q0) * f)[0][:3, 3] - p)) for f in (0.25, 0.5, 0.75)) < 0.002: d0[k, b] = 0.3
    C0 = np.where(d0 <= JUMP, d0, np.inf); Cs, Ps = _sweep(C0, Qs, Ls, list(range(W + 1)), 0.6); far = max((w for w in Cs if np.isfinite(Cs[w]).any()), default=-1)
    if far == W:
        e = Cs[W] + 2.0 * Ls[W]; k, b = np.unravel_index(int(np.argmin(e)), e.shape); whole = [(0.0, q0)] + _back(Ps, Qs, W, k, b, W)[::-1], None
        if not better or safe is None: return whole
    enough = float(e.min()) - 0.6 if far == W else np.inf

    def part():
        if far == W: return whole
        if far <= 0: return [(0.0, q0)], -1
        k, b = np.unravel_index(int(np.argmin(Cs[far])), Cs[far].shape); return [(0.0, q0)] + _back(Ps, Qs, far, k, b, W)[::-1], -1
    if safe is None or far < 0 or not np.isfinite(Qs[W][..., 0]).any():
        return part()
    Bs, Pb = _sweep(np.where(np.isfinite(Qs[W][..., 0]), 2.0 * Ls[W], np.inf), Qs, Ls, list(range(W, -1, -1)))
    pairs = [(w, w) for w in range(W + 1) if w in Cs and w in Bs] + [(a, b) for a in sorted({0, far, far // 2}) if a in Cs for b in sorted({min(Bs), W}) if b in Bs and b > a]
    best = []
    for wa, wb in pairs:                                                # the cheapest few on both sides
        A = [(Cs[wa][k, b], k, b) for k, b in zip(*np.nonzero(np.isfinite(Cs[wa])))]; B = [(Bs[wb][k, b], k, b) for k, b in zip(*np.nonzero(np.isfinite(Bs[wb])))]
        for ca, ka, ba in sorted(A)[:3]:
            for cb, kb, bb in sorted(B)[::max(1, len(B) // 12)][:12]:
                best.append((ca + cb + 0.5 * float(np.abs(Qs[wa][ka, ba] - Qs[wb][kb, bb]).max()), wa, int(ka), int(ba), wb, int(kb), int(bb)))
    for c, wa, ka, ba, wb, kb, bb in sorted(best)[:240]:
        if c > enough: break
        if safe(wa / W, Qs[wa][ka, ba], wb / W, Qs[wb][kb, bb]):
            a = [(0.0, q0)] + _back(Ps, Qs, wa, ka, ba, W)[::-1]; return a + _back(Pb, Qs, wb, kb, bb, W), len(a) - 1
    return part()


def entries(pose, W, floor=None):
    """The joint vectors at the beginning of the line pose(u) from which the arm can follow it to its end, the best first."""
    Qs, Ls = (list(x) for x in zip(*[_nodes(*pose(w / W), MARGIN, Q7, floor) for w in range(W + 1)]))
    if not np.isfinite(Ls[W]).any(): return []
    Bs, _ = _sweep(np.where(np.isfinite(Ls[W]), Ls[W], np.inf), Qs, Ls, list(range(W, -1, -1)))
    if 0 not in Bs: return []
    c = Bs[0] + Ls[0]; return [Qs[0][k, b] for k, b in sorted(zip(*np.nonzero(np.isfinite(c))), key=lambda x: c[x])]


def timed(way, pose, seconds, change=None, rate=0.8, hz=30.0, load=None, v=0.25):
    """The way of route() as joint vectors at hz per second, the hand on its line, easing in and out: [(u, joints)]. seconds: for the whole line; no joint is faster
    than about rate (rad/s; 1.5 times that in the middle). change: index of the entry before a change of configuration, which is driven in joint space; there no point of
    the hand's load (load: points in the hand's frame, m) is faster than about v (m/s; 1.5 times that in the middle)."""
    fine = [(way[0][0], way[0][1])]; off = set()

    def on_line(u, q):
        p, R = pose(u); s, ok = solve(q, p, R)
        return s if ok and float(np.max(np.abs(s - q))) < 0.2 else q

    def add(u, q, depth=0):
        (u0, q0) = fine[-1]
        if depth < 5 and float(np.max(np.abs(q - q0))) > 0.05:         # joints that move fast: look more closely
            um = (u0 + u) / 2; add(um, on_line(um, (q0 + q) / 2), depth + 1)
        fine.append((u, q))
    for i, ((ua, qa), (ub, qb)) in enumerate(zip(way[:-1], way[1:])):
        n = max(1, int(math.ceil(hz * max(seconds * abs(ub - ua), float(np.max(np.abs(qb - qa))) / rate))))
        for j in range(1, n + 1):
            u, q = ua + (ub - ua) * j / n, qa + (qb - qa) * j / n
            if i == change: off.add(len(fine)); fine.append((u, q))
            else: add(u, on_line(u, q))

    def carried(q):
        T = fk(q)[0]; return T[:3, 3] + np.asarray(load) @ T[:3, :3].T
    way_off = {k: float(np.linalg.norm(carried(fine[k][1]) - carried(fine[k - 1][1]), axis=1).max()) for k in off} if load is not None else {}
    t = np.concatenate([[0.0], np.cumsum([max(seconds * abs(b[0] - a[0]), float(np.max(np.abs(b[1] - a[1]))) / rate, way_off.get(k + 1, 0.0) / v, 1e-6) for k, (a, b) in enumerate(zip(fine[:-1], fine[1:]))])])
    N = max(1, int(math.ceil(hz * t[-1]))); out = []
    for j in range(N):
        x = (j + 1) / N; x = x * x * (3 - 2 * x) * t[-1]; k = min(int(np.searchsorted(t, x, side="right")) - 1, len(fine) - 2); f = min(1.0, (x - t[k]) / (t[k + 1] - t[k]))
        out.append((fine[k][0] + (fine[k + 1][0] - fine[k][0]) * f, fine[k][1] + (fine[k + 1][1] - fine[k][1]) * f))
    return out
