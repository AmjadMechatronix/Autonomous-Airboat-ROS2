"""A* global path, pure pursuit and DWA local avoidance. ENU metres.

Obstacles are (x, y, radius) or (x, y, radius, vx, vy).
"""

import heapq
import math

from airboat_control.pid import wrap

BOAT_RADIUS = 1.02       # enclosing circle of the 1.80 x 0.97 m footprint
CLEARANCE = 2.0          # required gap between hull circle and obstacle edge
MARGIN = 0.8             # extra planning margin for tracking error


def keep_out(radius: float) -> float:
    return radius + BOAT_RADIUS + CLEARANCE


def segment_clear(a, b, obstacles, margin=MARGIN) -> bool:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    for ox, oy, r, *_ in obstacles:
        t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((ox - a[0]) * dx + (oy - a[1]) * dy) / length2))
        if math.hypot(a[0] + t * dx - ox, a[1] + t * dy - oy) < keep_out(r) + margin:
            return False
    return True


def astar(start, goal, obstacles, cell=1.0, pad=20.0):
    """Return a list of points from start to goal, or None if there is no path."""
    if segment_clear(start, goal, obstacles):
        return [start, goal]
    x0 = min(start[0], goal[0]) - pad
    y0 = min(start[1], goal[1]) - pad
    nx = int((max(start[0], goal[0]) + pad - x0) / cell) + 1
    ny = int((max(start[1], goal[1]) + pad - y0) / cell) + 1
    point = lambda n: (x0 + n[0] * cell, y0 + n[1] * cell)
    index = lambda p: (round((p[0] - x0) / cell), round((p[1] - y0) / cell))
    free = lambda p: all(math.hypot(p[0] - o[0], p[1] - o[1]) >= keep_out(o[2]) + MARGIN for o in obstacles)
    src, dst = index(start), index(goal)
    queue, cost, parent = [(0.0, src)], {src: 0.0}, {}
    while queue:
        _, node = heapq.heappop(queue)
        if node == dst:
            path = [goal]
            while node in parent:
                node = parent[node]
                path.append(point(node))
            path[-1] = start
            return smooth(path[::-1], obstacles)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nxt = (node[0] + dx, node[1] + dy)
                if nxt == node or not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny):
                    continue
                if nxt != dst and not free(point(nxt)):
                    continue
                g = cost[node] + math.hypot(dx, dy)
                if g < cost.get(nxt, math.inf):
                    cost[nxt], parent[nxt] = g, node
                    heapq.heappush(queue, (g + math.hypot(dst[0] - nxt[0], dst[1] - nxt[1]), nxt))
    return None


def smooth(path, obstacles):
    """Drop points that can be skipped by a clear straight line."""
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not segment_clear(path[i], path[j], obstacles):
            j -= 1
        out.append(path[j])
        i = j
    return out


def cross_track(pos, path) -> float:
    best = math.inf
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        l2 = dx * dx + dy * dy or 1e-9
        t = max(0.0, min(1.0, ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / l2))
        best = min(best, math.hypot(pos[0] - a[0] - t * dx, pos[1] - a[1] - t * dy))
    return best


def pure_pursuit(pos, path, lookahead) -> float:
    """Heading [rad] to the point `lookahead` metres along the path from the closest point."""
    best, seg, tbest = math.inf, 0, 0.0
    for i, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        l2 = dx * dx + dy * dy or 1e-9
        t = max(0.0, min(1.0, ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / l2))
        d = math.hypot(pos[0] - a[0] - t * dx, pos[1] - a[1] - t * dy)
        if d < best:
            best, seg, tbest = d, i, t
    remaining, target = lookahead, path[-1]
    for i in range(seg, len(path) - 1):
        a, b = path[i], path[i + 1]
        start = tbest if i == seg else 0.0
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if length * (1 - start) >= remaining:
            f = start + remaining / length
            target = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            break
        remaining -= length * (1 - start)
    return math.atan2(target[1] - pos[1], target[0] - pos[0])


def dwa(pos, velocity, heading, desired_heading, speed, obstacles, horizon=8.0, dt=0.4):
    """Return (speed_sp, heading_sp) that keeps the clearance while staying near desired_heading.

    Candidates are heading/speed pairs rolled out with first-order heading and
    velocity lags, so momentum and sideslip are represented.
    """
    best, best_score, safest, safest_gap = None, -math.inf, None, -math.inf
    for k in range(-12, 13):
        hsp = wrap(desired_heading + k * math.radians(10))
        for vsp in (speed, 0.6 * speed, 0.3 * speed):
            x, y = pos
            vx, vy = velocity
            psi, gap, t = heading, math.inf, 0.0
            while t < horizon:
                t += dt
                psi = wrap(psi + max(-0.5, min(0.5, wrap(hsp - psi))) * dt)
                vx += (vsp * math.cos(psi) - vx) * dt / 2.0
                vy += (vsp * math.sin(psi) - vy) * dt / 2.0
                x, y = x + vx * dt, y + vy * dt
                for ox, oy, r, *v in obstacles:
                    ovx, ovy = v if v else (0.0, 0.0)
                    gap = min(gap, math.hypot(x - ox - ovx * t, y - oy - ovy * t) - keep_out(r))
            score = -abs(wrap(hsp - desired_heading)) + 0.5 * vsp / speed - 0.1 * abs(wrap(hsp - heading))
            if gap > MARGIN and score > best_score:
                best, best_score = (vsp, hsp), score
            if gap > safest_gap:
                safest, safest_gap = (vsp, hsp), gap
    return best or safest
