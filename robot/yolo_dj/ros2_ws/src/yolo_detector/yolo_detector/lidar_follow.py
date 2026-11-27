"""lidar_follow -- pure math for lidar-based following and proximity stop.

No ROS imports on purpose: everything here is unit-tested on a laptop with
numpy alone (see test/test_lidar_follow.py). base_scanner.py feeds it the raw
/scan arrays and the bbox, and applies the results through base_safety.

Conventions
  * angles are radians in the base_link frame: x forward, counter-clockwise
    positive (REP-103). A person on the RIGHT of the image has a NEGATIVE
    bearing.
  * /scan: ranges[i] is at angle_min + i * angle_increment. The robot's merged
    scan runs -pi .. +pi with 960 beams and is already in base_link.
"""
import math

import numpy as np


# ------------------------------------------------------------------ bearing
def bearing_from_bbox(x1, x2, fx, cx0, head_yaw=0.0):
    """Horizontal bearing [rad] of a bbox centre, in the robot frame.

    Pinhole model: the pixel column cx sits at angle atan2(cx - cx0, fx) to
    the RIGHT of the optical axis. Image-right is clockwise for the robot,
    hence the sign flip. head_yaw (head_joint2, CCW positive) is added so a
    turned head still yields a base-frame bearing.
    """
    cx = (float(x1) + float(x2)) / 2.0
    return -math.atan2(cx - float(cx0), float(fx)) + float(head_yaw)


# ------------------------------------------------------------ scan helpers
def scale_intrinsics(fx, cx, src_width, dst_width):
    """fx, cx of a src_width-wide camera image, expressed for the same image
    resized to dst_width (aspect kept). Pixel-centre convention is ignored:
    the half-pixel shift is far below one lidar beam."""
    s = float(dst_width) / float(src_width)
    return fx * s, cx * s


def _index_of(angle, angle_min, angle_inc, n):
    """Beam index for an angle, wrapped into [0, n)."""
    i = int(round((angle - angle_min) / angle_inc))
    return i % n


def _window_indices(centre, half_width, angle_min, angle_inc, n):
    if 2.0 * half_width >= (n - 1) * angle_inc:     # tolerant: real scans are not exactly 2*pi/n
        # full circle: lo and hi wrap to the same beam, which would select ONE
        # beam instead of all of them (found 2026-10-12 with the escape body check)
        return np.arange(n)
    lo = centre - half_width
    hi = centre + half_width
    i_lo = _index_of(lo, angle_min, angle_inc, n)
    i_hi = _index_of(hi, angle_min, angle_inc, n)
    if i_lo <= i_hi:
        return np.arange(i_lo, i_hi + 1)
    # window wraps past +pi/-pi
    return np.concatenate([np.arange(i_lo, n), np.arange(0, i_hi + 1)])


def lidar_distance_at(ranges, angle_min, angle_inc, bearing, half_width,
                      percentile, r_min, r_max, min_valid=3):
    """Distance [m] to the object seen at `bearing`, or None.

    Takes all finite beams inside bearing +- half_width that lie in
    (r_min, r_max) and returns the `percentile` quantile (0..1) of them. A low
    quantile (0.2) picks the nearest cluster -- the person's legs -- while
    ignoring a single noisy beam; the median would drift toward the wall
    behind the person when the window straddles a gap between the legs.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.size
    if n == 0:
        return None
    idx = _window_indices(bearing, half_width, angle_min, angle_inc, n)
    vals = r[idx]
    vals = vals[np.isfinite(vals)]
    vals = vals[(vals > r_min) & (vals < r_max)]
    if vals.size < min_valid:
        return None
    return float(np.quantile(vals, percentile))


# ---------------------------------------------------------------- proximity
def proximity_check(ranges, angle_min, angle_inc, sector_half, stop_dist,
                    min_beams, r_min_valid, masks=()):
    """Is anything closer than stop_dist inside the forward sector?

    Returns (blocked, min_dist, min_angle). Beams below r_min_valid are the
    robot's own body/noise and are ignored; `masks` is a list of (from, to)
    angle pairs to ignore (e.g. an arm that intrudes into the scan). A block
    needs `min_beams` ADJACENT beams under stop_dist so one noisy return cannot
    stop the robot, while a thin chair leg (2-3 beams at 1 m) still does.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.size
    if n == 0:
        return False, math.inf, 0.0
    idx = _window_indices(0.0, sector_half, angle_min, angle_inc, n)
    angles = angle_min + idx * angle_inc
    vals = r[idx].copy()

    valid = np.isfinite(vals) & (vals > r_min_valid)
    for a0, a1 in masks:
        valid &= ~((angles >= a0) & (angles <= a1))
    vals[~valid] = np.inf

    if not np.any(np.isfinite(vals)):
        return False, math.inf, 0.0
    k = int(np.argmin(vals))
    min_dist = float(vals[k])
    min_angle = float(angles[k])

    close = vals < stop_dist
    # longest run of adjacent close beams
    run = best = 0
    for c in close:
        run = run + 1 if c else 0
        best = max(best, run)
    return best >= min_beams, min_dist, min_angle


class ProximityLatch:
    """Hysteresis for the proximity stop.

    Once blocked, stays blocked until min_dist has been >= release_dist for
    hold_sec continuously. Prevents stop/go chatter at the boundary.
    """

    def __init__(self, release_dist, hold_sec):
        self.release_dist = float(release_dist)
        self.hold_sec = float(hold_sec)
        self.latched = False
        self._clear_since = None

    def update(self, blocked, min_dist, now, release_dist=None):
        release = self.release_dist if release_dist is None else float(release_dist)
        if blocked:
            self.latched = True
            self._clear_since = None
            return True
        if not self.latched:
            return False
        if min_dist >= release:
            if self._clear_since is None:
                self._clear_since = now
            elif now - self._clear_since >= self.hold_sec:
                self.latched = False
                self._clear_since = None
                return False
        else:
            self._clear_since = None
        return True


# ------------------------------------------------- obstacle escape (2026-10-12)
def _wrapped(angles):
    return np.arctan2(np.sin(angles), np.cos(angles))


def _drop_self_hits(vals, angles, ignore, fill):
    """Replace beams that are the robot's own body with `fill`.

    ignore: ((a0, a1, r_max), ...) in rad / m. A beam whose angle is in
    [a0, a1] AND whose range is <= r_max is the body (measured per robot on
    2026-10-12); anything farther in the same direction is still an obstacle.
    """
    for a0, a1, rmax in ignore:
        vals[(angles >= a0) & (angles <= a1) & (vals <= rmax)] = fill
    return vals


def sector_min(ranges, angle_min, angle_inc, centre, half_width, r_min_valid,
               min_beams=2, r_cap=math.inf, ignore=()):
    """Nearest object [m] inside centre +- half_width, robust to single beams.

    Returns the smallest range that is backed by `min_beams` ADJACENT beams
    all at or below it (the same "one noisy return cannot decide" rule as
    proximity_check). Beams <= r_min_valid (robot body / noise) and
    non-finite beams count as free (r_cap). Returns r_cap when nothing is seen.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.size
    if n == 0:
        return float(r_cap)
    idx = _window_indices(centre, half_width, angle_min, angle_inc, n)
    vals = r[idx].copy()
    valid = np.isfinite(vals) & (vals > r_min_valid)
    vals[~valid] = r_cap
    vals = _drop_self_hits(vals, _wrapped(angle_min + idx * angle_inc), ignore, r_cap)
    vals = np.minimum(vals, r_cap)
    if vals.size < min_beams:
        return float(np.min(vals)) if vals.size else float(r_cap)
    # max over each run of `min_beams` adjacent beams, then min of those maxima
    k = int(min_beams)
    windows = np.lib.stride_tricks.sliding_window_view(vals, k)
    return float(np.min(np.max(windows, axis=1)))


def corridor_check(ranges, angle_min, angle_inc, length, half_width,
                   r_min_valid, min_beams=2, ignore=()):
    """Is anything inside the straight-ahead corridor the base would sweep?

    Corridor (base_link): 0 < x < length and |y| < half_width. Used while the
    escape drives straight, so a pillar the robot is passing BESIDE (outside
    the body width) does not stop it, while anything in its path does.
    Returns (blocked, nearest_x). Needs `min_beams` ADJACENT beams inside.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.size
    if n == 0:
        return False, math.inf
    a = _wrapped(angle_min + np.arange(n) * angle_inc)
    r = _drop_self_hits(r.copy(), a, ignore, np.inf)
    valid = np.isfinite(r) & (r > r_min_valid)
    with np.errstate(invalid='ignore'):     # 11-10: inf*0 경고(파일 경로가 로그에 찍힘)만 끔 -- 값은 그대로 (np.where 가 가림)
        x = np.where(valid, r * np.cos(a), np.inf)
        y = np.where(valid, r * np.sin(a), np.inf)
    inside = valid & (x > 0.0) & (x < length) & (np.abs(y) < half_width)
    run = best = 0
    for c in inside:
        run = run + 1 if c else 0
        best = max(best, run)
    nearest = float(np.min(x[inside])) if np.any(inside) else math.inf
    return best >= min_beams, nearest


def heading_clearances(ranges, angle_min, angle_inc, r_min_valid, half_width,
                       max_rad, step_rad, cap=10.0, min_hits=2, ignore=()):
    """Free run length [m] along each candidate heading in the FRONT half.

    For every heading th in [-max_rad, +max_rad] (step step_rad) a corridor of
    +-half_width is laid along th; the clearance is the distance to the
    nearest scan point inside it (`min_hits` points needed, so one noisy
    return does not close a heading), capped at `cap`. Returns a list of
    (th, clearance) sorted by th. Only the front half is considered, so
    objects behind the robot never influence the choice.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.size
    ths = np.arange(-max_rad, max_rad + 1e-9, step_rad)
    if n == 0:
        return [(float(t), float(cap)) for t in ths]
    a = _wrapped(angle_min + np.arange(n) * angle_inc)
    r = _drop_self_hits(r.copy(), a, ignore, np.inf)
    # front half only (operator 2026-10-12): points behind the robot's current
    # heading -- body, rear attachments, walls behind -- never close a heading
    valid = np.isfinite(r) & (r > r_min_valid) & (np.cos(a) > 0.0)
    x = r[valid] * np.cos(a[valid])
    y = r[valid] * np.sin(a[valid])
    out = []
    for th in ths:
        c, s = math.cos(th), math.sin(th)
        xr = x * c + y * s
        yr = -x * s + y * c
        d = np.sort(xr[(xr > 0.0) & (np.abs(yr) < half_width)])
        clear = float(d[min_hits - 1]) if d.size >= min_hits else float(cap)
        out.append((float(th), min(clear, float(cap))))
    return out


def choose_escape_heading(clearances, preferred_dir, need, min_turn_rad):
    """Pick the heading to escape along.

    Open = clearance >= need and |th| >= min_turn_rad (straight ahead is what
    stopped us). 1st choice: the open heading on the PREFERRED side (the way
    the robot was already slanting) closest to the original course; if that
    side is closed, the open heading on the OTHER side closest to the course.
    Returns (th, reason) or (None, reason) when the whole front half is closed.
    """
    open_ = [(th, c) for th, c in clearances if c >= need and abs(th) >= min_turn_rad - 1e-9]
    side = [o for o in open_ if (o[0] > 0) == (preferred_dir > 0)]
    other = [o for o in open_ if (o[0] > 0) != (preferred_dir > 0)]
    if side:
        th, c = min(side, key=lambda o: abs(o[0]))
        return th, 'preferred side open: %+.0f deg (%.1f m clear)' % (math.degrees(th), c)
    if other:
        th, c = min(other, key=lambda o: abs(o[0]))
        return th, 'preferred side blocked -> other side %+.0f deg (%.1f m clear)' % (math.degrees(th), c)
    return None, 'front 180 deg blocked (no heading with %.1f m clear)' % need


def describe_open(clearances, need):
    """Compact 'open ranges' text for the log, e.g. '-90..-60,+30..+90'."""
    spans, start, prev = [], None, None
    for th, c in clearances:
        if c >= need:
            start = th if start is None else start
            prev = th
        elif start is not None:
            spans.append((start, prev)); start = None
    if start is not None:
        spans.append((start, prev))
    return ','.join('%+.0f..%+.0f' % (math.degrees(a), math.degrees(b)) for a, b in spans) or 'none'


def sector_free_score(ranges, angle_min, angle_inc, centre, half_width,
                      r_min_valid, r_cap, ignore=()):
    """Mean free range [m] in a sector, each beam capped at r_cap.

    Used to compare "how open" the left and right sides are. Invalid beams
    count as r_cap (open), matching how the lidar reports no return.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.size
    if n == 0:
        return 0.0
    idx = _window_indices(centre, half_width, angle_min, angle_inc, n)
    vals = r[idx].copy()
    valid = np.isfinite(vals) & (vals > r_min_valid)
    vals[~valid] = r_cap
    vals = _drop_self_hits(vals, _wrapped(angle_min + idx * angle_inc), ignore, r_cap)
    return float(np.mean(np.minimum(vals, r_cap)))


def obstacle_is_person(prox_angle, prox_dist, person_bearing, person_dist,
                       person_fresh, angle_tol, dist_tol):
    """True if the proximity hit is (most likely) the locked person.

    The person-follow behaviour already works: hold while they are close,
    resume when they step back. Escape must only fire for walls, furniture,
    etc. So: a fresh person bearing/distance that matches the nearest
    proximity beam within the tolerances means "it is the person".
    """
    if not person_fresh or person_bearing is None or person_dist is None:
        return False
    da = abs(math.atan2(math.sin(prox_angle - person_bearing),
                        math.cos(prox_angle - person_bearing)))
    return da <= angle_tol and abs(prox_dist - person_dist) <= dist_tol


def choose_escape_turn(obstacle_angle, left_score, right_score, perp_tol,
                       person_bearing=None, score_margin=0.0, course_dir=None,
                       person_min_rad=math.radians(5.0)):
    """Which way to turn after backing off a non-person obstacle.

    Returns +1 (CCW / left) or -1 (CW / right), and a short reason string.

    2026-10-19 (operator): turn toward the way the robot was going, so it can
    carry on after the person:
    0a. A fresh locked person off to one side (|bearing| > person_min_rad):
        toward the person's side.
    0b. Otherwise the direction the robot was already turning (course_dir,
        e.g. the scan sweep), if known.
    Then the older rules:
    1. Approached at an angle (|obstacle_angle| > perp_tol): keep going the
       way the robot was already heading relative to the obstacle, i.e. turn
       AWAY from the side the nearest point is on. Nearest point front-left
       (+) -> the robot was heading slightly right of the wall normal ->
       turn right (-1).
    2. Head-on (|obstacle_angle| <= perp_tol): turn toward the side with more
       free space, if it is clearly more open (score_margin).
    3. Still a tie: toward the locked person's side if known, else left.
    """
    if person_bearing is not None and abs(person_bearing) > person_min_rad:
        return (1 if person_bearing > 0 else -1), \
            'toward the person (bearing %+.0f deg)' % math.degrees(person_bearing)
    if course_dir:
        return (1 if course_dir > 0 else -1), 'keep the way it was turning'
    if abs(obstacle_angle) > perp_tol:
        d = -1 if obstacle_angle > 0 else 1
        return d, 'away from obstacle side (approach angle %+.0f deg)' % math.degrees(obstacle_angle)
    if left_score > right_score + score_margin:
        return 1, 'head-on, left more open (%.2f vs %.2f m)' % (left_score, right_score)
    if right_score > left_score + score_margin:
        return -1, 'head-on, right more open (%.2f vs %.2f m)' % (right_score, left_score)
    if person_bearing is not None and abs(person_bearing) > 1e-3:
        return (1 if person_bearing > 0 else -1), 'head-on tie, toward person side'
    return 1, 'head-on tie, default left'


class EscapeBudget:
    """At most `max_attempts` escapes inside any `window_sec` window."""

    def __init__(self, max_attempts, window_sec):
        self.max_attempts = int(max_attempts)
        self.window_sec = float(window_sec)
        self._times = []

    def _prune(self, now):
        self._times = [t for t in self._times if now - t < self.window_sec]

    def can_try(self, now):
        self._prune(now)
        return len(self._times) < self.max_attempts

    def record(self, now):
        self._prune(now)
        self._times.append(now)

    def used(self, now):
        self._prune(now)
        return len(self._times)


# ------------------------------------------------------------------- follow
def follow_speed(dist, prev_v, target, deadband, kv, vmax, slew,
                 min_dist, max_dist):
    """Forward speed command [m/s] for keeping `target` distance to the person.

    P control on (dist - target) with a deadband, clamped to [0, vmax]
    (no reverse), then slew-limited against prev_v so neither a jumpy
    detection nor a lost target can make the base lurch. dist=None or a dist
    outside (min_dist, max_dist) means "do not drive": the desired speed is 0
    and the slew brings the command down smoothly.
    """
    if dist is None or not math.isfinite(dist) or dist < min_dist or dist > max_dist:
        desired = 0.0
    else:
        e = dist - target
        desired = 0.0 if abs(e) < deadband else kv * e
        desired = max(0.0, min(vmax, desired))
    delta = desired - prev_v
    if delta > slew:
        desired = prev_v + slew
    elif delta < -slew:
        desired = prev_v - slew
    return max(0.0, desired)


# ---------------------------------------------------------- odom yaw filter
def yaw_delta(prev_yaw, new_yaw, max_step):
    """Wrapped yaw change between two consecutive /odom messages, or 0.0 if
    the step is physically impossible.

    Observed 2026-09-30: while the swerve steering modules re-align (several
    turns of the pivot), the controller's feedback odometry reported ~500 deg/s
    of yaw with the base standing still, tripping the +-90 deg guard within
    2 s. The base is commanded at <= 0.2 rad/s, i.e. <= 0.002 rad per 100 Hz
    message, so any step above `max_step` (default 0.03 rad = 3 rad/s) is a
    glitch and is dropped rather than accumulated.
    """
    d = math.atan2(math.sin(new_yaw - prev_yaw), math.cos(new_yaw - prev_yaw))
    if abs(d) > max_step:
        return 0.0
    return d


def steering_moving(steer_velocities, thresh):
    """True if any steering pivot turns faster than `thresh` [rad/s].

    While the pivots re-align the wheels do not roll (the controller holds
    them until the steering error is below its threshold), so odometry yaw
    accumulated during that time is an artefact and is skipped.
    """
    return any(abs(float(v)) > thresh for v in steer_velocities)


# --------------------------------------------------------- person selection
def select_person(persons):
    """Which detected person to lock onto: the LEFTMOST in the image.

    Operator decision 2026-09-30 (replaces "highest confidence"). persons are
    (conf, [x1, y1, x2, y2], track_id) tuples; the one with the smallest bbox
    centre x wins. Returns None for an empty list.
    """
    if not persons:
        return None
    return min(persons, key=lambda p: (float(p[1][0]) + float(p[1][2])) / 2.0)


def box_iou(a, b):
    """IoU of two [x1, y1, x2, y2] boxes."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def relock_candidate(persons, last_box, img_w, iou_min, center_frac):
    """Scenario 3 (2026-10-16): the tracker gave the SAME person a new id (observed: id 6 -> 19 on the
    server ByteTrack while the base turned). Returns the index of the one detection that sits where the
    locked box was, or None when there is none or it is ambiguous (two candidates -> never guess).
    persons: (conf, [x1, y1, x2, y2], id) tuples."""
    if last_box is None or not persons or not img_w:
        return None
    lcx, lh = (last_box[0] + last_box[2]) / 2.0, max(1.0, last_box[3] - last_box[1])
    hits = []
    for i, p in enumerate(persons):
        b = p[1]
        cx, h = (b[0] + b[2]) / 2.0, max(1.0, b[3] - b[1])
        if box_iou(b, last_box) >= iou_min or (abs(cx - lcx) <= center_frac * img_w and 0.7 <= h / lh <= 1.4):
            hits.append(i)
    return hits[0] if len(hits) == 1 else None


# ------------------------------------------- lidar cluster <-> bbox (2026-10-14)
# Senior's method: cut the scan into objects, project them into the image with
# the real camera pose, take the object the bbox covers. Replaces "bbox centre
# -> bearing -> +-5 deg window" (lidar_distance_at, kept as the fallback).
#
# Only the image COLUMN (u) is used. The camera sits ~1.58 m up and the lidar
# plane is 0.344 m, so at the 1.5 m following distance the legs in the plane
# are below the bottom of the frame -- u is still exact for them (pinhole),
# v is not usable.

def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def camera_pose(lift, head_pitch, head_yaw, arm_base_xyz, head1_xyz, head2_xyz,
                cam_xyz, optical_rpy):
    """Pose of the left optical frame in base_link: (R, p).

    Forward kinematics of the URDF chain base_link -lift_joint(prismatic z)->
    arm_base_link -head_joint1(revolute y, pitch)-> head_link1
    -head_joint2(revolute z, yaw)-> head_link2 -fixed-> zedm left optical.
    R's columns are the optical axes (x right, y down, z forward) in base_link.
    """
    p = np.array(arm_base_xyz, dtype=np.float64) + np.array([0.0, 0.0, float(lift)])
    R = np.eye(3)
    p = p + R @ np.asarray(head1_xyz, dtype=np.float64)
    R = R @ _ry(float(head_pitch))
    p = p + R @ np.asarray(head2_xyz, dtype=np.float64)
    R = R @ _rz(float(head_yaw))
    p = p + R @ np.asarray(cam_xyz, dtype=np.float64)
    r, pi_, y = optical_rpy                       # URDF rpy: R = Rz(y) Ry(p) Rx(r)
    R = R @ (_rz(y) @ _ry(pi_) @ _rx(r))
    return R, p


def project_u(xs, ys, z, R, p, fx, cx, min_depth=0.05):
    """Image columns of base_link points (xs, ys, z). NaN where behind the camera."""
    P = np.stack([np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64),
                  np.full(len(xs), float(z))], axis=1) - p
    C = P @ R                                     # = (R^T P^T)^T: base -> optical
    u = np.full(len(xs), np.nan)
    ok = C[:, 2] > min_depth
    u[ok] = fx * C[ok, 0] / C[ok, 2] + cx
    return u


def scan_clusters(ranges, angle_min, angle_inc, r_min, r_max, half_width,
                  jump_abs, jump_rel, max_gap, min_points):
    """Split the front +-half_width of a scan into objects.

    Consecutive valid beams belong to the same object unless their ranges jump
    by more than max(jump_abs, jump_rel * r) or more than max_gap beams in a row
    are invalid. Returns a list of (xs, ys) numpy arrays in base_link.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.size
    if n == 0:
        return []
    ang = angle_min + angle_inc * np.arange(n)
    ang = (ang + math.pi) % (2.0 * math.pi) - math.pi
    front = np.abs(ang) <= half_width
    valid = front & np.isfinite(r) & (r > r_min) & (r < r_max)
    order = np.argsort(ang)                       # left-to-right independent of index wrap
    clusters, cur, last_k, last_r = [], [], None, None
    for k, i in enumerate(order):
        if not front[i]:
            continue
        if not valid[i]:
            continue
        if cur and ((k - last_k - 1) > max_gap
                    or abs(r[i] - last_r) > max(jump_abs, jump_rel * r[i])):
            clusters.append(cur)
            cur = []
        cur.append(i)
        last_k, last_r = k, r[i]
    if cur:
        clusters.append(cur)
    out = []
    for c in clusters:
        if len(c) < min_points:
            continue
        c = np.asarray(c)
        out.append((r[c] * np.cos(ang[c]), r[c] * np.sin(ang[c])))
    return out


def associate_person(clusters, x1, x2, u_of, prev_xy, min_inside, max_width,
                     margin_px, gate, merge_dist):
    """The person the bbox [x1, x2] (image columns) stands on, or None.

    clusters : [(xs, ys)] from scan_clusters
    u_of     : f(xs, ys) -> image columns (project_u bound to the camera pose)
    prev_xy  : last position of the SAME locked person (base_link), or None
    Candidate = an object narrower than max_width whose projected columns lie
    at least min_inside inside the bbox (+margin). With prev_xy the candidate
    nearest to it within `gate` wins (a chair stepping between robot and person
    is not taken); without, the nearest candidate (the old window took the
    nearest return as well). Candidates within merge_dist of the winner are the
    other leg. Returns (x, y, n_objects).
    """
    lo, hi = min(x1, x2) - margin_px, max(x1, x2) + margin_px
    cands = []
    for xs, ys in clusters:
        u = u_of(xs, ys)
        u = u[np.isfinite(u)]
        if u.size == 0:
            continue
        ulo, uhi = float(u.min()), float(u.max())
        span = max(uhi - ulo, 1.0)
        inside = max(0.0, min(uhi, hi) - max(ulo, lo)) / span
        if uhi - ulo < 1.0:                       # a point-like object: in or out
            inside = 1.0 if lo <= ulo <= hi else 0.0
        width = math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
        if inside >= min_inside and width <= max_width:
            cands.append((float(np.mean(xs)), float(np.mean(ys))))
    if not cands:
        return None
    if prev_xy is not None:
        dists = [math.hypot(cx - prev_xy[0], cy - prev_xy[1]) for cx, cy in cands]
        k = int(np.argmin(dists))
        if dists[k] > gate:
            return None
    else:
        k = int(np.argmin([math.hypot(cx, cy) for cx, cy in cands]))
    bx, by = cands[k]
    group = [c for c in cands if math.hypot(c[0] - bx, c[1] - by) <= merge_dist]
    return (float(np.mean([c[0] for c in group])), float(np.mean([c[1] for c in group])),
            len(group))


def nearest_to_hint(xys, hint, gate):
    """Index of the (x, y) in xys closest to hint, if within gate; else None.
    Entries may be None (no lidar position for that detection)."""
    best, best_d = None, None
    for i, p in enumerate(xys):
        if p is None:
            continue
        d = math.hypot(p[0] - hint[0], p[1] - hint[1])
        if d <= gate and (best_d is None or d < best_d):
            best, best_d = i, d
    return best
