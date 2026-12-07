"""The four signs of the health check -- pure computation, no hardware.

Each sign is a dict that the web app shows directly as a traffic light::

    {"name": "liegend", "titel": "Liegende Haltung",
     "zustand": "auffaellig" | "ok" | "unbekannt",
     "wert": 12.0, "text": "Rumpf 12° gegen die Waagerechte -- liegt",
     "grenze": 35.0, "einheit": "°"}

"unbekannt" means measurements are missing (no microphone, no keypoints,
no lidar). It counts neither for nor against an emergency, so that a
failed sensor alone can neither trigger an alarm nor prevent one.

``grenze`` (threshold) and ``einheit`` (unit of ``wert``) were added on the
English code base so a check can be reviewed later without the robot.
"""

from __future__ import annotations

import math
import re

import numpy as np

from .. import config
from ..sensors.pose import KP_HIP_L, KP_HIP_R, KP_NOSE, KP_SHOULDER_L, KP_SHOULDER_R

FLAGGED = "auffaellig"
OK = "ok"
UNKNOWN = "unbekannt"

#: order of the signs in the status and the web app
SIGNS = ("liegend", "regungslos", "antwort", "boden")
TITLES = {
    "liegend": "Liegende Haltung",
    "regungslos": "Regungslosigkeit",
    "antwort": "Keine Antwort",
    "boden": "Lage am Boden",
}

# two lidar points belong to the same object if they are closer than this;
# legs of a standing person (>= 15 cm gap) stay apart, a lying body is one piece
_GAP_M = 0.12
# extra margin (degrees) on the person's camera angle: camera and lidar
# are not mounted at the same spot
_ANGLE_MARGIN_DEG = 5.0
# hips count as above the shoulders only by this share of the shoulder width,
# so a keypoint wobble on a bent-over person does not flip the body
_INVERTED_MARGIN = 0.25
# shortened torso only counts with a box at least this wide per height;
# a standing person is much narrower, a body lying lengthwise is not
_FORESHORTEN_MIN_ASPECT = 0.6
# shoulders closer than this (pixels) say nothing about the torso length
_MIN_SHOULDER_PX = 15.0
# the motion threshold scales with the body size, but only within these factors
_SCALE_MIN, _SCALE_MAX = 0.5, 2.0
# tracking: the same person if the boxes overlap at least this much ...
_TRACK_IOU = 0.2
# ... or the box centres lie closer than this (share of the image size)
_TRACK_CENTER = 0.15


def box_iou(a, b) -> float:
    """Overlap of two boxes (x1, y1, x2, y2), 0..1."""
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def _center(box) -> tuple[float, float]:
    return (box[0] + box[2]) / 2, (box[1] + box[3]) / 2


def pick(people: list[dict], last: dict | None) -> dict | None:
    """The person to look at: the one seen last, otherwise the largest.

    Without tracking a second person walking through the image would land in
    the motion history and look like movement of the lying one.
    """
    if not people:
        return None
    if last is None:
        return people[0]  # pose.py sorts by box height, the largest first
    box = last["box"]
    best = max(people, key=lambda p: box_iou(p["box"], box))
    if box_iou(best["box"], box) >= _TRACK_IOU:
        return best
    cx, cy = _center(box)
    near = min(people, key=lambda p: math.dist(_center(p["box"]), (cx, cy)))
    if math.dist(_center(near["box"]), (cx, cy)) <= _TRACK_CENTER:
        return near
    return people[0]


# postures of someone who may need help, the healthbot looks at them first
DOWN_POSTURES = ("liegt", "zusammengesackt")


def track(people: list[dict], last: dict) -> dict | None:
    """The person in ``people`` that is ``last`` again, None if it is gone."""
    box = last["box"]
    best = max(people, key=lambda p: box_iou(p["box"], box))
    if box_iou(best["box"], box) >= _TRACK_IOU:
        return best
    cx, cy = _center(box)
    near = min(people, key=lambda p: math.dist(_center(p["box"]), (cx, cy)))
    if math.dist(_center(near["box"]), (cx, cy)) <= _TRACK_CENTER:
        return near
    return None


def down(person: dict | None) -> bool:
    """Lying or slumped in this frame."""
    return person is not None and posture(person) in DOWN_POSTURES


def pick_patient(people: list[dict], last: dict | None) -> dict | None:
    """Like ``pick``, but someone lying or slumped beats an upright person.

    With several people in the room the largest box is often someone sitting
    in front, while the person on the floor lies behind. Once it looks at
    someone lying it stays with them, even if one frame calls them sitting.
    """
    if not people:
        return None
    downs = [p for p in people if down(p)]
    if last is not None:
        tracked = track(people, last)
        if tracked is not None and (down(tracked) or down(last) or not downs):
            return tracked
    if downs:
        lying_ = [p for p in downs if posture(p) == "liegt"]
        return (lying_ or downs)[0]  # sorted by box height, the largest first
    return people[0]


def sign(name: str, state: str, value, text: str, threshold=None, unit: str | None = None) -> dict:
    return {"name": name, "titel": TITLES[name], "zustand": state, "wert": value, "text": text,
            "grenze": threshold, "einheit": unit}


def empty() -> dict[str, dict]:
    """All signs still unchecked (start of a check)."""
    return {n: sign(n, UNKNOWN, None, "noch nicht geprüft") for n in SIGNS}


def _kp_px(person: dict, index: int) -> tuple[float, float] | None:
    """Keypoint in pixels of the 640 image, or None if too uncertain.

    In pixels because the image coordinates 0..1 have different lengths in
    x and y -- an angle computed from them would be distorted.
    """
    kp = person.get("kp") or []
    if index >= len(kp) or kp[index][2] < config.POSE_KP_MIN_CONF:
        return None
    return kp[index][0] * config.CAMERA_WIDTH, kp[index][1] * config.CAMERA_HEIGHT


# yolov8 pose keypoints: nose and eyes for eye contact, knees and ankles
# for the nudge
HEAD_POINTS = (0, 1, 2)
LEG_POINTS = (13, 14, 15, 16)
KNEE_POINTS = (13, 14)

#: body postures (``posture``); upright ones make stillness harmless
POSTURE_TEXT = {
    "liegt": "liegt",
    "sitzt": "sitzt aufrecht",
    "steht": "steht",
    "aufrecht": "aufrecht",
    "zusammengesackt": "zusammengesackt",
}
UPRIGHT_POSTURES = ("sitzt", "steht", "aufrecht")


def part_angle(person: dict | None, indices, fov_deg: float) -> float | None:
    """Horizontal angle (degrees, left positive like "winkel") of a body part.

    Mean x of the keypoints that are seen well enough; None if none is.
    """
    if person is None:
        return None
    kp = person.get("kp") or []
    xs = [kp[i][0] for i in indices if i < len(kp) and kp[i][2] >= config.POSE_KP_MIN_CONF]
    if not xs:
        return None
    return (0.5 - sum(xs) / len(xs)) * fov_deg


def _middle(a, b):
    if a is None and b is None:
        return None
    if a is None or b is None:
        return a or b
    return (a[0] + b[0]) / 2, (a[1] + b[1]) / 2


def torso_angle(person: dict) -> float | None:
    """Angle (degrees, 0..90) of the shoulder-hip axis against the horizontal."""
    shoulder = _middle(_kp_px(person, KP_SHOULDER_L), _kp_px(person, KP_SHOULDER_R))
    hip = _middle(_kp_px(person, KP_HIP_L), _kp_px(person, KP_HIP_R))
    if shoulder is None or hip is None:
        return None
    dx, dy = hip[0] - shoulder[0], hip[1] - shoulder[1]
    if math.hypot(dx, dy) < 5.0:
        return None  # points almost on top of each other: the direction is noise
    return math.degrees(math.atan2(abs(dy), abs(dx)))


def lying(person: dict | None) -> dict:
    """Is the person lying? From the torso first, otherwise from the box shape."""
    if person is None:
        return sign("liegend", UNKNOWN, None, "keine Person im Bild")
    angle = torso_angle(person)
    limit = config.HEALTH_LYING_DEG
    if angle is not None:
        if angle < limit:
            return sign("liegend", FLAGGED, round(angle, 1),
                        f"Rumpf {angle:.0f}° gegen die Waagerechte -- liegt", limit, "°")
        lengthwise = _lying_lengthwise(person)
        if lengthwise is not None:
            return lengthwise
        return sign("liegend", OK, round(angle, 1),
                    f"Rumpf {angle:.0f}° gegen die Waagerechte -- aufrecht", limit, "°")
    # fallback: box in pixels; less certain (someone sitting with legs apart
    # also has a wide box), so only when the torso is missing
    x1, y1, x2, y2 = person["box"]
    height = max(1e-6, (y2 - y1) * config.CAMERA_HEIGHT)
    ratio = (x2 - x1) * config.CAMERA_WIDTH / height
    limit = config.HEALTH_LYING_ASPECT
    if ratio > limit:
        return sign("liegend", FLAGGED, round(ratio, 2),
                    f"Umriss {ratio:.1f}× so breit wie hoch -- liegt vermutlich", limit, "×")
    return sign("liegend", OK, round(ratio, 2),
                f"Umriss {ratio:.1f}× so breit wie hoch -- eher aufrecht", limit, "×")


def _lying_lengthwise(person: dict) -> dict | None:
    """Lying along the camera's line of sight, where the torso looks upright.

    Head towards the camera: the hips appear above the shoulders. Head away
    from it: the torso is strongly shortened (the camera sits low and looks
    along the body). Only used when the torso angle says "upright".
    """
    sl, sr = _kp_px(person, KP_SHOULDER_L), _kp_px(person, KP_SHOULDER_R)
    hip = _middle(_kp_px(person, KP_HIP_L), _kp_px(person, KP_HIP_R))
    if sl is None or sr is None or hip is None:
        return None
    width = math.dist(sl, sr)
    if width < _MIN_SHOULDER_PX:
        return None  # side view or far away: no reference length
    shoulder = _middle(sl, sr)
    if shoulder[1] - hip[1] > _INVERTED_MARGIN * width:
        return sign("liegend", FLAGGED, round(shoulder[1] - hip[1], 1),
                    "Hüfte über den Schultern -- liegt vermutlich (Kopf zur Kamera)", 0.0, "px")
    ratio = math.dist(hip, shoulder) / width
    x1, y1, x2, y2 = person["box"]
    aspect = (x2 - x1) * config.CAMERA_WIDTH / max(1e-6, (y2 - y1) * config.CAMERA_HEIGHT)
    limit = config.HEALTH_FORESHORTEN_RATIO
    if ratio < limit and aspect >= _FORESHORTEN_MIN_ASPECT:
        return sign("liegend", FLAGGED, round(ratio, 2),
                    f"Rumpf nur {ratio:.1f}× so lang wie die Schultern breit -- liegt vermutlich (verkürzt)",
                    limit, "×")
    return None


def lying_over(history: list[dict], fallback: dict | None = None) -> dict:
    """Lying sign over several frames: the majority decides, not the last frame.

    A single frame with swapped keypoints would otherwise decide. Lying
    counts when at least ``HEALTH_LYING_SHARE`` of the frames with a
    decision say so. ``fallback`` is used without any frames.
    """
    signs = [s for s in (lying(p) for p in history) if s["zustand"] != UNKNOWN]
    if not signs:
        return lying(fallback)
    flagged = [s for s in signs if s["zustand"] == FLAGGED]
    is_lying = len(flagged) >= config.HEALTH_LYING_SHARE * len(signs)
    group = flagged if is_lying else [s for s in signs if s["zustand"] == OK] or signs
    # representative frame: the median value among the frames of the most common unit
    units = [s["einheit"] for s in group]
    unit = max(set(units), key=units.count)
    same = sorted((s for s in group if s["einheit"] == unit), key=lambda s: s["wert"])
    result = dict(same[len(same) // 2])
    if not is_lying and result["zustand"] == FLAGGED:
        result["text"] = result["text"].split(" -- ")[0] + " -- nicht durchgehend"
    result["zustand"] = FLAGGED if is_lying else OK
    result["text"] += f" (in {len(flagged)} von {len(signs)} Bildern liegend)"
    return result


def posture(person: dict | None) -> str | None:
    """Body posture from the keypoints, None if they say too little.

    "liegt", "zusammengesackt" (torso tilted or head hanging below the
    shoulders), "sitzt" (upright torso, thighs closer to horizontal),
    "steht" (upright torso, thighs steep) or "aufrecht" (upright torso, legs
    not seen, e.g. behind a desk).
    """
    if person is None:
        return None
    if lying(person)["zustand"] == FLAGGED:
        return "liegt"
    angle = torso_angle(person)
    if angle is None:
        return None
    shoulder = _middle(_kp_px(person, KP_SHOULDER_L), _kp_px(person, KP_SHOULDER_R))
    hip = _middle(_kp_px(person, KP_HIP_L), _kp_px(person, KP_HIP_R))
    nose = _kp_px(person, KP_NOSE)
    # image y grows downwards: a nose below the shoulder line means the head hangs
    if angle < config.HEALTH_UPRIGHT_DEG or (nose is not None and nose[1] > shoulder[1]):
        return "zusammengesackt"
    knees = [k for k in (_kp_px(person, i) for i in KNEE_POINTS) if k is not None]
    if not knees:
        return "aufrecht"
    knee = (sum(k[0] for k in knees) / len(knees), sum(k[1] for k in knees) / len(knees))
    dx, dy = knee[0] - hip[0], knee[1] - hip[1]
    if math.hypot(dx, dy) < 5.0:
        return "sitzt"  # thigh points straight at the camera: seen from the front while sitting
    thigh = math.degrees(math.atan2(abs(dy), abs(dx)))
    return "sitzt" if thigh < config.HEALTH_SIT_THIGH_DEG else "steht"


def posture_over(history: list[dict]) -> str | None:
    """Most common posture over the frames (None if no frame says anything)."""
    found = [p for p in (posture(h) for h in history) if p is not None]
    if not found:
        return None
    return max(set(found), key=found.count)


def body_diagonal_px(history: list[dict]) -> float | None:
    """Median box diagonal (pixels) of the person over the frames."""
    sizes = [math.hypot((p["box"][2] - p["box"][0]) * config.CAMERA_WIDTH,
                        (p["box"][3] - p["box"][1]) * config.CAMERA_HEIGHT)
             for p in history if p.get("box")]
    return float(np.median(sizes)) if sizes else None


def motionless_limit_px(history: list[dict]) -> float:
    """Motion threshold for this person: ``HEALTH_MOTIONLESS_PX`` at the
    reference size, smaller for a person far away, larger for one close by.

    Keypoint jitter and real movement both shrink with the distance in the
    image; a fixed pixel value would call a far person motionless too early
    and a near one moving because of jitter.
    """
    diagonal = body_diagonal_px(history)
    if diagonal is None or config.HEALTH_MOTIONLESS_REF_DIAG_PX <= 0:
        return config.HEALTH_MOTIONLESS_PX
    factor = min(_SCALE_MAX, max(_SCALE_MIN, diagonal / config.HEALTH_MOTIONLESS_REF_DIAG_PX))
    return config.HEALTH_MOTIONLESS_PX * factor


# left/right keypoint pairs (eyes, ears, shoulders, elbows, wrists, hips,
# knees, ankles); the nose stands alone
_PAIRS = ((1, 2), (3, 4), (5, 6), (7, 8), (9, 10), (11, 12), (13, 14), (15, 16))


def _motion_point(person: dict, part) -> tuple[float, float] | None:
    """Nose, or the middle of a left/right pair in pixels. The model often
    swaps left and right on someone lying; the middle of a pair does not
    move when it does."""
    kp = person.get("kp") or []

    def at(i):
        if i >= len(kp) or kp[i][2] < config.HEALTH_MOTION_KP_MIN_CONF:
            return None
        return kp[i][0] * config.CAMERA_WIDTH, kp[i][1] * config.CAMERA_HEIGHT

    if isinstance(part, int):
        return at(part)
    a, b = at(part[0]), at(part[1])
    if a is None or b is None:
        return None
    return (a[0] + b[0]) / 2, (a[1] + b[1]) / 2


def movement_px(history: list[dict]) -> float | None:
    """How much the person in ``history`` (person dicts) has moved.

    Per body point (nose, middles of the left/right pairs) the median
    distance (pixels) from its median position, so single outlier frames do
    not count; the result is the mean of the three most mobile points. A
    moving arm still counts, the jitter of a person lying still does not.
    """
    if len(history) < 3:
        return None
    values = []
    for part in (0, *_PAIRS):
        points = [p for p in (_motion_point(h, part) for h in history) if p is not None]
        # only points visible in most frames: a point that appears and
        # vanishes would jump between estimates
        if len(points) < max(3, len(history) // 2):
            continue
        a = np.asarray(points)
        values.append(float(np.median(np.hypot(*(a - np.median(a, axis=0)).T))))
    if not values:
        return None
    values.sort(reverse=True)
    return float(np.mean(values[:3]))


def motionless(history: list[dict]) -> dict:
    """Motion sign; sitting or standing still upright is no warning sign.

    Someone working at a desk barely moves in the image (hands hidden,
    typing is a few pixels), and that is normal. Only stillness in a lying
    or slumped posture, or without a known posture, counts as motionless.
    ``haltung`` carries the posture over the frames.
    """
    m = movement_px(history)
    limit = round(motionless_limit_px(history), 1)
    body = posture_over(history)
    if m is None:
        result = sign("regungslos", UNKNOWN, None, "zu wenige Bilder mit Keypoints", limit, "px")
    elif m >= limit:
        result = sign("regungslos", OK, round(m, 1), f"Bewegung {m:.1f} px -- bewegt sich", limit, "px")
    elif body in UPRIGHT_POSTURES:
        result = sign("regungslos", OK, round(m, 1),
                      f"Bewegung {m:.1f} px -- ruhig, {POSTURE_TEXT[body]} (kein Warnzeichen)", limit, "px")
    else:
        how = f", {POSTURE_TEXT[body]}" if body else ""
        result = sign("regungslos", FLAGGED, round(m, 1), f"Bewegung {m:.1f} px -- regungslos{how}", limit, "px")
    result["haltung"] = body
    return result


def answer(heard: list[str] | None) -> dict:
    """``heard`` is None when there is no microphone."""
    if heard is None:
        return sign("antwort", UNKNOWN, None, "kein Mikrofon -- Antwort nicht prüfbar")
    if not heard:
        return sign("antwort", FLAGGED, "", "keine Antwort")
    text = " / ".join(heard)
    if not understood(heard):
        # the microphone also hears people talking nearby; such scraps used
        # to count as an answer and the nudging was skipped (robot test 07.12.)
        return sign("antwort", FLAGGED, text, f"nur Unverständliches gehört: „{text}“")
    return sign("antwort", OK, text, f"hat geantwortet: „{text}“")


def understood(texts: list[str] | None) -> bool:
    """Is there a real answer in it: yes, no, well, help or a typical reply?"""
    if not texts:
        return False
    if interpret_wellbeing(texts) is not None or interpret_answer(texts) is not None:
        return True
    words = re.findall(r"\w+", " ".join(texts).lower())
    return any(_find(words, w) >= 0 for w in config.HEALTH_WORDS_RESPONSE)


def _find(words: list[str], phrase: str) -> int:
    """Index where the phrase (one or more words) starts, otherwise -1."""
    part = phrase.lower().split()
    for i in range(len(words) - len(part) + 1):
        if words[i : i + len(part)] == part:
            return i
    return -1


def interpret_answer(texts: list[str]) -> str | None:
    """"hilfe", "nein" or None (nothing clear heard).

    Help wins: whoever says "nein ... hilf mir" gets help. Only "keine
    Hilfe" counts as no, otherwise exactly that sentence would raise an alarm.
    """
    words = re.findall(r"\w+", " ".join(texts).lower())
    help_ = False
    for w in config.HEALTH_WORDS_HELP:
        i = _find(words, w)
        if i >= 0 and not (i > 0 and words[i - 1] in ("keine", "kein")):
            help_ = True
    if help_:
        return "hilfe"
    if any(_find(words, w) >= 0 for w in config.HEALTH_WORDS_NO) or "keine" in words:
        return "nein"
    return None


def _negated(words: list[str], i: int) -> bool:
    return i > 0 and words[i - 1] in ("keine", "kein", "nicht", "keinen")


def interpret_wellbeing(texts: list[str]) -> str | None:
    """Answer to "geht es ihnen gut?": "hilfe", "gut" or None (unclear).

    Unwell words win ("ja, aber hilfe"), "keine schmerzen" is not one, and
    "nicht (so) gut" is unwell. A plain "nein" is unwell, but "nein nein,
    alles gut" is unclear and gets the follow-up question.
    """
    words = re.findall(r"\w+", " ".join(texts).lower())
    no = False
    for w in config.HEALTH_WORDS_UNWELL:
        i = _find(words, w)
        if i < 0 or _negated(words, i):
            continue
        if w == "nein":
            no = True
        else:
            return "hilfe"
    for i, w in enumerate(words):
        if w == "gut" and "nicht" in words[max(0, i - 2) : i]:
            return "hilfe"
    well = any(_find(words, w) >= 0 for w in config.HEALTH_WORDS_WELL) or any(
        _negated(words, i) for i, w in enumerate(words) if w in ("schmerzen", "hilfe", "weh"))
    if no:
        return None if well else "hilfe"
    return "gut" if well else None


def lidar_piece(points, angle_deg: float, half_width_deg: float):
    """The nearest connected object in the direction of the person.

    ``points`` Nx2 (x forward, y left, robot frame). Returns
    ``(distance_m, length_m)`` or None if there is nothing in that direction.
    """
    if points is None or len(points) == 0:
        return None
    p = np.asarray(points, dtype=float)
    w = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    diff = (w - angle_deg + 180.0) % 360.0 - 180.0
    window = p[np.abs(diff) <= half_width_deg + _ANGLE_MARGIN_DEG]
    if len(window) == 0:
        return None
    r = np.hypot(window[:, 0], window[:, 1])
    # grow from the nearest point; search all points (not only the window),
    # because a lying body usually extends beyond the image section
    start = window[int(np.argmin(r))]
    inside = np.zeros(len(p), dtype=bool)
    inside[int(np.argmin(np.hypot(*(p - start).T)))] = True
    while True:
        grown = inside.copy()
        for q in p[inside]:
            grown |= np.hypot(*(p - q).T) < _GAP_M
        if grown.sum() == inside.sum():
            break
        inside = grown
    piece = p[inside]
    length = float(np.max(np.hypot(*(piece[:, None, :] - piece[None, :, :]).transpose(2, 0, 1))))
    return float(np.min(r)), length


def floor(person: dict | None, points, fov_deg: float) -> dict:
    """Is the person lying on the floor? The lidar measures just above it.

    A lying body appears there as one long piece, a standing person only as
    two narrow legs. Without lidar the position in the image counts (lying
    and low in the image), but only as a weak sign.
    """
    if person is None:
        return sign("boden", UNKNOWN, None, "keine Person im Bild")
    x1, _, x2, y2 = person["box"]
    half = (x2 - x1) * fov_deg / 2
    limit = config.HEALTH_FLOOR_MIN_WIDTH_M
    if points is not None:
        piece = lidar_piece(points, person["winkel"], half)
        if piece is not None:
            distance, length = piece
            if length >= limit:
                return sign("boden", FLAGGED, round(length, 2),
                            f"Lidar: {length:.2f} m langes Stück in {distance:.2f} m knapp über dem Boden",
                            limit, "m")
            return sign("boden", OK, round(length, 2),
                        f"Lidar: nur {length:.2f} m breit in {distance:.2f} m -- eher Beine", limit, "m")
    angle = torso_angle(person)
    if angle is not None and angle < config.HEALTH_LYING_DEG and y2 > config.HEALTH_FLOOR_IMAGE_BOTTOM:
        return sign("boden", FLAGGED, round(y2, 2), "nur Kamera: liegt unten im Bild",
                    config.HEALTH_FLOOR_IMAGE_BOTTOM, "Bildhöhe")
    return sign("boden", UNKNOWN, None, "kein Lidar-Echo in Richtung der Person")


class LyingWatch:
    """Watch mode: lying long enough, with tolerance for short misses.

    The pose detection loses a lying person now and then for a frame or two
    (unusual pose, motion blur). Without tolerance every miss restarts the
    wait, and a real emergency could go unnoticed. A miss longer than
    ``HEALTH_AUTO_GAP_S`` starts over; at the end at least
    ``HEALTH_LYING_SHARE`` of the frames must have said "lying".
    """

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.since: float | None = None
        self._last_flagged = 0.0
        self._flagged = 0
        self._total = 0

    def update(self, now: float, flagged: bool) -> bool:
        """One frame (``flagged``: seen lying). True when the check should start."""
        if flagged:
            if self.since is None:
                self.since = now
            self._last_flagged = now
        elif self.since is None:
            return False
        elif now - self._last_flagged > config.HEALTH_AUTO_GAP_S:
            self.reset()
            return False
        self._total += 1
        self._flagged += 1 if flagged else 0
        return (now - self.since >= config.HEALTH_AUTO_S
                and self._flagged >= config.HEALTH_LYING_SHARE * self._total)


def count(checks: dict[str, dict], state: str = FLAGGED) -> int:
    return sum(1 for c in checks.values() if c["zustand"] == state)


def overall_verdict(checks: dict[str, dict], reaction: bool | None = None) -> dict:
    """Summary for the web app: level and one sentence.

    ``reaction`` is the result of nudging (None: not nudged). Emergency
    means: lying or on the floor, not moving and not answering -- and no
    reaction to nudging either, if nudged.
    """
    n = count(checks)
    position = checks["liegend"]["zustand"] == FLAGGED or checks["boden"]["zustand"] == FLAGGED
    still = checks["regungslos"]["zustand"] != OK
    silent = checks["antwort"]["zustand"] != OK
    if reaction is True or checks["antwort"]["zustand"] == OK:
        return {"stufe": "ansprechbar", "punkte": n, "text": "Person reagiert"}
    if position and still and silent and reaction is not True:
        return {"stufe": "notfall", "punkte": n, "text": "liegt regungslos und reagiert nicht"}
    if n == 0:
        return {"stufe": "unauffaellig", "punkte": n, "text": "keine Auffälligkeit"}
    return {"stufe": "auffaellig", "punkte": n, "text": f"{n} von 4 Zeichen auffällig"}
