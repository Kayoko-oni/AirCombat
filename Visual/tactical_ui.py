"""AirCombat instrument panel. Drawing and layout don't require an Open3D context."""

from collections import Counter
from dataclasses import dataclass
from functools import lru_cache
from math import ceil, hypot
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


BG, PANEL, RULE = "#101A26", "#14212F", "#2B3A49"
TEXT, SOFT, DIM = "#F0F6FC", "#BDCBDA", "#90A5B9"
ACCENT, ACTIVE, HOVER = "#5CE1CF", "#193C40", "#26394C"
RED, BLUE, AMBER = "#FF9079", "#68C9FF", "#FFC779"
MAPS = {"city": ("城市", "City"), "ruined": ("废墟", "Ruins"), "coast": ("海岸", "Coast")}
TYPES = (
    ("AttackDrone", "攻击机", "Attack", "#C58AFF"),
    ("TankDrone", "重型机", "Tank", "#FAD058"),
    ("AntiRadiationDrone", "反辐射机", "Anti-radiation", "#FF6582"),
    ("ScoutDrone", "侦察机", "Scout", "#5EDC83"),
    ("InterceptorDrone", "拦截机", "Interceptor", "#51D5FF"),
)


def _font_paths():
    # On systems without a CJK font use English labels, never missing glyphs.
    for regular, bold in [
        ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/msyhbd.ttc"),
        ("/System/Library/Fonts/PingFang.ttc", "/System/Library/Fonts/PingFang.ttc"),
        (
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
        ),
    ]:
        if Path(regular).is_file():
            return regular, bold if Path(bold).is_file() else regular, True
    return "DejaVuSans.ttf", "DejaVuSans-Bold.ttf", False


REGULAR, BOLD, CHINESE = _font_paths()
NUMBERS = "C:/Windows/Fonts/consolab.ttf" if Path("C:/Windows/Fonts/consolab.ttf").exists() else BOLD


def tr(zh, en):
    return zh if CHINESE else en


@lru_cache(maxsize=72)
def _font(face, size):
    return ImageFont.truetype(face, size)


@dataclass(frozen=True)
class Layout:
    scale: float
    top: tuple
    side: tuple
    bottom: tuple
    scene: tuple


def layout(width, height, dpi, sidebar=True, console=False, review=False):
    """Use logical units, returning disjoint pixel rectangles for the native widgets."""
    w, h = max(1, width), max(1, height)
    scale = min(max(1.0, dpi), w / 600, h / 440)
    top = round(64 * scale)
    bottom = round((150 if console else 124 if review else 60) * scale)
    side = round(min(268, w / scale * 0.31) * scale) if sidebar else 0
    middle = h - top - bottom
    return Layout(
        scale,
        (0, 0, w, top),
        (w - side, top, side, middle),
        (0, h - bottom, w, bottom),
        (0, top, w - side, middle),
    )


@dataclass(frozen=True)
class FlightInfo:
    name: str
    kind: str = ""
    position: tuple = ()
    speed: float = 0.
    distance: float = 0.
    battery: float = 0.
    task: str = ""

    @classmethod
    def read(cls, name, fleet, base):
        d = next((d for d in fleet if d.name == name), None)
        if d is None:
            return cls(name)
        target = getattr(d, "_assigned_target", None)
        squad = getattr(d, "_squad_id", None)
        if squad is not None:
            task = tr(f"编队 {squad}", f"Squad {squad}")
        elif target is not None:
            task = tr("跟踪 ", "Tracking ")+target.name
        elif getattr(d, "_guard_post", None) is not None:
            task = tr("守位", "On station")
        else:
            task = tr("单机飞行", "Solo")
        if getattr(d, "_afterimage", None) is not None:
            task = tr("侧闪", "Dodge")
        return cls(name, d.drone_type, tuple(d.position), hypot(*d.velocity),
                   hypot(*(x-y for x, y in zip(d.position, base))), d.battery, task)


@dataclass(frozen=True)
class Snapshot:
    counts: tuple = (0,) * 5
    hp: float = 1.0
    radars: tuple = ()
    radar_count: int = 0
    contacts: tuple = ()
    base: tuple = (0, 0)
    reach: int = 650
    fps: int = 0
    plans: int = 0
    squads: tuple = ()
    posts: tuple = ()
    formations: bool = False
    ring: float = 0.
    flashes: int = 0
    picks: tuple = ()
    watch: FlightInfo | None = None
    trace: tuple = ()
    chart: bool = False

    @classmethod
    def read(cls, drones, base_health, radars, config, fps, focus=None, trace=(), chart=False):
        alive = [d for d in drones if not d.destroyed]
        counts = Counter(d.drone_type for d in alive)
        base = config.get("base", {})
        pos = base.get("position", (0, 0))
        hp = base_health / max(1.0, float(base.get("health", 100)))
        sim = config.get("simulation", {})
        rect = sim.get("spawn_rect")
        if rect:
            x0, x1, y0, y1, margin = rect
            extent = max(pos[0]-x0, x1-pos[0], pos[1]-y0, y1-pos[1]) + 2*margin
        else:
            extent = max(sim.get("spawn_band") or [600]) + max(abs(pos[0]), abs(pos[1]))
        reach = 50*ceil((extent+10)/50)
        groups, posts, contacts, squads = {}, [], [], []
        flashes = 0
        picks, leaders = [], {}
        for d in alive:
            team = getattr(d, "_squad_id", None)
            post = getattr(d, "_guard_post", None)
            active = getattr(d, "_afterimage", None) is not None
            flashes += active
            dot = (round(d.position[0]), round(d.position[1]), d.drone_type, active)
            name = getattr(d, "name", "")
            if team is None:
                contacts.append(dot)
                picks.append((*dot[:2], name))
            else:
                groups.setdefault(team, []).append(dot)
                rank = abs(getattr(d, "_wing", 0))
                if team not in leaders or rank < leaders[team][0]:
                    leaders[team] = (rank, name)
            if post is not None:
                posts.append(tuple(post[:2]))
        for team, group in groups.items():
            if len(group) < 2:
                contacts.extend(group)
                picks.append((*group[0][:2], leaders[team][1]))
                continue
            xs, ys, _, active = zip(*group)
            squads.append((sum(xs)/len(xs), sum(ys)/len(ys), any(active)))
            picks.append((*squads[-1][:2], leaders[team][1]))
        options = config.get("formations", {})
        sites = tuple(tuple(r.position[:2]) for r in radars if r.is_alive())
        return cls(
            tuple(counts[t[0]] for t in TYPES),
            max(0.0, min(1.0, hp)),
            sites,
            len(radars),
            tuple(contacts),
            tuple(pos[:2]),
            reach,
            round(fps),
            sum(
                1
                for d in alive
                if d.drone_type in ("ScoutDrone", "InterceptorDrone")
                and getattr(d, "_cbs_path", None) is not None
                and len(d._cbs_path) >= 2
            ),
            tuple(squads),
            tuple(posts),
            config.get("path_planning", {}).get("height_aware", True)
            and (options.get("squad_size", 1) > 1 or options.get("barrier", False)),
            float(options.get("ring_radius", config.get("defense", {}).get("patrol_radius", 120.))),
            flashes,
            tuple(picks),
            FlightInfo.read(focus, alive, pos) if focus else None,
            trace, chart,
        )


# The same 24-unit line grid is used for every tool icon.
GLYPHS = {
    "city": [
        [(2, 21), (2, 9), (8, 9), (8, 3), (16, 3), (16, 12), (22, 12), (22, 21), (2, 21)],
        [(8, 9), (8, 21)],
        [(16, 12), (16, 21)],
        [(12, 7), (12, 9)],
        [(12, 13), (12, 15)],
    ],
    "ruined": [
        [(2, 21), (2, 6), (8, 3), (8, 10), (12, 8), (12, 15), (17, 11), (21, 13), (21, 21), (2, 21)],
        [(6, 15), (6, 18)],
        [(16, 17), (16, 21)],
    ],
    "coast": [[(2, y), (7, y - 2), (12, y), (17, y - 2), (22, y)] for y in (8, 14, 20)],
    "pause": [[(9, 5), (9, 19)], [(15, 5), (15, 19)]],
    "resume": [[(7, 4), (19, 12), (7, 20), (7, 4)]],
    "follow": [[(12, 1), (12, 6)], [(12, 18), (12, 23)], [(1, 12), (6, 12)], [(18, 12), (23, 12)]],
    "watch_prev": [[(15, 4), (7, 12), (15, 20)]],
    "watch_next": [[(9, 4), (17, 12), (9, 20)]],
    "review": [[(2, 4), (2, 10), (8, 10)], [(11, 7), (11, 13), (16, 15)]],
    "previous": [[(6, 5), (6, 19)], [(18, 5), (8, 12), (18, 19), (18, 5)]],
    "next": [[(18, 5), (18, 19)], [(6, 5), (16, 12), (6, 19), (6, 5)]],
    "play": [[(6, 4), (19, 12), (6, 20), (6, 4)]],
    "hold": [[(8, 5), (8, 19)], [(16, 5), (16, 19)]],
    "restart": [[(3, 4), (3, 10), (9, 10)]],
    "paths": [[(4, 18), (9, 7), (15, 16), (20, 5)]],
    "trails": [
        [(2, 8), (9, 8)],
        [(4, 13), (7, 13)],
        [(1, 18), (6, 18)],
        [(10, 17), (21, 5), (18, 20), (14, 15), (10, 17)],
    ],
    "dashed": [[(6, 18), (8, 16)], [(11, 13), (13, 11)], [(16, 8), (18, 6)]],
    "reset": [
        [(2, 9), (2, 3), (8, 3)],
        [(16, 3), (22, 3), (22, 9)],
        [(2, 15), (2, 21), (8, 21)],
        [(16, 21), (22, 21), (22, 15)],
    ],
    "top": [
        [(2, 8), (12, 3), (22, 8), (12, 13), (2, 8)],
        [(2, 13), (12, 18), (22, 13)],
        [(2, 18), (12, 23), (22, 18)],
    ],
    "console": [[(4, 5), (11, 12), (4, 19)], [(13, 19), (21, 19)]],
    "panel": [[(2, 4), (22, 4), (22, 20), (2, 20), (2, 4)], [(15, 4), (15, 20)]],
    "shield": [[(12, 2), (21, 6), (20, 14), (17, 19), (12, 22), (7, 19), (4, 14), (3, 6), (12, 2)]],
    "radar": [[(12, 12), (20, 4)]],
    "signal": [[(4, 17), (4, 21)], [(9, 13), (9, 21)], [(14, 9), (14, 21)], [(19, 4), (19, 21)]],
}


@lru_cache(maxsize=192)
def _icon(key, size, color):
    tile = Image.new("RGBA", (96, 96))
    d = ImageDraw.Draw(tile)
    if key == "logo":
        d.polygon([(3, 67), (48, 8), (93, 67), (48, 45)], fill=color)
        d.polygon([(20, 77), (48, 56), (76, 77), (48, 71)], fill=TEXT)
    for path in GLYPHS.get(key, ()):
        d.line([(4 * x, 4 * y) for x, y in path], color, 12 if key in ("pause", "hold") else 8, joint="curve")
    if key in ("restart", "review"):
        d.arc((12, 12, 84, 84), 206, 524, fill=color, width=9)
    if key == "follow":
        d.ellipse((13, 13, 83, 83), outline=color, width=8)
        d.ellipse((41, 41, 55, 55), fill=color)
    if key in ("reset", "radar"):
        for r in (17,) if key == "reset" else (20, 40):
            d.ellipse((48 - r, 48 - r, 48 + r, 48 + r), outline=color, width=7)
    if key in ("paths", "dashed"):
        for x, y in GLYPHS[key][0] if key == "paths" else [(4, 20), (20, 4)]:
            d.ellipse((4 * x - 10, 4 * y - 10, 4 * x + 10, 4 * y + 10), fill=color)
    return tile.resize((size, size), Image.Resampling.LANCZOS)


@lru_cache(maxsize=1024)
def _label_mask(value, face, pixels, align, limit):
    """Reuse bounded glyph masks across HUD updates. Anchors match ImageDraw.text."""
    font = _font(face, pixels)
    if limit and font.getlength(value) > limit:
        lo, hi = 0, len(value)
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if font.getlength(value[:mid] + "…") <= limit:
                lo = mid
            else:
                hi = mid - 1
        value = value[:lo] + "…"
    anchor = align + "m"
    x, y, right, bottom = font.getbbox(value, anchor=anchor)
    mask = Image.new("L", (right-x, bottom-y))
    ImageDraw.Draw(mask).text((-x, -y), value, fill=255, font=font, anchor=anchor)
    return mask, x, y


class Strip:
    """Immediate drawing surface with hit regions in the same coordinate system."""

    def __init__(self, rect, scale, hover=None, background=BG):
        self.scale = scale
        self.w, self.h = rect[2] / scale, rect[3] / scale
        self.image = Image.new("RGB", rect[2:], background)
        self.draw = ImageDraw.Draw(self.image)
        self.buttons = {}
        self.picks = ()
        self.hover = hover

    def px(self, n):
        return round(n * self.scale)

    def box(self, x, y, w, h, color, radius=0):
        if w <= 0 or h <= 0:
            return
        self.draw.rounded_rectangle(tuple(map(self.px, (x, y, x + w, y + h))), self.px(radius), color)

    def text(self, x, y, value, size=14, color=TEXT, face=REGULAR, align="l", limit=None):
        mask, dx, dy = _label_mask(str(value), face, max(1, self.px(size)), align,
                                    self.px(limit) if limit else None)
        if mask.width and mask.height:
            self.image.paste(color, (self.px(x)+dx, self.px(y)+dy), mask)

    def icon(self, key, x, y, color, size=18):
        tile = _icon(key, max(1, self.px(size)), color)
        self.image.paste(tile, (self.px(x - size / 2), self.px(y - size / 2)), tile)

    def button(self, key, x, y, width, title, active=False, primary=False, enabled=True):
        over = self.hover == key and enabled
        if enabled:
            self.buttons[key] = tuple(map(self.px, (x, y - 19, x + width, y + 19)))
        fg = (BG if primary else ACCENT if active else TEXT if over else SOFT) if enabled else DIM
        bg = (
            ("#8EF3E2" if over else ACCENT)
            if primary and enabled
            else HOVER
            if over
            else ACTIVE
            if active
            else "#1C2B3B"
        )
        self.box(x, y - 18, width, 36, bg, 6)
        center = x + width / 2
        has_icon = key in GLYPHS
        if has_icon:
            self.icon(
                key, center - ((width * 0.26 if CHINESE else width * 0.31) if title else 0), y, fg, 18
            )
        if title:
            self.text(
                center + (12 if has_icon else 0), y - 1, title, 14 if CHINESE else 13, fg, BOLD, "m"
            )

    def hit(self, x, y):
        if self.picks:
            delta, name = min(((u-x)**2+(v-y)**2, name) for u, v, name in self.picks)
            if name and delta <= self.px(11)**2:
                return "watch/"+name
        return next(
            (k for k, (left, t, r, b) in self.buttons.items() if left <= x < r and t <= y < b), None
        )


def toolbar(rect, scale, hover, current, loading, paused, finished, failed, elapsed, replay=False):
    s = Strip(rect, scale, hover)
    w, y = s.w, s.h / 2
    full = w >= 880
    s.icon("logo", 34, y + 1, ACCENT, 38)
    if full:
        s.text(60, y - 1, "AIRCOMBAT", 18, TEXT, BOLD)
    x = 200 if full else 70
    s.box(x - 10, 17, 1, 30, RULE)
    tw = 90 if full else 72
    for key, labels in MAPS.items():
        chosen = key == current
        if not loading and not chosen:
            s.buttons[key] = tuple(map(s.px, (x, 6, x + tw, s.h - 5)))
        if chosen or key == hover:
            s.box(x, 8, tw, s.h - 16, ACTIVE if chosen else HOVER, 5)
        color = ACCENT if chosen else SOFT
        s.icon(key, x + tw / 2 - 19, y, color)
        s.text(x + tw / 2 + 11, y - 1, tr(*labels), 14 if CHINESE else 13, color, BOLD, "m")
        if chosen:
            s.box(x + 9, s.h - 3, tw - 18, 3, ACCENT)
        x += tw + 3
    if failed:
        state = tr("切换失败", "Failed")
    elif loading:
        state = tr("载入中", "Loading")
    elif replay:
        state = tr("飞行回放" if full else "回放", "Replay")
    elif finished:
        state = tr("已结束", "Ended")
    elif paused:
        state = tr("已暂停", "Paused")
    else:
        state = tr("运行中", "Live")
    ink = RED if failed else AMBER if paused or loading or finished else ACCENT
    x = w - 18
    pause_width = 91 if full else 80
    x -= pause_width
    s.button(
        "resume" if paused else "pause",
        x,
        y,
        pause_width,
        tr("继续", "Play") if paused else tr("暂停", "Pause"),
        primary=True,
        enabled=not (finished or loading),
    )
    x -= 94 if full else 50
    s.button(
        "restart", x, y, 86 if full else 42, tr("重开", "Restart") if full else "", enabled=not loading
    )
    elapsed = int(elapsed + 1e-6)
    if w >= 670:
        s.text(x - 22, y + 1, f"{elapsed // 60:02d}:{elapsed % 60:02d}", 20, TEXT, NUMBERS, "r")
        x -= 94
    s.box(x - 75, y - 4, 8, 8, ink, 4)
    s.text(x - 59, y - 1, state, 14 if CHINESE else 12, ink, BOLD)
    s.box(0, s.h - 1, w, 1, RULE)
    return s


EVENTS = {
    "loss": (BLUE, "减员", "Loss"),
    "radar": (AMBER, "雷达离线", "Radar"),
    "base": (RED, "基地受损", "Base hit"),
}


def _timeline(s, t):
    """The hit box includes the markers and ruler, not only the thin rail."""
    w, y = s.w, 32
    s.box(0, 0, w, 64, PANEL)
    s.box(0, 63, w, 1, RULE)
    s.button("previous", 18, y, 38, "", enabled=t.cursor > 0)
    s.button("hold" if t.playing else "play", 62, y, 45, "", primary=True, enabled=t.last > 0)
    s.button("next", 113, y, 38, "", enabled=t.cursor < t.last)
    s.button("speed", 161, y, 56, f"{t.rate:g}×")
    s.text(260, 22, f"{(t.cursor-t.last)/t.fps:.2f} s", 14, TEXT, NUMBERS, "m")
    s.text(260, 42, f"{t.cursor+1} / {t.last+1}", 11, DIM, NUMBERS, "m")

    legend = w >= 920
    left, right = 315, w-(232 if legend else 22)
    if legend:
        x = right + 20
        for color, zh, en in EVENTS.values():
            s.box(x, y-4, 7, 7, color, 3)
            s.text(x+13, y-1, tr(zh, en), 12, SOFT)
            x += 55 if zh == "减员" else 76
    s.buttons["scrub"] = tuple(map(s.px, (left, 5, right, 59)))
    rail = y-4
    width = right-left
    unit = width / max(1, t.last)
    cursor = left+t.cursor*unit
    s.box(left, rail-2, width, 4, RULE, 2)
    s.box(left, rail-2, cursor-left, 4, ACCENT, 2)
    seconds = t.last / t.fps
    # Leave enough room for time labels on narrow windows and long recordings.
    stride = max(1, ceil(48*seconds/width))
    for age in range(stride, int(seconds)+1, stride):
        x = right-age*t.fps*unit
        if x-left > 65:
            s.box(x, rail+6, 1, 4, DIM)
            s.text(x, 49, f"-{age}", 11, DIM, NUMBERS, "m")
    s.text(left, 48, f"-{seconds:.1f} s", 12, DIM, NUMBERS)
    s.text(right, 48, tr("当前", "Now"), 11, DIM, REGULAR, "r")
    for i, kind in t.markers:
        x = left+i*unit
        s.box(x-1.5, rail-13, 3, 8, EVENTS[kind][0], 1)
    r = 8 if s.hover == "scrub" else 6
    s.box(cursor-r, rail-r, 2*r, 2*r, TEXT, r)
    s.box(cursor-3, rail-3, 6, 6, ACTIVE, 3)


def controls(rect, scale, hover, toggles, console, feedback, timeline=None, can_review=True):
    s = Strip(rect, scale, hover)
    w = s.w
    s.box(0, 0, w, 1, RULE)
    full = w >= 960
    y = s.h - 30
    x = 18
    for key, zh, en in (
        ("paths", "规划路径", "Paths"),
        ("trails", "飞行轨迹", "Trails"),
        ("dashed", "目标连线", "Links"),
    ):
        width = 111 if full else 62 if w < 652 else 78
        label = tr(zh if full else zh[2:], en)
        s.button(key, x, y, width, label, active=toggles[key])
        x += width + 8
    s.box(x + 7, y - 13, 1, 26, RULE)
    x += 24
    for key, zh, en in (("top", "俯视", "Top"), ("follow", "跟拍", "Follow"), ("reset", "复位", "Reset")):
        s.button(key, x, y, 84 if full else 42, tr(zh, en) if full else "", active=toggles.get(key, False))
        x += 92 if full else 50
    s.button("panel", w - 61, y, 43, "", active=toggles["panel"])
    small = w < 735
    end = w - (112 if small else 169)
    s.button("console", end, y, 43 if small else 100, "" if small else tr("控制台", "Console"), active=console)
    size = 112 if full else 78
    end -= size + 8
    if timeline is not None:
        label = tr("返回现场" if full else "返回", "Live")
    else:
        label = tr("飞行回放" if full else "回放", "Replay" if full else "View")
    s.button("review", end, y, size, label, active=timeline is not None, enabled=can_review)
    if end-x > 184:
        tip = tr("← → 逐帧    空格 播放", "Arrows Step    Space Play") if timeline else tr(
            "F 跟拍    P 暂停    B 回放", "F Follow    P Pause    B Replay")
        s.text((x+end)/2, y-1, tip, 12, DIM, REGULAR, "m", limit=end-x-8)
    if timeline is not None and not console and s.h >= 120:
        _timeline(s, timeline)
    if console:
        s.box(0, 0, w, 90, PANEL)
        s.text(
            20,
            19,
            feedback
            or "help    paths    trails    dashed    pause    resume    reset    stats    quit",
            14,
            SOFT,
            REGULAR,
            limit=w - 42,
        )
        s.icon("console", 28, 59, ACCENT, 22)
        for i, (key, zh, en) in enumerate(
            (
                ("paste", "粘贴", "Paste"),
                ("run", "执行", "Run"),
                ("stats", "统计", "Stats"),
                ("quit", "退出", "Quit"),
            )
        ):
            s.button(key, w - 322 + i * 78, 59, 70, tr(zh, en), primary=key == "run")
    return s


def plot(s, data, y, h):
    """North up. The scale stays fixed during a round, centred on the base."""
    bg = "#0D1925"
    width = s.w-32
    s.box(16, y, width, h, bg, 7)
    # Supersample just the square scope so that small rotated marks stay legible.
    size = s.px(min(width, h)-4)
    k = max(2, ceil(3/s.scale))
    scope = Image.new("RGB", (size*k, size*k), bg)
    draw = ImageDraw.Draw(scope)
    c = size*k//2
    unit = k*s.scale
    radius = c-9*unit
    mark = unit*max(.8, min(1., radius/(105*unit)))
    scale = radius/data.reach
    bx, by = data.base

    def point(x, z):
        return round(c+(x-bx)*scale), round(c-(z-by)*scale)

    def circle(x, z, r, **style):
        draw.ellipse((x-r, z-r, x+r, z+r), **style)

    def line(p, q, color, weight=1.):
        draw.line((p, q), fill=color, width=max(1, round(unit*weight)))

    line((c-radius, c), (c+radius, c), "#22394B")
    line((c, c-radius), (c, c+radius), "#22394B")
    for r in (radius/2, radius):
        circle(c, c, r, outline="#294357", width=round(unit))
    if data.posts:
        circle(c, c, data.ring*scale, outline="#326588", width=round(unit))
        for post in data.posts:
            x, z = point(*post)
            # Radial marks indicate reserved slots, including those still in transit.
            u, v = x-c, z-c
            f = unit/max(1, hypot(u, v))
            line((x+u*f*2, z+v*f*2), (x+u*f*4, z+v*f*4), "#5497BA", 1.3)
    for site in data.radars:
        x, z = point(*site)
        r = 3*unit
        draw.rectangle((x-r, z-r, x+r, z+r), fill=bg, outline=ACCENT, width=round(1.3*unit))

    def arrow(x, z, active, squad):
        # A single triangle or a double chevron faces the base.
        u, v = c-x, c-z
        length = max(1, hypot(u, v))
        u, v = u*mark/length, v*mark/length

        def tip(a, b):
            return round(x+a*u-b*v), round(z+a*v+b*u)

        color = AMBER if active else RED
        if squad:
            for offset in (5, .5):
                stroke = [tip(offset-3.6, -4.4), tip(offset, 0), tip(offset-3.6, 4.4)]
                draw.line(stroke, fill=bg, width=round(3.6*mark), joint="curve")
                draw.line(stroke, fill=color, width=round(2*mark), joint="curve")
        else:
            draw.polygon([tip(4, 0), tip(-3, -3.2), tip(-3, 3.2)], fill=color, outline=bg,
                         width=max(1, round(.65*mark)))

    for x, z, kind, active in data.contacts:
        p = point(x, z)
        if kind in ("ScoutDrone", "InterceptorDrone"):
            circle(*p, 2.55*mark, fill=BLUE, outline=bg, width=round(.75*mark))
        else:
            arrow(*p, active, False)
    for x, z, active in data.squads:
        arrow(*point(x, z), active, True)
    d = 5*mark
    draw.polygon([(c, c-d), (c-d, c), (c, c+d), (c+d, c)], fill=TEXT, outline=bg, width=k)
    if data.watch and data.watch.position:
        circle(*point(*data.watch.position[:2]), 8*mark, outline=TEXT, width=round(1.5*unit))
    left, top = s.px(s.w/2)-size//2, s.px(y+h/2)-size//2
    s.image.paste(scope.reduce(k), (left, top))
    s.picks = tuple((left+u/k, top+v/k, name) for u, v, name in
                    ((*point(x, z), name) for x, z, name in data.picks))
    if not data.watch and data.picks and h >= 115:
        s.text(26, y+h-14, tr("点击跟拍", "Pick unit"), 11, DIM)
    s.text(26, y+14, "N", 12, SOFT, NUMBERS)
    s.text(s.w-24, y+h-13, f"{data.reach} m", 11, DIM, NUMBERS, "r")
    if data.flashes:
        s.text(s.w-24, y+14, f"{tr('侧闪', 'Dodge')} {data.flashes}", 11, AMBER, BOLD, "r")


def _profile(s, y, h, trace):
    """Height and speed in the last five seconds on separate vertical scales."""
    left, right = 26, s.w-26
    s.box(16, y, s.w-32, h, "#0D1925", 7)
    s.text(left, y+16, tr("飞行记录", "Flight data"), 12, SOFT, BOLD)
    s.text(right, y+16, tr("近 5 秒", "Last 5 s"), 11, DIM, REGULAR, "r")
    row = (h-30)/2
    for index, label, color in ((1, tr("高度", "Altitude"), ACCENT), (2, tr("速度", "Speed"), BLUE)):
        top = y+30+(index-1)*row
        vals = [point[index] for point in trace]
        lo, hi = min(vals), max(vals)
        span = max(hi-lo, 4. if index == 1 else 1.)
        mid = (hi+lo)/2
        s.text(left, top+8, label, 11, color)
        fmt = ".0f" if index == 1 else ".1f"
        unit = "m" if index == 1 else "m/s"
        s.text(right, top+9, f"{lo:{fmt}} – {hi:{fmt}} {unit}", 11, SOFT, NUMBERS, "r")
        for j in range(6):
            s.box(left+(right-left)*j/5, top+19, .5, row-26, RULE)
        points = [(s.px(right+t/5*(right-left)),
                   s.px(top+18+(row-26)*(.5-(value-mid)/span))) for (t, *_), value in zip(trace, vals)]
        s.draw.line(points, color, max(1, s.px(1.5)), joint="curve")
        r = max(2, s.px(2))
        x, v = points[-1]
        s.draw.ellipse((x-r, v-r, x+r, v+r), fill=color)


def _inspector(s, y, data, bottom):
    watch = data.watch
    w = s.w
    s.button("watch_prev", 18, y+20, 36, "")
    s.button("watch_next", w-54, y+20, 36, "")
    # Keep the numeric identifier visible on narrow displays.
    title = watch.name if w > 230 or len(watch.name) <= 8 else "…"+watch.name[-7:]
    s.text(w/2, y+21, title, 16 if w >= 230 else 14, TEXT, NUMBERS, "m", w-112)
    if not watch.position:
        s.text(w/2, y+69, tr("该帧无此机", "Not in this frame"), 14, AMBER, BOLD, "m")
        return
    _, zh, en, color = next((t for t in TYPES if t[0] == watch.kind), ("", "无人机", "Drone", TEXT))
    s.text(19, y+56, tr(zh, en if w >= 238 else en[:3].upper()), 13, color, BOLD, limit=78)
    s.text(w-18, y+56, watch.task, 12, SOFT, REGULAR, "r", w-100 if w >= 238 else w-85)
    for x, label, value in ((18, tr("高度", "Altitude"), f"{watch.position[2]:.0f} m"),
                            (w/2+7, tr("速度", "Speed"), f"{watch.speed:.1f} m/s")):
        s.text(x, y+83, label, 12, DIM)
        s.text(x, y+105, value, 19 if w >= 230 else 15, TEXT, NUMBERS)
    for caption, value in ((tr("距基地", "To base"), f"{watch.distance:.0f} m"),
                           (tr("剩余电量", "Battery"), f"{watch.battery:.0f}")):
        y += 25
        if bottom-y > 120:
            s.text(18, y+111, caption, 13, SOFT)
            s.text(w-18, y+112, value, 16, TEXT, NUMBERS, "r")


def sidebar(rect, scale, hover, data):
    s = Strip(rect, scale, hover, PANEL)
    w, h = s.w, s.h
    margin = 18
    s.box(0, 0, 1, h, RULE)
    s.icon("radar", margin + 9, 25, ACCENT, 20)
    if data.watch:
        s.text(margin+26, 24, tr("跟拍", "Follow"), 16, TEXT, BOLD)
        s.button("overview", w-79, 25, 61, tr("退出", "Exit"))
        room = h-95 if h >= 450 or 282 <= h < 360 else h
        chart = len(data.trace) >= 2
        both = chart and room >= 585
        slot = min(w-26, room-(380 if both else 232)) if room >= 355 and w >= 230 else 0
        y = 54
        if slot:
            if chart and not both:
                title = tr("雷达", "Map") if data.chart else tr("曲线", "Chart")
                s.button("chart", w-145, 25, 59, title, active=data.chart)
            if both or not (chart and data.chart):
                plot(s, data, 48, slot)
                y += slot
            else:
                _profile(s, 48, slot, data.trace)
                y += slot
        _inspector(s, y, data, room)
        y += 182
        if both:
            height = min(215, room-y-14)
            _profile(s, y, height, data.trace)
            y += height+14
        if room == h:
            return s
        _base_status(s, data, min(room, y+5))
        return s
    s.text(margin + 26, 24, tr("空域态势", "Airspace"), 16, TEXT, BOLD)
    s.text(w - margin, 25, f"{data.fps} FPS", 13, DIM, NUMBERS, "r")
    # Keep the force counts and infrastructure visible on short displays.
    plot_h = min(w - 26, h - 350) if h >= 480 and w >= 210 else 0
    compact = data.formations and 370 <= h < 514 and w >= 210
    if compact:
        plot_h = min(w - 26, h - 264)
    if plot_h:
        plot(s, data, 48, plot_h)
    y = 54 + plot_h
    off, defense = sum(data.counts[:3]), sum(data.counts[3:])
    narrow = w < 220
    for x, color, label, count in [
        (margin, RED, tr("进攻", "ATK"), off),
        (w / 2 + 10, BLUE, tr("防守", "DEF"), defense),
    ]:
        s.text(x, y + 21, label, 13, color, BOLD)
        s.text(x + (34 if narrow else 39), y + 23, count, 21 if narrow else 26, color, NUMBERS)
    if data.formations and h-y >= 176:
        s.text(margin, y+47, tr(f"编队 {len(data.squads)} 组", f"Squads {len(data.squads)}"), 12, RED)
        s.text(w/2+10, y+47, tr(f"布防 {len(data.posts)} 架", f"Guard {len(data.posts)}"), 12, BLUE)
        y += 18
    y += 48
    split = (w - 2 * margin) * (off / (off + defense) if off + defense else 0.5)
    s.box(margin, y, split, 4, RED if off + defense else RULE, 2)
    s.box(margin + split + 2, y, w - 2 * margin - split - 2, 4, BLUE if off + defense else RULE, 2)
    if compact:
        labels = ("攻击", "重型", "反辐", "侦察", "拦截") if CHINESE else ("ATK", "TNK", "ARM", "SCT", "INT")
        for i, (label, kind, count) in enumerate(zip(labels, TYPES, data.counts)):
            x = margin + (i + .5) * (w - 2 * margin) / len(labels)
            s.text(x, y + 17, label, 12, kind[3], BOLD, "m")
            s.text(x, y + 34, count, 15, TEXT, NUMBERS, "m")
    elif h - y >= 220:
        step = min(43, (h - y - 110) / 5)
        y += 13
        for (key, zh, en, color), number in zip(TYPES, data.counts):
            mid = y + step / 2
            s.box(margin, mid - 4, 8, 8, color, 2)
            s.text(margin + 17, mid - 1, tr(zh, en), 14, SOFT)
            if w >= 248 and CHINESE:
                s.text(margin + 82, mid, en.upper(), 11, DIM, NUMBERS)
            s.text(w - margin, mid + 1, number, 17, TEXT, NUMBERS, "r")
            y += step
    y = min(h - 95, y + 15) if h > 680 else h - 95
    _base_status(s, data, y)
    return s


def _base_status(s, data, y):
    w, h, margin = s.w, s.h, 18
    s.box(margin, y, w - 2 * margin, 1, RULE)
    hp = data.hp
    ink = ACCENT if hp > 0.6 else AMBER if hp > 0.3 else RED
    s.icon("shield", margin + 8, y + 24, ink, 17)
    s.text(margin + 25, y + 23, tr("基地耐久", "Base HP"), 14, SOFT)
    s.text(w - margin, y + 25, f"{hp:.0%}", 16, ink, NUMBERS, "r")
    s.box(margin, y + 41, w - 2 * margin, 6, RULE, 3)
    s.box(margin, y + 41, (w - 2 * margin) * hp, 6, ink, 3)
    sites = len(data.radars)
    ink = RED if not sites and data.radar_count else ACCENT
    s.icon("signal", margin + 8, y + 70, ink, 17)
    s.text(margin + 25, y + 70, tr("在线雷达", "Radars"), 14, SOFT)
    s.text(w - margin, y + 71, f"{sites} / {data.radar_count}", 16, ink, NUMBERS, "r")
    if h - y > 124:
        s.icon("paths", margin + 8, y + 103, AMBER, 17)
        s.text(margin + 25, y + 103, tr("参考航线", "Routes"), 14, SOFT)
        s.text(w - margin, y + 104, data.plans, 16, AMBER, NUMBERS, "r")
