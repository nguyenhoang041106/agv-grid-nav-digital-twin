"""make_stills.py - still frames, storyboards and real-vs-twin images from the filmed clips.

READ-ONLY helper: it reads the mission logs (results/real_runs/<ID>_log.txt) and the real videos
(videos/real/<ID>_real.mp4) and writes PNG files to videos/stills/. It changes no code and no log.
Needs: ffmpeg on the PATH (or imageio-ffmpeg), Pillow; 'side' also needs pygame-ce (real_ui).

Time sync: OFFSET = the video time (seconds) at which the robot FIRST MOVES. Find it with 'sheet'
(a labelled grid of frames), then every log event is placed at
    video time = OFFSET + (event time - time of the first motion)      (log times are real time)

Commands (run from this folder; IDs as in video_index.md):
  python make_stills.py sheet M1_box_1_0_t2 [--from 2 --to 14 --step 0.5]
        -> <ID>_sheet.png : frames with their video time, to read OFFSET
  python make_stills.py events M1_box_1_0_t2
        -> prints every decision of the log with its time
  python make_stills.py stills M1_box_1_0_t2 --offset 6.4 [--crop x,y,w,h]
        -> <ID>_still_<n>.png (cropped) + <ID>_still_<n>_full.png, one per decision, and <ID>_stills.txt
  python make_stills.py storyboard M1_box_1_0_t2 --offset 6.4 [--crop x,y,w,h]
        -> <ID>_storyboard.png : 4-6 numbered panels (start, sonar block, turn, replan, end)
  python make_stills.py side M1_box_1_0_t2 --offset 6.4 [--crop x,y,w,h]
        -> <ID>_side_<n>.png : real frame | replay (real_ui) at the same moment, one per key decision,
           and <ID>_side.png : all key decisions stacked
  python make_stills.py at T4_turns_t1 3.0 4.2 [--crop x,y,w,h]
        -> <ID>_at_<time>.png : plain frames at given video times (tests have no @AGV log)
Options: --video PATH (another video file), --out DIR (default videos/stills).
Panel captions are short English; Vietnamese callouts are added in the report.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
ROOT = os.path.dirname(HERE)
RUNS = os.path.join(HERE, "results", "real_runs")
REAL_VIDEOS = os.path.join(ROOT, "videos", "real")
STILLS = os.path.join(ROOT, "videos", "stills")
T0 = {"M1_box_1_0_t0": "runA_box_1_0.txt", "M2_box_1_1_t0": "runB_box_1_1.txt"}
FONT_PATHS = ["/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
              "C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/segoeui.ttf",
              "/Library/Fonts/Arial.ttf"]
NAMES = {0: "N", 1: "E", 2: "S", 3: "W"}


# ---------------------------------------------------------------------------- helpers
def ffmpeg_exe():
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        raise SystemExit("ffmpeg not found: install ffmpeg or 'pip install imageio-ffmpeg'")


def font(size):
    from PIL import ImageFont
    for p in FONT_PATHS:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def layout_of(take_id):
    return {(int(r), int(c)) for r, c in re.findall(r"box_(\d+)_(\d+)", take_id)}


def log_path(take_id):
    return os.path.join(RUNS, T0.get(take_id, take_id + "_log.txt"))


def video_path(take_id, given=None):
    p = given or os.path.join(REAL_VIDEOS, take_id + "_real.mp4")
    if not os.path.exists(p):
        raise SystemExit("video not found: " + p)
    return p


def grab(video, t, crop=None):
    """-> PIL image of the frame at video time t (seconds)."""
    from PIL import Image
    fd, tmp = tempfile.mkstemp(suffix=".png")
    os.close(fd)
    try:
        subprocess.run([ffmpeg_exe(), "-v", "error", "-y", "-ss", "%.3f" % max(0.0, t), "-i", video,
                        "-frames:v", "1", tmp], check=True)
        im = Image.open(tmp).convert("RGB")
        im.load()
    finally:
        os.remove(tmp)
    if crop:
        x, y, w, h = crop
        im = im.crop((x, y, x + w, y + h))
    return im


def caption(im, text, num=None, size=None):
    """Return the image with a caption bar underneath ('n  text')."""
    from PIL import Image, ImageDraw
    size = size or max(16, im.width // 40)
    f = font(size)
    bar = int(size * 1.8)
    out = Image.new("RGB", (im.width, im.height + bar), (255, 255, 255))
    out.paste(im, (0, 0))
    d = ImageDraw.Draw(out)
    x = 8
    if num is not None:
        r = int(size * 0.8)
        cy = im.height + bar // 2
        d.ellipse((x, cy - r, x + 2 * r, cy + r), fill=(200, 30, 30))
        s = str(num)
        tw = d.textlength(s, font=f)
        d.text((x + r - tw / 2, cy - size * 0.6), s, fill="white", font=f)
        x += 2 * r + 10
    d.text((x, im.height + (bar - size) // 2 - 2), text, fill=(0, 0, 0), font=f)
    return out


def grid(images, cols, gap=12, bg=(255, 255, 255)):
    from PIL import Image
    w = max(i.width for i in images)
    h = max(i.height for i in images)
    rows = (len(images) + cols - 1) // cols
    out = Image.new("RGB", (cols * w + (cols + 1) * gap, rows * h + (rows + 1) * gap), bg)
    for k, im in enumerate(images):
        r, c = divmod(k, cols)
        out.paste(im, (gap + c * (w + gap), gap + r * (h + gap)))
    return out


def fit_height(im, h):
    return im.resize((max(1, round(im.width * h / im.height)), h))


def save(im, out_dir, name):
    os.makedirs(out_dir, exist_ok=True)
    p = os.path.join(out_dir, name)
    im.save(p)
    print("saved", p)
    return p


# ---------------------------------------------------------------------------- log events
class Moment:
    def __init__(self, t, kind, text, key):
        self.t = t            # seconds after START (log time)
        self.kind = kind      # START, SONAR, CMD, END
        self.text = text
        self.key = key        # True = a decision for the storyboard / side-by-side


def moments(take_id):
    """-> (moments, t_motion, status): decisions of the last run in the log, times in s after START."""
    import telemetry
    path = log_path(take_id)
    if not os.path.exists(path):
        raise SystemExit("log not found: " + path)
    p = telemetry.load(path)
    if not p.runs:
        raise SystemExit("no @AGV lines in " + path + " (tests: use 'at' with video times)")
    run = p.runs[-1]
    ms0 = run.ms0
    ev = run.events
    out = [Moment(0.0, "START", "start %s facing %s, goal %s" % (
        "(%d,%d)" % run.start, NAMES.get(run.heading, "?"), "(%d,%d)" % run.goal), True)]
    prev_blocked = False
    for e in ev:
        t = telemetry.ticks_diff(e.ms, ms0) / 1000.0
        node = "(%d,%d)" % e.node
        if e.kind == "SONAR":
            d = "no echo" if e.cm is None or e.cm > 900 else "%.1f cm" % e.cm
            if e.hit:
                out.append(Moment(t, "SONAR", "sonar %s: %s blocked -> replan" % (d, node), True))
            else:
                out.append(Moment(t, "SONAR", "sonar %s: %s clear" % (d, node), False))
            prev_blocked = bool(e.hit)
        else:
            word = {"F": "drive to", "L": "turn left at", "R": "turn right at", "U": "U-turn at"}[e.cmd]
            out.append(Moment(t, "CMD", "%s %s, facing %s" % (word, node, NAMES.get(e.heading, "?")),
                              prev_blocked))
            prev_blocked = False
    end_t = out[-1].t
    st = run.status or "cut off"
    end_txt = {"ARRIVED": "ARRIVED at %s" % ("(%d,%d)" % run.end_node),
               "NO_PATH": "NO_PATH: stops safely at %s" % ("(%d,%d)" % run.end_node)}.get(st, st)
    out.append(Moment(end_t + 0.4, "END", end_txt, True))
    first = next((m for m in out if m.kind == "SONAR"), None)
    t_motion = first.t if first else 0.0
    return out, t_motion, st


def key_moments(ms, limit=6, least=4):
    """Decisions for the storyboard: start, sonar blocks, the turn after each block, end.
    A run without a block (M0, M2) gets its turns and drives added, so it still has 4-5 panels."""
    keys = [m for m in ms if m.key]
    if len(keys) < least:
        extra = [m for m in ms if m.kind == "CMD" and not m.key]
        turns = [m for m in extra if not m.text.startswith("drive")]
        drives = [m for m in extra if m.text.startswith("drive")]
        want = limit - 1 - len(keys)
        pick = turns[:want]
        if len(pick) < want and drives:
            step = max(1, len(drives) // (want - len(pick) + 1))
            pick += drives[step - 1::step][:want - len(pick)]
        keys = sorted(keys + pick, key=lambda m: m.t)
    if len(keys) <= limit:
        return keys
    return keys[:limit - 1] + [keys[-1]]          # always keep start and end


def vtime(m, offset, t_motion):
    if m.kind == "START":
        return offset - 0.4                       # robot still standing on the start node
    return offset + (m.t - t_motion)


# ---------------------------------------------------------------------------- replay frame
def replay_frames(take_id, times):
    """-> list of PIL images of real_ui (real | twin) at the given log times."""
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame
    from PIL import Image
    import real_ui
    pygame.init()
    screen = pygame.display.set_mode((real_ui.W, real_ui.H))
    ui = real_ui.RealUI()
    if not ui.load_file(log_path(take_id), layout_of(take_id)):
        raise SystemExit("real_ui cannot load " + log_path(take_id))
    ui.name = take_id
    ui.playing = False
    out = []
    for t in times:
        ui.t = max(0.0, min(t, ui.total()))
        ui.draw(screen)
        raw = pygame.image.tostring(screen, "RGB")
        out.append(Image.frombytes("RGB", screen.get_size(), raw))
    pygame.quit()
    return out


# ---------------------------------------------------------------------------- commands
def cmd_sheet(a):
    v = video_path(a.id, a.video)
    ims, t = [], a.start
    while t <= a.end + 1e-6:
        im = grab(v, t, a.crop)
        im = im.resize((360, max(1, round(im.height * 360 / im.width))))
        ims.append(caption(im, "%.1f s" % t, size=18))
        t += a.step
    return save(grid(ims, 6), a.out, a.id + "_sheet.png")


def cmd_events(a):
    ms, t_motion, st = moments(a.id)
    print("%s: %s, first motion %.2f s after START" % (a.id, st, t_motion))
    for m in ms:
        print("  %6.2f s  %-5s %s %s" % (m.t, m.kind, "*" if m.key else " ", m.text))
    print("  (* = used in the storyboard / side-by-side)")


def cmd_stills(a):
    ms, t_motion, st = moments(a.id)
    v = video_path(a.id, a.video)
    lines = ["%s  offset %.2f s  (%s)" % (a.id, a.offset, st), "n  video_s  log_s  what"]
    for n, m in enumerate(ms, 1):
        vt = vtime(m, a.offset, t_motion)
        full = grab(v, vt)
        save(full, a.out, "%s_still_%d_full.png" % (a.id, n))
        im = full.crop((a.crop[0], a.crop[1], a.crop[0] + a.crop[2], a.crop[1] + a.crop[3])) if a.crop else full
        save(caption(im, m.text, n), a.out, "%s_still_%d.png" % (a.id, n))
        lines.append("%d  %.2f  %.2f  %s" % (n, vt, m.t, m.text))
    p = os.path.join(a.out, a.id + "_stills.txt")
    with open(p, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("saved", p)


def cmd_storyboard(a):
    ms, t_motion, st = moments(a.id)
    v = video_path(a.id, a.video)
    panels = []
    for n, m in enumerate(key_moments(ms), 1):
        im = grab(v, vtime(m, a.offset, t_motion), a.crop)
        im = im.resize((640, max(1, round(im.height * 640 / im.width))))
        panels.append(caption(im, m.text, n, size=20))
    cols = 3 if len(panels) > 4 else 2
    return save(grid(panels, cols), a.out, a.id + "_storyboard.png")


def cmd_side(a):
    from PIL import Image
    ms, t_motion, st = moments(a.id)
    v = video_path(a.id, a.video)
    keys = key_moments(ms)
    reps = replay_frames(a.id, [m.t if m.kind != "END" else m.t + 1.0 for m in keys])
    rows = []
    for n, (m, rep) in enumerate(zip(keys, reps), 1):
        real = fit_height(grab(v, vtime(m, a.offset, t_motion), a.crop), 600)
        rep = fit_height(rep, 600)
        row = Image.new("RGB", (real.width + rep.width + 12, 600), (255, 255, 255))
        row.paste(real, (0, 0))
        row.paste(rep, (real.width + 12, 0))
        row = caption(row, "real robot (left) | replay of the log next to the twin (right): " + m.text,
                      n, size=22)
        save(row, a.out, "%s_side_%d.png" % (a.id, n))
        rows.append(row)
    return save(grid(rows, 1), a.out, a.id + "_side.png")


def cmd_at(a):
    v = video_path(a.id, a.video)
    for t in a.times:
        save(grab(v, t, a.crop), a.out, "%s_at_%.2f.png" % (a.id, t))


def parse_crop(s):
    if not s:
        return None
    v = [int(x) for x in s.split(",")]
    if len(v) != 4:
        raise argparse.ArgumentTypeError("--crop needs x,y,w,h")
    return v


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p, offset=False):
        p.add_argument("id")
        p.add_argument("--video")
        p.add_argument("--out", default=STILLS)
        p.add_argument("--crop", type=parse_crop)
        if offset:
            p.add_argument("--offset", type=float, required=True,
                           help="video time (s) when the robot first moves (read it from 'sheet')")
        return p

    p = common(sub.add_parser("sheet"))
    p.add_argument("--from", dest="start", type=float, default=2.0)
    p.add_argument("--to", dest="end", type=float, default=14.0)
    p.add_argument("--step", type=float, default=0.5)
    sub.add_parser("events").add_argument("id")
    for name in ("stills", "storyboard", "side"):
        common(sub.add_parser(name), offset=True)
    p = common(sub.add_parser("at"))
    p.add_argument("times", type=float, nargs="+")
    a = ap.parse_args(argv)
    {"sheet": cmd_sheet, "events": cmd_events, "stills": cmd_stills, "storyboard": cmd_storyboard,
     "side": cmd_side, "at": cmd_at}[a.cmd](a)
    return 0


if __name__ == "__main__":
    sys.exit(main())
