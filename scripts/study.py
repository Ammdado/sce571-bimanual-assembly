"""User study (shared vs full teleop): extra measures per run, and the Excel file they go to.

Used by run_teleop.py --participant N. Each run is saved as its own JSON file in <study folder>/runs/, then
user_study.xlsx is rebuilt from all of them. So a run is never lost when the workbook is open in Excel, and runs from
two computers are merged by copying the JSON files into one folder. Don't type into the workbook: the next run
overwrites it (work in a copy).

Participants are numbers (P01, P02, ...), never names. The workbook is written with the standard library only, because
the course environment has no Excel package.
"""
import glob
import json
import os
import zipfile
from datetime import datetime
from xml.sax.saxutils import escape

import numpy as np
import pybullet as p

from scripts import teleop
from scripts.metrics import pose
from scripts.scene import BOX_SIZE
from scripts.session import PLANES

CODE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.isdir(os.path.join(CODE, "data"))               # team repo: data/ next to the code; project folder: one up
STUDY_DIR = os.path.normpath(os.path.join(CODE, "" if REPO else "..", "data", "user-study"))
WORKBOOK = "user_study.xlsx"
COMPLETED = ("success", "grasp lost", "time limit")            # other outcomes: the run was interrupted, repeat it

TOUCH_FORCE = 0.1         # a touch needs at least this normal force (N)
TOUCH_GAP = 0.2           # contacts less than this far apart in time count as one touch (s)
COLLISION_EVERY = 5       # steps between checks for other collisions
PATH_EVERY = 50           # steps between path samples (50 ms), so contact jitter does not add up

# column -> meaning; the order here is the order in the workbook
COLUMNS = {
    "participant": "Participant number. No names.",
    "condition": "shared = shared control on Lee's relative controller; full = full teleoperation, per-arm impedance. Locked during the run.",
    "condition_order": "1 if this participant did this condition first, 2 if second (from the recorded runs, not practice).",
    "trial": "Run number within this participant and condition. The same number has the same start case in both conditions and for every participant.",
    "practice": "yes = practice run, leave out of the analysis.",
    "date": "Date and time at the end of the run.",
    "tilt_left_deg": "Start tilt of the left (socket) hand about world x.",
    "tilt_right_deg": "Start tilt of the right (peg) hand about world x.",
    "angle_socket_deg": "Angle of the socket in the fingers.",
    "angle_peg_deg": "Angle of the peg in the fingers.",
    "seed": "Seed of the random start case.",
    "axis_lines": "yes = lines through the tools were shown in the top view (--axis-lines). Keep it the same for every run.",
    "hand_camera": "Which hand carried the hand camera, or none (--no-cams). Keep it the same for every run.",
    "outcome": "success = peg 30 mm into the socket with both grasps; grasp lost; time limit. 'stopped' and 'ended early' were interrupted: leave them out, the trial number is repeated.",
    "lost_grasp": "Which hand lost its part: socket hand, peg hand or both. Empty if none.",
    "completion_time_s": "Start of the run to success, simulated time. Includes the robot's own alignment move in shared. Empty without success.",
    "alignment_time_s": "First peg-socket touch to success, simulated time. Empty without both.",
    "peak_contact_force_N": "Largest total normal force between peg and socket.",
    "mean_contact_force_N": "Mean of that force while peg and socket are in contact.",
    "peg_socket_touches": f"Separate peg-socket touches (over {TOUCH_FORCE} N; gaps under {TOUCH_GAP} s count as one). A clean insertion gives 0 or 1, or a few if the peg slides along the walls.",
    "other_collisions": "Separate unwanted contacts: arm-arm, arm-table, a part with the other arm, a part with the table. Counted per pair of bodies.",
    "first_touch_offset_mm": "Distance of the peg tip from the hole's axis at the first touch. Empty if no touch.",
    "first_touch_angle_deg": "Angle between the peg's axis and the hole's axis at the first touch. Empty if no touch.",
    "socket_displacement_mm": "Farthest the socket moved from where it was at the first touch. In shared, part of this is by design: both hands share the operator's motion. Empty if no touch.",
    "operator_input_s": "Operator effort: left stick deflection + right stick deflection + 1 for each hand's up/down buttons held, summed over time. 1 = one stick held fully for 1 s.",
    "button_presses": "All button presses.",
    "trigger_presses": "L2 / R2 presses (in full teleop they switch a hand between moving and turning).",
    "idle_time_s": "Time with no stick or up/down input, not counting the robot's own alignment move. Simulated time.",
    "peg_path_mm": "Path length of the peg tip relative to the socket. Includes the robot's own alignment move in shared.",
    "run_time_s": "Length of the run, simulated time.",
    "wall_time_s": "Length of the run on the clock.",
    "slowdown": "wall_time_s / run_time_s. 1 = real time, 2 = the participant saw everything at half speed.",
    "time_START_s": "Shared only: time before the alignment button.",
    "time_PLANES_s": "Shared only: time of the robot's own alignment move.",
    "time_ALIGN_s": "Shared only: time lining up.",
    "time_INSERT_s": "Shared only: time with the insertion aid on.",
}


class Episodes:
    """Counts separate contacts: a new one starts after TOUCH_GAP without contact."""

    def __init__(self):
        self.count, self.last = 0, -np.inf

    def update(self, t, touching):
        if touching:
            if t - self.last > TOUCH_GAP:
                self.count += 1
            self.last = t


class StudyMetrics:
    """The measures TrialMetrics does not have. Call step() once after every physics step."""

    def __init__(self, robots, session):
        self.ses, self.peg, self.socket = session, session.peg, session.socket
        left, right = robots["left"], robots["right"]
        fixed = [b for b in range(p.getNumBodies()) if b not in (left, right, self.peg, self.socket)]     # plane, table
        self.pairs = [(left, right), (self.peg, left), (self.socket, right)]
        self.pairs += [(b, f) for b in (left, right, self.peg, self.socket) for f in fixed]
        self.other = {pair: Episodes() for pair in self.pairs}
        self.touches = Episodes()
        self.edges = teleop.ButtonEdges()
        self.held = (False, False)
        self.t, self.n = 0.0, 0
        self.input = self.idle = self.path = self.socket_disp = 0.0
        self.buttons = self.triggers = 0
        self.first_touch = None                                # (time, offset m, angle rad, socket position)
        self.last_tip = self._tip()

    def _tip(self):
        """Peg tip in the socket frame (the hole opens along +z)."""
        (pp, Rp), (ps, Rs) = pose(self.peg), pose(self.socket)
        return Rs.T @ (pp + Rp @ np.array([0.0, 0.0, BOX_SIZE[2]]) - ps)

    def _collision(self, a, b):
        # c[3] is the link of body a: -1 is the base, which stands on the table
        arm = a in (self.ses.robots["left"], self.ses.robots["right"])
        return any(c[9] > TOUCH_FORCE and not (arm and c[3] < 0) for c in p.getContactPoints(bodyA=a, bodyB=b))

    def step(self, dt, axes, buttons):
        self.t += dt
        self.n += 1
        if axes is not None:
            dz = [0.0 if abs(a) < teleop.DEADZONE else a for a in axes[:4]]
            updown = (buttons[teleop.BTN_DPAD_UP] or buttons[teleop.BTN_DPAD_DOWN]) + (buttons[teleop.BTN_TRIANGLE] or buttons[teleop.BTN_CROSS])
            effort = min(1.0, np.hypot(dz[0], dz[1])) + min(1.0, np.hypot(dz[2], dz[3])) + updown
            self.input += effort * dt
            if effort == 0 and self.ses.state_now() != PLANES:
                self.idle += dt
            self.buttons += len(self.edges.update(buttons))
            held = teleop.triggers(axes)
            self.triggers += sum(h and not was for h, was in zip(held, self.held))
            self.held = held
        touching = sum(c[9] for c in p.getContactPoints(bodyA=self.peg, bodyB=self.socket)) > TOUCH_FORCE
        self.touches.update(self.t, touching)
        if touching and self.first_touch is None:
            tip = self._tip()
            (_, Rp), (ps, Rs) = pose(self.peg), pose(self.socket)
            self.first_touch = (self.t, float(np.hypot(tip[0], tip[1])), float(np.arccos(np.clip(-Rp[:, 2] @ Rs[:, 2], -1, 1))), ps)
        if self.first_touch is not None:
            self.socket_disp = max(self.socket_disp, float(np.linalg.norm(pose(self.socket)[0] - self.first_touch[3])))
        if self.n % COLLISION_EVERY == 0:
            for pair, episodes in self.other.items():
                episodes.update(self.t, self._collision(*pair))
        if self.n % PATH_EVERY == 0:
            tip = self._tip()
            self.path += float(np.linalg.norm(tip - self.last_tip))
            self.last_tip = tip

    def row(self, base, lost):
        """One run for the workbook. base: TrialMetrics.summary(); lost: names of the hands that lost their part."""
        touch, success = self.first_touch, base["success_time_s"]
        hands = {"left": "socket hand", "right": "peg hand"}
        return {
            "date": base["date"], "outcome": base["outcome"],
            "lost_grasp": "both" if len(lost) == 2 else hands[lost[0]] if lost else "",
            "completion_time_s": success,
            "alignment_time_s": "" if touch is None or success == "" else round(max(0.0, success - touch[0]), 2),
            "peak_contact_force_N": base["peak_contact_force_N"], "mean_contact_force_N": base["mean_contact_force_N"],
            "peg_socket_touches": self.touches.count,
            "other_collisions": sum(e.count for e in self.other.values()),
            "first_touch_offset_mm": "" if touch is None else round(touch[1] * 1000, 1),
            "first_touch_angle_deg": "" if touch is None else round(float(np.degrees(touch[2])), 1),
            "socket_displacement_mm": "" if touch is None else round(self.socket_disp * 1000, 1),
            "operator_input_s": round(float(self.input), 2), "button_presses": self.buttons, "trigger_presses": self.triggers,
            "idle_time_s": round(self.idle, 2), "peg_path_mm": round(self.path * 1000, 1),
            "run_time_s": base["sim_time_s"], "wall_time_s": base["wall_time_s"],
            "slowdown": round(base["wall_time_s"] / base["sim_time_s"], 2) if base["sim_time_s"] else "",
            **{f"time_{s}_s": base[f"time_{s}_s"] for s in ("START", "PLANES", "ALIGN", "INSERT")},
        }


# ---------- saving ----------
def load_runs(folder):
    rows = []
    for path in glob.glob(os.path.join(folder, "runs", "*.json")):
        with open(path, encoding="utf-8") as f:
            rows.append(json.load(f))
    return sorted(rows, key=lambda r: r["date"])


def next_trial(folder, participant, condition, practice):
    """1 + the completed runs so far, so an interrupted run is repeated with the same start case."""
    return 1 + sum(r["participant"] == participant and r["condition"] == condition and r["practice"] == practice
                   and r["outcome"] in COMPLETED for r in load_runs(folder))


def start_seed(trial, practice):
    return (2000 if practice == "yes" else 1000) + trial


def save_run(folder, row):
    """Save one run and rebuild the workbook. Returns (workbook path, True if it could be written)."""
    os.makedirs(os.path.join(folder, "runs"), exist_ok=True)
    kind = "practice" if row["practice"] == "yes" else "trial"
    name = f"{row['participant']}_{row['condition']}_{kind}{row['trial']:02d}_{datetime.now():%Y%m%d-%H%M%S}.json"
    with open(os.path.join(folder, "runs", name), "w", encoding="utf-8") as f:
        json.dump(row, f, indent=1)
    return build_workbook(folder)


def build_workbook(folder):
    rows = load_runs(folder)
    order = {}
    for r in rows:
        if r["practice"] == "no" and r["outcome"] in COMPLETED:
            done = order.setdefault(r["participant"], [])
            if r["condition"] not in done:
                done.append(r["condition"])
    table = [list(COLUMNS)]
    for r in rows:
        done = order.get(r["participant"], [])
        r["condition_order"] = done.index(r["condition"]) + 1 if r["practice"] == "no" and r["condition"] in done else ""
        table.append([r.get(c, "") for c in COLUMNS])
    path = os.path.join(folder, WORKBOOK)
    try:
        write_xlsx(path, [("Runs", table, [max(11, len(c) + 4) for c in COLUMNS]),
                          ("Data dictionary", [["Column", "Meaning"]] + [list(i) for i in COLUMNS.items()], [26, 150])])
    except PermissionError:                                    # open in Excel
        return path, False
    return path, True


def _column(i):
    name = ""
    i += 1
    while i:
        i, r = divmod(i - 1, 26)
        name = chr(65 + r) + name
    return name


def write_xlsx(path, sheets):
    """Minimal workbook. sheets: list of (name, rows, column widths); the first row is a bold, frozen, filtered header."""
    ns = 'xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main"'
    rel = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
    pkg = "http://schemas.openxmlformats.org/package/2006"
    ct = "application/vnd.openxmlformats-officedocument.spreadsheetml"
    head = '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'

    def cell(value, r, c):
        ref, style = f"{_column(c)}{r + 1}", ' s="1"' if r == 0 else ""
        if value == "" or value is None:
            return ""
        if isinstance(value, (int, float)):
            return f'<c r="{ref}"{style}><v>{value}</v></c>'
        return f'<c r="{ref}"{style} t="inlineStr"><is><t>{escape(str(value))}</t></is></c>'

    def sheet(rows, widths):
        cols = "".join(f'<col min="{i + 1}" max="{i + 1}" width="{w}" customWidth="1"/>' for i, w in enumerate(widths))
        data = "".join(f'<row r="{r + 1}">' + "".join(cell(v, r, c) for c, v in enumerate(row)) + "</row>" for r, row in enumerate(rows))
        return (f'{head}<worksheet {ns}><sheetViews><sheetView workbookViewId="0"><pane ySplit="1" topLeftCell="A2" '
                f'activePane="bottomLeft" state="frozen"/></sheetView></sheetViews><cols>{cols}</cols><sheetData>{data}</sheetData>'
                f'<autoFilter ref="A1:{_column(len(widths) - 1)}{len(rows)}"/></worksheet>')

    ids = range(1, len(sheets) + 1)
    files = {
        "[Content_Types].xml": f'{head}<Types xmlns="{pkg}/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                               f'<Default Extension="xml" ContentType="application/xml"/><Override PartName="/xl/workbook.xml" ContentType="{ct}.sheet.main+xml"/>'
                               f'<Override PartName="/xl/styles.xml" ContentType="{ct}.styles+xml"/>'
                               + "".join(f'<Override PartName="/xl/worksheets/sheet{i}.xml" ContentType="{ct}.worksheet+xml"/>' for i in ids) + "</Types>",
        "_rels/.rels": f'{head}<Relationships xmlns="{pkg}/relationships"><Relationship Id="rId1" Type="{rel}/officeDocument" Target="xl/workbook.xml"/></Relationships>',
        "xl/workbook.xml": f'{head}<workbook {ns} xmlns:r="{rel}"><sheets>'
                           + "".join(f'<sheet name="{escape(s[0])}" sheetId="{i}" r:id="rId{i}"/>' for i, s in zip(ids, sheets)) + "</sheets></workbook>",
        "xl/_rels/workbook.xml.rels": f'{head}<Relationships xmlns="{pkg}/relationships">'
                                      + "".join(f'<Relationship Id="rId{i}" Type="{rel}/worksheet" Target="worksheets/sheet{i}.xml"/>' for i in ids)
                                      + f'<Relationship Id="rId{len(sheets) + 1}" Type="{rel}/styles" Target="styles.xml"/></Relationships>',
        "xl/styles.xml": f'{head}<styleSheet {ns}><fonts count="2"><font><sz val="11"/><name val="Calibri"/></font><font><b/><sz val="11"/><name val="Calibri"/></font></fonts>'
                         '<fills count="2"><fill><patternFill patternType="none"/></fill><fill><patternFill patternType="gray125"/></fill></fills>'
                         '<borders count="1"><border><left/><right/><top/><bottom/><diagonal/></border></borders><cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs>'
                         '<cellXfs count="2"><xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/><xf numFmtId="0" fontId="1" fillId="0" borderId="0" xfId="0" applyFont="1"/></cellXfs><cellStyles count="1"><cellStyle name="Normal" xfId="0" builtinId="0"/></cellStyles></styleSheet>',
    }
    files.update({f"xl/worksheets/sheet{i}.xml": sheet(s[1], s[2]) for i, s in zip(ids, sheets)})
    tmp = path + ".tmp"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
        for name, text in files.items():
            z.writestr(name, text)
    try:
        os.replace(tmp, path)                                  # all or nothing; fails while Excel has the file open
    except PermissionError:
        os.remove(tmp)
        raise
