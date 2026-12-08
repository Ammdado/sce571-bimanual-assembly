"""User study export: an Excel file with the runs and a short PDF with the general statistics.

    python build_user_study.py [output folder]      (default: the Desktop)

Reads data/user-study/runs/*.json. Needs pandas, scipy, openpyxl, matplotlib and xelatex (not the course environment).
All numbers in the PDF's tables and text come from the data; the wording of the notes was written for the 14
participants of 2026-12-08, so read them again if the data change.
"""
import glob
import json
import os
import re
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from openpyxl import Workbook
from openpyxl.styles import Alignment, Font
from openpyxl.utils import get_column_letter
from scipy import stats

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser("~"), "Desktop")
BUILD = os.path.join(HERE, "build")
NAME_XLSX, NAME_PDF = "SCE571_User_Study_Data.xlsx", "SCE571_User_Study_Statistics.pdf"
LIMIT = 120.0


# ---------------------------------------------------------------- data
def dictionary():
    """The workbook of run_teleop.py has the column order and meanings; read them from there."""
    d = pd.read_excel(os.path.join(PROJECT, "data", "user-study", "user_study.xlsx"), sheet_name="Data dictionary")
    return dict(zip(d["Column"], d["Meaning"]))


rows = [json.load(open(f, encoding="utf-8")) for f in glob.glob(os.path.join(PROJECT, "data", "user-study", "runs", "*.json"))]
runs = pd.DataFrame(rows).replace("", np.nan).infer_objects()
runs["date"] = pd.to_datetime(runs["date"])
runs = runs.sort_values("date")
done = runs["outcome"].isin(["success", "grasp lost", "time limit"]) & (runs["practice"] == "no")
interrupted, runs = runs[~done].copy(), runs[done].copy()
runs["condition_order"] = runs.groupby("participant").cumcount() + 1
runs = runs.sort_values(["participant", "condition_order"])
MEANING = dictionary()
COLS = list(MEANING)
assert set(runs.columns) <= set(COLS), set(runs.columns) - set(COLS)


# ---------------------------------------------------------------- Excel
def sheet(wb, title, header, body, widths, wrap=False):
    ws = wb.create_sheet(title)
    ws.append(header)
    for r in body:
        ws.append([None if (not isinstance(v, str) and pd.isna(v)) else v.to_pydatetime() if isinstance(v, pd.Timestamp)
                   else v.item() if isinstance(v, np.generic) else v for v in r])
    for c in ws[1]:
        c.font, c.alignment = Font(name="Arial", size=10, bold=True), Alignment(wrap_text=True, vertical="top")
    for line in ws.iter_rows(min_row=2):
        for c in line:
            c.font, c.alignment = Font(name="Arial", size=10), Alignment(wrap_text=wrap, vertical="top")
            if c.is_date:
                c.number_format = "yyyy-mm-dd hh:mm"
    for i, w in enumerate(widths, 1):
        ws.column_dimensions[get_column_letter(i)].width = w
    return ws


wb = Workbook()
wb.remove(wb.active)
width = [17 if c == "date" else max(11, min(16, len(c) * 0.7)) for c in COLS]
ws = sheet(wb, "Runs", COLS, runs.reindex(columns=COLS).itertuples(index=False), width)
ws.freeze_panes, ws.auto_filter.ref = "C2", ws.dimensions
ws.row_dimensions[1].height = 42
if len(interrupted):
    ws = sheet(wb, "Interrupted runs", COLS, interrupted.reindex(columns=COLS).itertuples(index=False), width)
    ws.freeze_panes, ws.row_dimensions[1].height = "C2", 42
ws = sheet(wb, "Data dictionary", ["Column", "Meaning"], MEANING.items(), [26, 110], wrap=True)
ws.freeze_panes = "A2"
wb.save(os.path.join(OUT, NAME_XLSX))


# ---------------------------------------------------------------- statistics
s = runs[runs["condition"] == "shared"].set_index("participant").sort_index()
f = runs[runs["condition"] == "full"].set_index("participant").sort_index()
assert list(s.index) == list(f.index) and s.index.is_unique and f.index.is_unique
N = len(s)
ok_s, ok_f = s["outcome"] == "success", f["outcome"] == "success"


def mcnemar(a, b):
    """Exact McNemar test on two yes/no columns of the same participants."""
    only_a, only_b = int((a & ~b).sum()), int((b & ~a).sum())
    return stats.binomtest(only_a, only_a + only_b).pvalue


def wilcoxon(a, b):
    """Exact two-sided Wilcoxon signed-rank test over the participants with both values; equal pairs are dropped."""
    d = (a - b).dropna()
    d = d[d.abs() > 1e-9]
    return stats.wilcoxon(d, method="exact").pvalue


def touched(d, col):
    return d[col].where(d["peg_socket_touches"] > 0).astype(float)


for d in (s, f):
    d["idle_pct"] = 100 * d["idle_time_s"] / (d["run_time_s"] - d["time_PLANES_s"])

p_success = mcnemar(ok_s, ok_f)
# strict check for the slower simulation in shared: no more clock time than the same person had in their full run
in_budget = ok_s & (ok_f | (s["wall_time_s"] <= f["wall_time_s"]))
p_budget = mcnemar(in_budget, ok_f)


def num(x, nd):
    return f"{x:.{nd}f}"


def cell(x, nd):
    x = x.dropna()
    return f"{num(x.median(), nd)} & {num(x.mean(), nd)} ({num(x.std(), nd)}) & {num(x.min(), nd)}--{num(x.max(), nd)}"


def pval(p):
    return f"{p:.3f}" if p >= 0.001 else "$<$0.001"


def line(label, a, b, nd, test=False):
    return f"{label} & {cell(a, nd)} & {cell(b, nd)} & {pval(wilcoxon(a, b)) if test else '--'} " + r"\\"


everyone = [
    line("Run length (s)", s["run_time_s"], f["run_time_s"], 1, True),
    line("Peg path (mm)", s["peg_path_mm"], f["peg_path_mm"], 0, True),
    line("Operator input (s)", s["operator_input_s"], f["operator_input_s"], 1, True),
    line(r"Time without input (\%)", s["idle_pct"], f["idle_pct"], 0, True),
    line("Peg--socket touches", s["peg_socket_touches"], f["peg_socket_touches"], 1),
    line("Clock time / simulated time", s["slowdown"], f["slowdown"], 2),
]
contact = [
    line("Offset at first touch (mm)", touched(s, "first_touch_offset_mm"), touched(f, "first_touch_offset_mm"), 1),
    line("Angle at first touch (deg)", touched(s, "first_touch_angle_deg"), touched(f, "first_touch_angle_deg"), 1),
    line("Peak contact force (N)", touched(s, "peak_contact_force_N"), touched(f, "peak_contact_force_N"), 1),
    line("Mean contact force (N)", touched(s, "mean_contact_force_N"), touched(f, "mean_contact_force_N"), 1),
]


def result(d, who):
    return num(d.loc[who, "completion_time_s"], 1) if d.loc[who, "outcome"] == "success" else d.loc[who, "outcome"]


def force(d, who):
    return num(d.loc[who, "peak_contact_force_N"], 1) if d.loc[who, "peg_socket_touches"] > 0 else "no touch"


people = [f"{w} & {'shared' if s.loc[w, 'condition_order'] == 1 else 'full'} & {result(s, w)} & {result(f, w)} & "
          f"{force(s, w)} & {force(f, w)} & {num(s.loc[w, 'peg_path_mm'], 0)} & {num(f.loc[w, 'peg_path_mm'], 0)} " + r"\\"
          for w in s.index]


# ---------------------------------------------------------------- figure (black and white)
os.makedirs(BUILD, exist_ok=True)
plt.rcParams.update({"font.family": "Calibri", "font.size": 10})
fig, ax = plt.subplots(figsize=(6.3, 4.4))
for i, w in enumerate(s.index):
    ax.axhline(i, color="0.88", lw=0.7, zorder=0)
    for d, dy, mark in ((s, -0.23, "o"), (f, 0.23, "s")):
        good = d.loc[w, "outcome"] == "success"
        ax.plot(d.loc[w, "run_time_s"], i + dy, mark, ms=5, mec="black", mew=1, mfc="black" if good else "white", clip_on=False)
ax.axvline(LIMIT, color="0.6", lw=0.8, ls="--", zorder=0)
ax.set(yticks=range(N), yticklabels=s.index, ylim=(N - 0.4, -0.6), xlim=(0, 126), xticks=range(0, 121, 20),
       xlabel="Time when the run ended (simulated seconds)")
ax.tick_params(axis="y", length=0)
for side in ("top", "right", "left"):
    ax.spines[side].set_visible(False)
key = [plt.Line2D([], [], marker=m, ls="", ms=5, mec="black", mfc=c, label=t) for m, c, t in
       (("o", "black", "shared, finished"), ("s", "black", "full, finished"), ("o", "white", "shared, time limit"), ("s", "white", "full, time limit"))]
ax.legend(handles=key, ncol=4, loc="lower center", bbox_to_anchor=(0.48, 1.0), frameon=False, handletextpad=0.2, columnspacing=1.4)
fig.savefig(os.path.join(BUILD, "times.pdf"), bbox_inches="tight")


# ---------------------------------------------------------------- PDF
both = int((ok_s & ok_f).sum())
first_s = int((s["condition_order"] == 1).sum())
touch_f, touch_s = int((f["peg_socket_touches"] > 0).sum()), int((s["peg_socket_touches"] > 0).sum())
start = s.iloc[0]
assert (runs[["tilt_left_deg", "tilt_right_deg", "angle_socket_deg", "angle_peg_deg"]].nunique() == 1).all()
assert runs["lost_grasp"].isna().all() and runs["other_collisions"].sum() == 0
big = s["peak_contact_force_N"].idxmax()
slow = s["slowdown"].idxmax()
both_times = "; ".join(f"{w}: {num(s.loc[w, 'completion_time_s'], 1)} s in shared, {num(f.loc[w, 'completion_time_s'], 1)} s in full"
                       for w in s.index[ok_s & ok_f])
V = {
    "N": N, "RUNS": len(runs), "OKS": int(ok_s.sum()), "OKF": int(ok_f.sum()),
    "PCTS": round(100 * ok_s.mean()), "PCTF": round(100 * ok_f.mean()),
    "BOTH": both, "ONLYS": int((ok_s & ~ok_f).sum()), "ONLYF": int((ok_f & ~ok_s).sum()), "NONE": int((~ok_s & ~ok_f).sum()),
    "PSUCC": num(p_success, 3), "TMED": num(s["completion_time_s"].median(), 1), "TMIN": num(s["completion_time_s"].min(), 1),
    "TMAX": num(s["completion_time_s"].max(), 1), "TMEAN": num(s["completion_time_s"].mean(), 1), "TSD": num(s["completion_time_s"].std(), 1),
    "BTIMES": both_times, "TOUCHS": touch_s, "TOUCHF": touch_f, "NOTOUCHF": N - touch_f,
    "FIRSTS": first_s, "FIRSTF": N - first_s,
    "TL": num(start["tilt_left_deg"], 0), "TR": num(start["tilt_right_deg"], 0),
    "AS": num(start["angle_socket_deg"], 0), "AP": num(start["angle_peg_deg"], 0).replace("-", "--"),
    "SLOWS": num(s["slowdown"].median(), 2), "SLOWF": num(f["slowdown"].median(), 2),
    "LIMS": num(LIMIT * s["slowdown"].median(), 0), "LIMF": num(LIMIT * f["slowdown"].median(), 0),
    "BUDGET": int(in_budget.sum()), "PBUDGET": num(p_budget, 2),
    "BIG": big, "BIGN": num(s.loc[big, "peak_contact_force_N"], 0), "RESTN": num(s["peak_contact_force_N"].drop(big).max(), 0),
    "SLOWP": slow, "SLOWPV": num(s.loc[slow, "slowdown"], 1),
    "ST0": num(s["time_START_s"].mean(), 0), "ST1": num(s["time_PLANES_s"].mean(), 0),
    "ST2": num(s["time_ALIGN_s"].mean(), 0), "ST3": num(s["time_INSERT_s"].mean(), 0),
    "NOAID": " and ".join(s.index[s["time_INSERT_s"] == 0]),
    "EVERYONE": "\n".join(everyone), "CONTACT": "\n".join(contact), "PEOPLE": "\n".join(people),
}
TEX = r"""\documentclass[11pt,a4paper]{article}
\usepackage[hmargin=2cm,top=1.6cm,bottom=1.8cm,footskip=0.8cm]{geometry}
\usepackage{fontspec,booktabs,graphicx,enumitem,array}
\setmainfont{Calibri}
\setlength{\parindent}{0pt}\setlength{\parskip}{5pt}
\setlist{topsep=1pt,itemsep=2pt,parsep=0pt,leftmargin=1.3em}
\setlength{\tabcolsep}{4.5pt}
\newcommand{\head}[1]{\vspace{5pt}\textbf{\large #1}\par}
\begin{document}
{\LARGE\textbf{User study: general statistics}}

SCE571, Group 4. Bimanual peg-in-socket, shared control vs full teleoperation. Data from 8 December 2026.

\head{1. What we ran}
@N@ participants each did one run with shared control and one with full teleoperation, @RUNS@ runs in total. A run succeeds when the peg is 30 mm inside the socket, and it stops after 120 s of simulated time. Everyone had the same start case: left hand tilted @TL@°, right hand @TR@°, socket turned @AS@° and peg @AP@° in the fingers. Shared came first for @FIRSTS@ participants and full for @FIRSTF@.

\head{2. Success}
\begin{tabular}{@{}lcc@{}}
\toprule
 & Shared & Full teleoperation \\
\midrule
Finished within 120 s & @OKS@ of @N@ (@PCTS@\%) & @OKF@ of @N@ (@PCTF@\%) \\
Reached the time limit & @LOSTS@ & @LOSTF@ \\
Lost a grasp & 0 & 0 \\
\bottomrule
\end{tabular}

\begin{itemize}
\item @ONLYS@ participants finished only with shared, @BOTH@ finished with both, @NONE@ finished with neither, and none finished only with full. The difference is significant (exact McNemar test, p = @PSUCC@), but see the first note in Section~5.
\item Time to finish with shared (@OKS@ runs): median @TMED@ s, mean @TMEAN@ s (SD @TSD@), from @TMIN@ to @TMAX@ s.
\item Only @OKF@ full runs finished, so we don't compare average finishing times. Both of those participants were faster with shared (@BTIMES@).
\item In @NOTOUCHF@ of the @N@ full runs the peg never touched the socket. In shared it did in all @TOUCHS@.
\end{itemize}

\begin{center}
\includegraphics[width=0.93\textwidth]{times.pdf}

Figure 1. When each run ended, for every participant.
\end{center}

\clearpage
\head{3. Measures}
{\centering\small
\begin{tabular}{@{}l ccc ccc c@{}}
\toprule
 & \multicolumn{3}{c}{Shared} & \multicolumn{3}{c}{Full teleoperation} & \\
 & median & mean (SD) & range & median & mean (SD) & range & p \\
\midrule
\multicolumn{8}{@{}l}{\textit{All participants (@N@ and @N@ runs)}} \\
@EVERYONE@
\midrule
\multicolumn{8}{@{}l}{\textit{Only runs where the peg touched the socket (@TOUCHS@ shared, @TOUCHF@ full)}} \\
@CONTACT@
\bottomrule
\end{tabular}\par}

\begin{itemize}
\item p: Wilcoxon signed-rank test on the pairs, not corrected for doing several tests. We did not test the rows marked ``--''.
\item Run length counts 120 s for runs that reached the limit. Operator input: 1 s means one stick held fully, or one up/down button, for one second. Time without input leaves out the robot's own alignment move. The peg path in shared includes that move.
\item Most runs in full are longer because they reached the limit, which also makes the peg path longer.
\item One shared run (@BIG@) had a peak force of @BIGN@ N. The highest in the other shared runs was @RESTN@ N.
\item Average time in each step of shared: @ST0@ s before the alignment button, @ST1@ s robot alignment, @ST2@ s lining up, @ST3@ s with the insertion aid on. @NOAID@ did not use the insertion aid.
\item There were no collisions between the arms or with the table.
\end{itemize}

\head{4. Each participant}
{\centering\small
\begin{tabular}{@{}ll cc cc cc@{}}
\toprule
 & & \multicolumn{2}{c}{Time to finish (s)} & \multicolumn{2}{c}{Peak contact force (N)} & \multicolumn{2}{c}{Peg path (mm)} \\
 & First & shared & full & shared & full & shared & full \\
\midrule
@PEOPLE@
\bottomrule
\end{tabular}\par}

\head{5. What to keep in mind}
\begin{itemize}
\item \textbf{The simulation ran slower in shared.} It took @SLOWS@ times real time in shared and @SLOWF@ times in full (medians; @SLOWP@'s shared run was the slowest, at @SLOWPV@). So the 120 s limit was about @LIMS@ s on the clock in shared and @LIMF@ s in full, and participants had more time to think in shared. As a strict check, we gave each person no more clock time in shared than they had in full. (It is strict because the robot also moves slower on the clock in shared.) Then @BUDGET@ of @N@ finish with shared against @OKF@ with full (p = @PBUDGET@): the same direction, but no longer significant at 0.05.
\item There was one start case and one run per mode, so the results say little about other start positions or about learning.
\item One more run (P02, full) was closed after 4 s and repeated. It is not counted.
\end{itemize}
\end{document}
"""
V["LOSTS"], V["LOSTF"] = N - V["OKS"], N - V["OKF"]
tex = re.sub(r"@([A-Z0-9]+)@", lambda m: str(V[m.group(1)]), TEX)
with open(os.path.join(BUILD, "report.tex"), "w", encoding="utf-8") as fh:
    fh.write(tex)
r = subprocess.run(["xelatex", "-interaction=nonstopmode", "-halt-on-error", "report.tex"], cwd=BUILD, capture_output=True, text=True, errors="replace")
if r.returncode:
    sys.exit(r.stdout[-2500:])
print([l for l in r.stdout.splitlines() if "Overfull" in l or "Output written" in l])
with open(os.path.join(BUILD, "report.pdf"), "rb") as a, open(os.path.join(OUT, NAME_PDF), "wb") as b:
    b.write(a.read())
print("saved", NAME_XLSX, "and", NAME_PDF, "to", OUT)
