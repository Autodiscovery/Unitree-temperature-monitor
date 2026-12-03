#!/usr/bin/env python3
"""Weighted decision matrices for the ADRs in docs/decisions/.

Scores (1 = poor, 5 = good) and weights are the engineering team's qualitative
assessment of the trade-offs documented in each ADR. They are not measurements.

Run from anywhere:
    python3 docs/figures/adr_matrices.py

For every ADR it:
  * renders docs/figures/adr-NNN-matrix.svg and .png, and
  * updates the Markdown table between <!-- matrix:start --> and <!-- matrix:end -->.
"""
from __future__ import annotations

import glob
import os
import re
import textwrap

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ADR_DIR = os.path.normpath(os.path.join(HERE, "..", "decisions"))

ADRS: dict[int, dict] = {
    1: dict(
        criteria=[
            ("Humanoid interlocks", 0.35),
            ("Offline PC2 deploy", 0.25),
            ("31-DoF thermal/API UX", 0.25),
            ("Maintenance effort", 0.15),
        ],
        options=[
            ("Custom offline H2 Web HMI", [5, 5, 5, 3], True),
            ("Lichtblick + custom plugins", [2, 3, 3, 3], False),
            ("Rerun + control sidecar", [2, 3, 4, 2], False),
        ],
    ),
    2: dict(
        criteria=[
            ("Sim + ROS2 + PC2 parity", 0.35),
            ("Zero rosbridge dep", 0.25),
            ("Safety code reuse", 0.25),
            ("Simplicity", 0.15),
        ],
        options=[
            ("Pluggable sim/ros2/sdk2", [5, 5, 5, 4], True),
            ("Pure ROS2 + rosbridge", [3, 1, 4, 3], False),
            ("SDK2-only (monolith)", [2, 5, 3, 4], False),
            ("rmw_zenoh + bridge", [4, 2, 4, 2], False),
        ],
    ),
    3: dict(
        criteria=[
            ("Bipedal fall safety", 0.40),
            ("Race/stale protection", 0.25),
            ("Operator clarity", 0.20),
            ("Bypass resistance", 0.15),
        ],
        options=[
            ("Damping E-Stop + server interlocks", [5, 5, 5, 5], True),
            ("Zero-Torque (FSM 0) E-Stop", [1, 3, 3, 3], False),
            ("Unguarded direct RPC buttons", [1, 1, 3, 1], False),
            ("Client JS guards only", [3, 2, 4, 1], False),
        ],
    ),
    4: dict(
        criteria=[
            ("Confirmed feedback", 0.35),
            ("Full H2 coverage", 0.30),
            ("Firmware adaptability", 0.20),
            ("Simplicity", 0.15),
        ],
        options=[
            ("Dual RPC + 7008/7107 + RC fallback", [5, 5, 5, 3], True),
            ("Virtual RC (wirelesscontroller) only", [1, 2, 2, 5], False),
            ("Static unitree_api IDs only", [5, 3, 2, 4], False),
        ],
    ),
    5: dict(
        criteria=[
            ("Plain HTTP offline UX", 0.35),
            ("Zero idle overhead", 0.30),
            ("PC2 setup simplicity", 0.20),
            ("WAN bandwidth eff.", 0.15),
        ],
        options=[
            ("On-demand VideoClient MJPEG", [5, 5, 5, 2], True),
            ("WebRTC H.264/H.265", [2, 4, 2, 5], False),
            ("Continuous JPEG polling", [5, 1, 5, 1], False),
        ],
    ),
}

CHOSEN = "#2f7ebc"
OTHER = "#9aa0a8"
CMAP = LinearSegmentedColormap.from_list("adr", ["#f3d9b1", "#dfe6ee", "#8fb9dc"])

plt.rcParams.update({
    "font.size": 9,
    "font.family": "DejaVu Sans",
    "svg.fonttype": "none",
    "svg.hashsalt": "adr",
})


def total(scores, criteria):
    return sum(s * w for s, (_, w) in zip(scores, criteria))


def render(n: int, d: dict) -> str:
    crit, opts = d["criteria"], d["options"]
    nc, no = len(crit), len(opts)
    fig, (ax, bx) = plt.subplots(
        1, 2, figsize=(1.05 * nc + 5.6, 0.45 * no + 1.4),
        gridspec_kw=dict(width_ratios=[nc, 2.5], wspace=0.06),
    )
    fig.patch.set_facecolor("white")

    grid = [o[1] for o in opts]
    ax.imshow(grid, cmap=CMAP, vmin=1, vmax=5, aspect="auto")
    for i, (_, sc, chosen) in enumerate(opts):
        for j, s in enumerate(sc):
            ax.text(
                j, i, str(s), ha="center", va="center", color="#1b1f24",
                fontsize=10, fontweight="bold" if chosen else "normal",
            )
    ax.set_xticks(range(nc))
    ax.set_xticklabels([textwrap.fill(f"{c} ({w:.2f})", 14) for c, w in crit], fontsize=9)
    ax.xaxis.tick_top()
    ax.set_yticks(range(no))
    ax.set_yticklabels([o[0] + ("  [chosen]" if o[2] else "") for o in opts], fontsize=9)
    for lbl, o in zip(ax.get_yticklabels(), opts):
        if o[2]:
            lbl.set_fontweight("bold")
            lbl.set_color(CHOSEN)
    ax.tick_params(length=0)
    for s in ax.spines.values():
        s.set_visible(False)

    totals = [total(o[1], crit) for o in opts]
    bx.barh(range(no), totals, color=[CHOSEN if o[2] else OTHER for o in opts], height=0.6)
    for i, t in enumerate(totals):
        bx.text(t + 0.06, i, f"{t:.2f}", va="center", fontsize=9, color="#1b1f24")
    bx.set_xlim(0, 5.6)
    bx.set_ylim(no - 0.5, -0.5)
    bx.set_yticks([])
    bx.set_xticks([1, 3, 5])
    bx.set_title("Weighted score (1-5)", fontsize=9, color="#1b1f24")
    for side in ("top", "right", "left"):
        bx.spines[side].set_visible(False)

    out = os.path.join(HERE, f"adr-{n:03d}-matrix.svg")
    fig.savefig(out, format="svg", bbox_inches="tight", metadata={"Date": None})
    fig.savefig(out[:-4] + ".png", format="png", dpi=130, bbox_inches="tight")
    plt.close(fig)
    return out


def table(d: dict) -> str:
    crit, opts = d["criteria"], d["options"]
    head = "| Option | " + " | ".join(f"{c} ({w:.2f})" for c, w in crit) + " | **Weighted** |"
    sep = "|---|" + "---:|" * (len(crit) + 1)
    rows = []
    for label, sc, chosen in opts:
        name = f"**{label}** ✅" if chosen else label
        t = f"{total(sc, crit):.2f}"
        rows.append(f"| {name} | " + " | ".join(map(str, sc)) + f" | {'**' + t + '**' if chosen else t} |")
    note = (
        "\n\nScores 1 (poor) to 5 (good) and weights are qualitative engineering assessments. "
        "Source: [adr_matrices.py](../figures/adr_matrices.py)."
    )
    return "\n".join([head, sep, *rows]) + note


def update_adr(n: int, d: dict) -> str | None:
    files = glob.glob(os.path.join(ADR_DIR, f"ADR-{n:03d}-*.md"))
    if not files:
        return None
    path = files[0]
    with open(path, encoding="utf-8") as f:
        text = f.read()
    new = re.sub(
        r"<!-- matrix:start -->.*?<!-- matrix:end -->",
        lambda _: f"<!-- matrix:start -->\n{table(d)}\n<!-- matrix:end -->",
        text,
        flags=re.S,
    )
    if new != text:
        with open(path, "w", encoding="utf-8") as f:
            f.write(new)
    return path


def main() -> None:
    for n, d in sorted(ADRS.items()):
        ws = sum(w for _, w in d["criteria"])
        assert abs(ws - 1.0) < 1e-9, f"ADR-{n:03d} weights sum to {ws}"
        assert all(len(o[1]) == len(d["criteria"]) for o in d["options"]), n
        assert all(1 <= s <= 5 for o in d["options"] for s in o[1]), n
        svg = render(n, d)
        adr = update_adr(n, d)
        print(f"ADR-{n:03d}: {os.path.relpath(svg)}" + (f"  table -> {os.path.relpath(adr)}" if adr else ""))


if __name__ == "__main__":
    main()
