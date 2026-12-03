#!/usr/bin/env python3
"""Build the Design Description Document (CLAUDE.md §6, REQ-016).

    python3 tools/build_ddd.py   # -> docs/design/Unitree_H2_Dashboard_DDD.docx
"""
from __future__ import annotations

import glob
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DES = os.path.join(ROOT, "docs", "design")
FIG = os.path.join(ROOT, "docs", "figures")
OUT = os.path.join(DES, "Unitree_H2_Dashboard_DDD.docx")
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
if os.path.join(ROOT, "tools") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "tools"))


def read(p: str) -> str:
    return open(p, encoding="utf-8").read().strip() + "\n"


def sh(*args: str) -> str:
    try:
        return subprocess.check_output(args, cwd=ROOT, text=True).strip()
    except Exception:
        return ""


def cell(s: str) -> str:
    return str(s).replace("|", "\\|").replace("\n", " ")


def requirements_section() -> str:
    import traceability
    rows, flags = traceability.build(os.path.join(ROOT, "reports", "junit.xml"))
    md = [
        "# 2. Requirements Summary and Traceability Matrix",
        "",
        "Source: `docs/requirements/requirements.yaml`. Status reflects the latest automated test run (`reports/junit.xml`).",
        "",
        "| REQ | Shall | Verif. | Status | ADRs | Tests | Result |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        md.append(
            f"| {r['id']} | {cell(r['shall'])} | {r['verification']} | {r['status']} | "
            f"{', '.join(r['adrs'])} | {len(r['tests'])} | {r['result']} |"
        )
    md += ["", "**Traceability flags:**", ""]
    md += [f"- {cell(f)}" for f in flags] or ["- none"]
    return "\n".join(md) + "\n"


def decisions_section(tmp: str) -> str:
    md = [
        "# 5. Design Decisions and Trade-offs",
        "",
        "Recorded as ADRs in `docs/decisions/` with weighted decision matrices in `docs/figures/`.",
        "",
    ]
    for f in sorted(glob.glob(os.path.join(ROOT, "docs", "decisions", "ADR-*.md"))):
        txt = open(f, encoding="utf-8").read()
        title = txt.splitlines()[0].lstrip("# ").strip()
        n = re.match(r"ADR-(\d+)", os.path.basename(f)).group(1)
        dec = re.search(r"^## Decision\s*\n(.*?)(?=^## |\Z)", txt, re.S | re.M)
        why = re.search(r"^## Consequences\s*\n(.*?)(?=^## |\Z)", txt, re.S | re.M)
        meta = re.search(r"^Status:.*$", txt, re.M)
        md += [f"## {title}", ""]
        if meta:
            md += [meta.group(0), ""]
        png = os.path.join(FIG, f"adr-{n}-matrix.png")
        if os.path.exists(png):
            shutil.copy(png, tmp)
            md += [f"![Decision matrix ADR-{n}](adr-{n}-matrix.png){{width=6in}}", ""]
        md += ["**Decision.** " + (dec.group(1).strip() if dec else "—"), ""]
        if why:
            md += ["**Consequences.**", "", why.group(1).strip(), ""]
    return "\n".join(md) + "\n"


def tests_section() -> str:
    p = os.path.join(ROOT, "reports", "junit.xml")
    md = ["# 6. Test and Verification Status", ""]
    if os.path.exists(p):
        n = {"passed": 0, "failed": 0, "skipped": 0}
        for tc in ET.parse(p).getroot().iter("testcase"):
            st = (
                "failed" if (tc.find("failure") is not None or tc.find("error") is not None)
                else "skipped" if tc.find("skipped") is not None
                else "passed"
            )
            n[st] += 1
        md += [
            f"Latest `pytest` run: **{n['passed']} passed, {n['failed']} failed, {n['skipped']} skipped**.",
            "",
        ]
    else:
        md += ["No `reports/junit.xml` found; run `pytest --junitxml=reports/junit.xml`.", ""]
    md += [
        "Verification layers: **Unit** (API catalog, safety interlocks, hysteresis, simulator), "
        "**Integration** (Flask HTTP API, offline mobile/touch UI check, ROS 2 active scanner), "
        "**Fuzzing** (malformed/NaN/oversized payloads), and **E2E Hardware Checklist** (`docs/RELIABILITY.md`).",
        "",
        "Static HTML report: `reports/index.html`.",
        "",
    ]
    return "\n".join(md) + "\n"


def tuning_section(tmp: str) -> str:
    p = os.path.join(FIG, "TUNING.md")
    if not os.path.exists(p):
        return "# 7. Tuning Results\n\nRun `python3 tools/plot_tuning.py`.\n"
    s = read(p).replace("# Tuning Values & Parameter Rationale", "# 7. Tuning Results and Parameter Rationale")
    for fname in re.findall(r"\(([\w]+)\.svg\)", s):
        png = os.path.join(FIG, f"{fname}.png")
        if os.path.exists(png):
            shutil.copy(png, tmp)
        s = s.replace(f"({fname}.svg)", f"({fname}.png){{width=6in}}")
    return s


def history_section() -> str:
    md = ["# 9. Revision History", "", "## Requirement Changes", ""]
    ch = read(os.path.join(ROOT, "docs", "requirements", "CHANGELOG.md")).splitlines()
    md += [l for l in ch if l.startswith("|")]
    md += ["", "## Recent Commits", "", "| Commit | Date | Author | Summary |", "|---|---|---|---|"]
    for line in sh("git", "log", "-15", "--format=%h\t%cs\t%an\t%s").splitlines():
        h, d, a, s = (line.split("\t") + ["", "", "", ""])[:4]
        md.append(f"| {h} | {d} | {cell(a)} | {cell(s)} |")
    return "\n".join(md) + "\n"


def main() -> None:
    if not shutil.which("pandoc"):
        sys.exit("pandoc not found")
    tmp = tempfile.mkdtemp(prefix="h2_ddd_")
    dot_src = os.path.join(DES, "architecture.dot")
    if shutil.which("dot") and os.path.exists(dot_src):
        subprocess.run(["dot", "-Tpng", "-Gdpi=150", dot_src, "-o", os.path.join(DES, "architecture.png")], check=True)
        subprocess.run(["dot", "-Tsvg", dot_src, "-o", os.path.join(DES, "architecture.svg")], check=True)
    if os.path.exists(os.path.join(DES, "architecture.png")):
        shutil.copy(os.path.join(DES, "architecture.png"), tmp)
    sha = sh("git", "rev-parse", "--short", "HEAD") or "?"
    parts = [
        "---\n"
        'title: "Unitree H2 3D Status & Command Console — Design Description Document"\n'
        f'subtitle: "Autodiscovery Ltd · Commit {sha} · Generated by tools/build_ddd.py"\n'
        "---\n",
        read(os.path.join(DES, "01_overview.md")),
        requirements_section(),
        read(os.path.join(DES, "03_architecture.md")).replace("(architecture.png)", "(architecture.png){width=6.4in}"),
        read(os.path.join(DES, "04_icd.md")),
        decisions_section(tmp),
        tests_section(),
        tuning_section(tmp),
        read(os.path.join(DES, "08_risks.md")),
        history_section(),
    ]
    md_path = os.path.join(tmp, "DDD.md")
    open(md_path, "w", encoding="utf-8").write("\n\n".join(parts))
    subprocess.run(
        ["pandoc", md_path, "-o", OUT, "--toc", "--toc-depth=2", f"--resource-path={tmp}", "-f", "markdown+pipe_tables+tex_math_dollars"],
        check=True,
        cwd=tmp,
    )
    shutil.rmtree(tmp, ignore_errors=True)
    print("DDD ->", os.path.relpath(OUT, ROOT))


if __name__ == "__main__":
    main()
