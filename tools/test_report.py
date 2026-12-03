#!/usr/bin/env python3
"""Static HTML test & tuning report generator (CLAUDE.md §5).

    pytest --junitxml=reports/junit.xml
    python3 tools/traceability.py --junit reports/junit.xml
    python3 tools/plot_tuning.py
    python3 tools/test_report.py   # -> reports/index.html
"""
from __future__ import annotations

import html
import json
import os
import subprocess
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REP = f"{ROOT}/reports"
FIG = f"{ROOT}/docs/figures"
e = html.escape


def tests():
    p = f"{REP}/junit.xml"
    if not os.path.exists(p):
        return []
    out = []
    for tc in ET.parse(p).getroot().iter("testcase"):
        props = [pr.get("value") for pr in tc.iter("property") if pr.get("name") == "req"]
        doc = next((pr.get("value") for pr in tc.iter("property") if pr.get("name") == "doc"), "")
        bad = tc.find("failure") if tc.find("failure") is not None else tc.find("error")
        skip = tc.find("skipped")
        st = "failed" if bad is not None else "skipped" if skip is not None else "passed"
        msg = (bad.get("message", "") + "\n" + (bad.text or "")) if bad is not None else (skip.get("message", "") if skip is not None else "")
        out.append({
            "mod": tc.get("classname", "").split(".")[-1],
            "name": tc.get("name"),
            "req": ",".join(props),
            "doc": doc,
            "st": st,
            "t": float(tc.get("time", 0)),
            "msg": msg.strip()[-3000:],
        })
    return out


def svg(name: str) -> str:
    p = f"{FIG}/{name}"
    if not os.path.exists(p):
        return ""
    s = open(p, encoding="utf-8").read()
    idx = s.find("<svg")
    return s[idx:] if idx != -1 else ""


def git(*a: str) -> str:
    try:
        return subprocess.check_output(["git", *a], cwd=ROOT, text=True).strip()
    except Exception:
        return "?"


def main() -> None:
    os.makedirs(REP, exist_ok=True)
    T = tests()
    tr = json.load(open(f"{REP}/traceability.json", encoding="utf-8")) if os.path.exists(f"{REP}/traceability.json") else {"rows": [], "flags": []}
    n = {k: sum(t["st"] == k for t in T) for k in ("passed", "failed", "skipped")}
    sha, when = git("rev-parse", "--short", "HEAD"), git("log", "-1", "--format=%ci")
    hist_p = f"{REP}/history.json"
    hist = json.load(open(hist_p, encoding="utf-8")) if os.path.exists(hist_p) else []
    if not hist or hist[-1].get("sha") != sha:
        hist.append({"sha": sha, "when": when, **n})
    json.dump(hist[-50:], open(hist_p, "w", encoding="utf-8"), indent=1)

    rows = []
    for t in T:
        reqs = " ".join(f'<a href="#{r}">{r}</a>' for r in t["req"].split(",") if r)
        fail = f'<details><summary>details</summary><pre>{e(t["msg"])}</pre></details>' if t["msg"] else ""
        rows.append(
            f'<tr class="{t["st"]}"><td><b>{e(t["name"])}</b><br><small>{e(t["mod"])}</small></td>'
            f'<td>{e(t["doc"])}</td><td>{reqs}</td><td class="st">{t["st"]}{fail}</td><td>{t["t"]:.2f}s</td></tr>'
        )
    rq = []
    for r in tr["rows"]:
        res = r.get("result") or "no test"
        rq.append(
            f'<tr id="{r["id"]}" class="{res.replace(" ", "")}"><td><b>{r["id"]}</b><br><small>{r["priority"]}</small></td>'
            f'<td>{e(r["shall"])}</td><td>{", ".join(r.get("adrs", []))}</td>'
            f'<td><small>{"<br>".join(e(c) for c in r.get("code", []))}</small></td>'
            f'<td><small>{"<br>".join(e(c) for c in r.get("tests", []))}</small></td><td class="st">{e(res)}</td></tr>'
        )
    trend = "".join(
        f'<tr><td>{e(h["sha"])}</td><td>{e(h["when"])}</td><td>{h["passed"]}</td><td>{h["failed"]}</td><td>{h["skipped"]}</td></tr>'
        for h in reversed(hist[-15:])
    )
    flags = "".join(f"<li>{e(f)}</li>" for f in tr["flags"]) or "<li>none</li>"
    figs = "".join(
        f"<figure>{svg(f)}<figcaption>{c}</figcaption></figure>"
        for f, c in [
            ("tuning_deadman.svg", "Dead-man velocity watchdog & StopMove retries (REQ-010)"),
            ("tuning_joystick.svg", "Touch joystick dead-zone & expo response (REQ-010, REQ-014)"),
            ("tuning_hysteresis.svg", "Motor thermal & 18S BMS SoC hysteresis (REQ-011)"),
            ("tuning_bandwidth.svg", "12 Hz stream throttling vs 500 Hz DDS (REQ-001)"),
        ]
    )
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Unitree H2 Console — Test Report</title><style>
body{{background:#0b1120;color:#e2e8f0;font:14px/1.45 system-ui,sans-serif;margin:0 auto;max-width:1200px;padding:16px}}
.mut{{color:#94a3b8}} table{{border-collapse:collapse;width:100%;margin:8px 0 24px}}
td,th{{border-bottom:1px solid #1e293b;padding:7px 8px;text-align:left;vertical-align:top}}
.passed .st{{color:#4ade80;font-weight:700}} .failed{{background:#450a0a}} .failed .st{{color:#f87171;font-weight:700}}
.skipped .st{{color:#fbbf24}} .kpi{{display:flex;gap:12px;flex-wrap:wrap}}
.kpi div{{border:1px solid #334155;border-radius:8px;padding:8px 14px;background:#0f172a}} .kpi b{{font-size:22px;display:block}}
figure{{margin:0 0 16px;background:#fff;border-radius:8px;padding:8px}} figure svg{{max-width:100%;height:auto}}
figcaption{{color:#1e293b;font-size:12px}} .wrap{{overflow-x:auto}} a{{color:#38bdf8}}
</style></head><body>
<h1>Unitree H2 3D Status &amp; Command Console — Test Report</h1>
<p class="mut">Commit {e(sha)} · {e(when)} · generated by tools/test_report.py</p>
<div class="kpi"><div><b style="color:#4ade80">{n["passed"]}</b>passed</div><div><b style="color:#f87171">{n["failed"]}</b>failed</div>
<div><b style="color:#fbbf24">{n["skipped"]}</b>skipped</div><div><b>{sum(1 for r in tr["rows"] if r.get("result") == "passed")}/{len(tr["rows"])}</b>requirements passing</div></div>
<h2>Traceability Flags</h2><ul>{flags}</ul>
<h2>Tests</h2><div class="wrap"><table><tr><th>Test</th><th>What it checks</th><th>Requirements</th><th>Result</th><th>Time</th></tr>{"".join(rows)}</table></div>
<h2>Requirements Matrix</h2><div class="wrap"><table><tr><th>REQ</th><th>Shall</th><th>ADRs</th><th>Code</th><th>Tests</th><th>Result</th></tr>{"".join(rq)}</table></div>
<h2>Tuning &amp; Performance</h2>{figs}
<h2>Trend</h2><table><tr><th>Commit</th><th>Date</th><th>Passed</th><th>Failed</th><th>Skipped</th></tr>{trend}</table>
</body></html>"""
    open(f"{REP}/index.html", "w", encoding="utf-8").write(page)
    print("report ->", f"{REP}/index.html", n)


if __name__ == "__main__":
    main()
