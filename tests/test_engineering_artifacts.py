"""Verification tests for requirements, ADRs, reliability plan, and CI artifacts (CLAUDE.md §3-6)."""
from __future__ import annotations

import glob
import os
import yaml
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.mark.req("REQ-016")
def test_requirements_adrs_reliability_and_ci_present():
    """All required CLAUDE.md engineering artifacts exist and follow valid schema."""
    req_doc = yaml.safe_load(open(os.path.join(ROOT, "docs", "requirements", "requirements.yaml"), encoding="utf-8"))
    reqs = req_doc["requirements"]
    assert len(reqs) >= 16
    for r in reqs:
        assert r["id"].startswith("REQ-")
        assert r["verification"] in ("Test", "Analysis", "Inspection", "Demonstration")
        assert r["priority"] in ("must", "should", "could")

    adrs = glob.glob(os.path.join(ROOT, "docs", "decisions", "ADR-*.md"))
    assert len(adrs) >= 5
    for idx in range(1, 6):
        assert os.path.isfile(os.path.join(ROOT, "docs", "figures", f"adr-{idx:03d}-matrix.svg"))
        assert os.path.isfile(os.path.join(ROOT, "docs", "figures", f"adr-{idx:03d}-matrix.png"))

    assert os.path.isfile(os.path.join(ROOT, "docs", "RELIABILITY.md"))
    assert os.path.isfile(os.path.join(ROOT, ".github", "workflows", "ci.yml"))
