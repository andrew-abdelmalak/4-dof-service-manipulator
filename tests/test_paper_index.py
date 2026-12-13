"""The paper's search passages come from its LaTeX source; the committed index must match."""

import json
from pathlib import Path

import paper_latex

REPO = Path(__file__).resolve().parents[1]


def test_paper_passages_match_the_latex():
    """A stale index fails: rebuild it with scripts/build_search_index.py after editing the TeX."""
    index = json.loads((REPO / "site" / "search-index.json").read_text(encoding="utf-8"))
    stored = [
        (p["section"], p["text"])
        for p in index["passages"]
        if p["doc"] == "4DOF_Service_Manipulator.pdf"
    ]
    assert stored == [(p["section"], p["text"]) for p in paper_latex.passages()]


def test_every_section_is_labelled_like_the_pdf():
    sections = {p["section"] for p in paper_latex.passages()}
    assert {
        "Abstract",
        "I. Introduction",
        "II-A. Mechanical Architecture",
        "III-C. Inverse Position Kinematics",
        "V-C. Inverse Kinematics Roundtrip Validation",
        "VII. Application: Tea Preparation",
        "IX. Conclusion",
    } <= sections


def test_index_excludes_authors_references_and_em_dashes():
    raw = (REPO / "site" / "search-index.json").read_text(encoding="utf-8")
    assert "\u2014" not in raw, "Em dash found in site/search-index.json"
    index = json.loads(raw)
    combined = " ".join(p["text"] for p in index["passages"])
    for forbidden in ("Andrew Abdelmalak", "Daniel Boules", "Dept. of Mechatronics", "References"):
        assert forbidden not in combined, f"Unexpected front/back matter in index: {forbidden}"
    assert all(1 <= p["page"] <= 6 for p in index["passages"])
