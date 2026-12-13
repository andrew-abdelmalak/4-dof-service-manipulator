"""Static integrity checks for the GitHub Pages project site."""

from __future__ import annotations

import re
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import parse_qs, urlparse

REPO_ROOT = Path(__file__).resolve().parents[1]
SITE_DIR = REPO_ROOT / "site"
INDEX_HTML = SITE_DIR / "index.html"

ALLOWED_EXTERNAL_URLS = {
    "https://github.com/andrew-abdelmalak",
    "https://github.com/andrew-abdelmalak/4-dof-service-manipulator",
}
ALLOWED_EXTERNAL_PREFIX = "https://github.com/andrew-abdelmalak/4-dof-service-manipulator/"

COURSE_LABEL_PATTERNS = [
    re.compile(r"\bMilestone\b", re.IGNORECASE),
    re.compile(r"\bMS\d+\b"),
    re.compile(r"\b(?:MCTR|ELCT|CSEN|EDPT)\b"),
    re.compile(r"\bGroup\s+\d+\b", re.IGNORECASE),
    re.compile(r"\bTeam\s+\d+\b", re.IGNORECASE),
]


class _AssetAndLinkParser(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.refs: list[tuple[str, str]] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        for name, value in attrs:
            if name in {"href", "src"} and value:
                self.refs.append((name, value.strip()))


def _parse_refs() -> list[tuple[str, str]]:
    parser = _AssetAndLinkParser()
    parser.feed(INDEX_HTML.read_text(encoding="utf-8"))
    return parser.refs


def test_local_assets_and_pdf_viewer_targets_exist() -> None:
    html = INDEX_HTML.read_text(encoding="utf-8")
    for attr, ref in _parse_refs():
        if ref.startswith(("#", "http://", "https://", "mailto:", "data:")):
            continue
        parsed = urlparse(ref)
        if parsed.path == "pdfjs/web/viewer.html":
            file_vals = parse_qs(parsed.query).get("file", [])
            assert len(file_vals) == 1, f"Missing ?file= in PDF.js link: {ref}"
            pdf_rel = file_vals[0]
            assert pdf_rel.startswith("../../docs/"), f"Unexpected PDF.js target: {ref}"
            pdf_path = (REPO_ROOT / pdf_rel.removeprefix("../../")).resolve()
            assert pdf_path.is_file(), f"PDF referenced by {attr}={ref!r} does not exist"
        else:
            target = (SITE_DIR / parsed.path).resolve()
            assert target.is_file(), f"Local {attr}={ref!r} does not exist at {target}"

    for css_url in re.findall(r"url\(([^)]+)\)", html):
        clean = css_url.strip().strip("\"'")
        assert not clean.startswith(("http://", "https://")), f"External CSS url: {clean}"
        target = (SITE_DIR / clean).resolve()
        assert target.is_file(), f"Local CSS url({clean}) does not exist at {target}"


def test_no_unapproved_external_links_or_github_blob_pdfs() -> None:
    for attr, ref in _parse_refs():
        if not ref.startswith(("http://", "https://")):
            continue
        assert attr == "href", f"External {attr} is not allowed: {ref}"
        assert ref in ALLOWED_EXTERNAL_URLS or ref.startswith(ALLOWED_EXTERNAL_PREFIX), (
            f"Unapproved external URL in site/index.html: {ref}"
        )
        assert not (ref.endswith(".pdf") and "/blob/" in ref), (
            f"PDF must use local PDF.js viewer instead of GitHub blob link: {ref}"
        )


def test_no_em_dash_or_course_labels_in_site_html() -> None:
    html = INDEX_HTML.read_text(encoding="utf-8")
    assert "\u2014" not in html, "Em dash found in site/index.html"
    for pattern in COURSE_LABEL_PATTERNS:
        matches = pattern.findall(html)
        assert not matches, f"Forbidden course label {pattern.pattern!r} found: {matches}"
