"""Static integrity checks for the GitHub Pages project site."""

from __future__ import annotations

import json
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


def test_ask_the_paper_files_and_vendor_manifest() -> None:
    html = INDEX_HTML.read_text(encoding="utf-8")
    for required in (
        'href="#ask"',
        'id="ask"',
        'id="ask-form"',
        'id="ask-input"',
        'id="ask-status"',
        'id="ask-results"',
        'src="ask.js"',
    ):
        assert required in html, f"Missing {required} in site/index.html"

    ask_js = (SITE_DIR / "ask.js").read_text(encoding="utf-8")
    assert "\u2014" not in ask_js, "Em dash found in site/ask.js"
    assert not re.search(r"https?://", ask_js), "CDN or external URL found in site/ask.js"
    assert "pdfjs/web/viewer.html?file=../../docs/" in ask_js

    index_path = SITE_DIR / "search-index.json"
    assert index_path.is_file(), "site/search-index.json is missing"
    index = json.loads(index_path.read_text(encoding="utf-8"))
    assert len(index["passages"]) > 0

    manifest_path = REPO_ROOT / "scripts" / "vendor.json"
    assert manifest_path.is_file(), "scripts/vendor.json is missing"
    assert (REPO_ROOT / "scripts" / "fetch_vendor.py").is_file()
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    packages = {entry["package"] for entry in manifest["files"]}
    assert packages == {"@huggingface/transformers", "onnxruntime-web"}
    for entry in manifest["files"]:
        assert re.fullmatch(r"[0-9a-f]{64}", entry["sha256"]), f"Bad SHA-256 in {entry['path']}"
