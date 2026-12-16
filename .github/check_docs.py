"""Checks the Markdown pages against the repository: links, headings, file names, parameters and stream columns.

    python .github/check_docs.py
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
problems = []


def slug(heading):
    """The anchor GitHub makes for a heading."""
    text = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", heading).replace("`", "").replace("*", "").strip().lower()
    return "".join(c for c in text if c.isalnum() or c in " -_").replace(" ", "-")


def without_code(text):
    return re.sub(r"```.*?```", "", text, flags=re.S)


def anchors(page):
    return {slug(h) for h in re.findall(r"^#{1,6}\s+(.*?)\s*$", without_code(page.read_text(encoding="utf-8")), re.M)}


def check_page(page):
    name, text = page.relative_to(ROOT).as_posix(), without_code(page.read_text(encoding="utf-8"))
    for url in re.findall(r"\]\(([^)\s]+)\)", text):
        if re.match(r"[a-z]+:", url):
            continue
        path, _, anchor = url.partition("#")
        target = (page.parent / path).resolve() if path else page
        if not target.exists():
            problems.append(f"{name}: {url} doesn't exist")
        elif anchor and target.suffix == ".md" and anchor not in anchors(target):
            problems.append(f"{name}: {url} has no such heading")
    # `path/to/file` in backticks: from the top, from rust/ or cpp/, or from a source folder in them
    starts = [page.parent, ROOT] + [ROOT / s for s in ("rust", "cpp", "rust/autopilot/src", "rust/firmware/src",
                                                       "rust/firmware/src/flight", "cpp/src")]
    for path in re.findall(r"`([\w.-]+(?:/[\w.-]+)+/?)`", text):
        generated = re.search(r"ina219|battery|bench_results|^\.venv|^agent/", path)
        if not generated and not any((s / path).exists() for s in starts):
            problems.append(f"{name}: `{path}` doesn't exist")


def check_parameters():
    """Every parameter in the code is in docs/PARAMETERS.md, with the same range."""
    page = (ROOT / "docs/PARAMETERS.md").read_text(encoding="utf-8")
    sources = [p for p in (ROOT / "rust").glob("*/src/**/*.rs") if "bench" not in p.parts and p.name != "tests.rs"]
    code = "\n".join(p.read_text(encoding="utf-8") for p in sources)
    found = re.findall(r': (?:Int|Float) "([a-z0-9_.]+)" \[([-\d.]+), ([-\d.]+)\]', code)
    if len(found) < 40:
        problems.append(f"only found {len(found)} parameters in the Rust code")
    for name, low, high in found:
        row = next((r for r in page.splitlines() if r.startswith("|") and f"`{name}`" in r.split("|")[1]), None)
        if row is None:
            problems.append(f"docs/PARAMETERS.md: {name} is missing")
            continue
        shown = [float(x) for x in re.findall(r"-?\d[\d.]*", row.split("|")[3])]
        if "±" not in row.split("|")[3] and (shown[0], shown[-1]) != (float(low), float(high)):
            problems.append(f"docs/PARAMETERS.md: {name} goes from {low} to {high}")


def check_streams():
    """The columns in docs/LOG_FORMAT.md are the ones the Rust firmware writes."""
    page = (ROOT / "docs/LOG_FORMAT.md").read_text(encoding="utf-8")
    code = "\n".join(p.read_text(encoding="utf-8") for p in (ROOT / "rust").glob("*/src/**/*.rs"))
    streams = re.findall(r'STREAM: &(?:\'static )?str = "(\w+)";\s*(?:pub )?const \w*FIELDS: &(?:\'static )?str =\s*"([^"]*)"', code)
    for stream, columns in streams:
        if stream == "rc":  # written as "ch1 to ch8"
            continue
        shown = re.escape(columns.replace(",", ", "))
        if not re.search(rf"^\| `{stream}`.*\| `{shown}` \|$", page, re.M):
            problems.append(f"docs/LOG_FORMAT.md: {stream} has the columns {columns}")


pages = subprocess.run(["git", "ls-files", "-co", "--exclude-standard", "*.md"], cwd=ROOT, capture_output=True,
                       text=True, check=True).stdout.split()
pages = [ROOT / p for p in pages if (ROOT / p).exists()]
for p in pages:
    check_page(p)
check_parameters()
check_streams()
print("\n".join(problems) or f"{len(pages)} pages, no problems")
sys.exit(bool(problems))
