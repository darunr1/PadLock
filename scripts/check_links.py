"""Check repository links in Markdown and catch old checkout URLs without HTTP."""

import re
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
WORKFLOWS = ROOT / ".github/workflows"
OLD_REPO = re.compile(
    r"(?:github\.com[/:]|raw\.githubusercontent\.com/)darunr1/PadLock\b", re.I
)
LINK = re.compile(r"(?:\]\(\s*|^\s*\[[^]]+\]:\s*)<?([^\s)>]+)")


def headings(path):
    """GitHub anchors for the simple ATX headings used in these guides."""
    for line in path.read_text(encoding="utf-8").splitlines():
        if match := re.match(r"^#{1,6} +(.*)", line):
            title = re.sub(r"[^\w -]", "", match[1].strip().lower())
            yield title.replace(" ", "-")


def check_link(source, href):
    url = urlsplit(href)
    if url.netloc == "github.com" and url.path.startswith(
        "/darunr1/AeroDock/actions/workflows/"
    ):
        if not (WORKFLOWS / url.path.split("/")[-1]).is_file():
            return "unknown workflow"
        return None
    if url.scheme or url.netloc:
        return None  # Run records, artifacts and upstream services can expire or be offline.

    path = unquote(url.path)
    base = ROOT if path.startswith("/") else source.parent
    target = (base / path.lstrip("/")).resolve() if path else source
    if not target.is_relative_to(ROOT) or not target.exists():
        return "missing repository target"
    if (
        target.suffix == ".md"
        and url.fragment
        and unquote(url.fragment) not in headings(target)
    ):
        return "missing heading"


def main():
    sources = [
        ROOT / "README.md",
        *(ROOT / "docs").rglob("*.md"),
        *(ROOT / "results/phase2").rglob("README.md"),
        *WORKFLOWS.glob("*.y*ml"),
    ]
    errors = []
    for source in sorted(sources):
        fenced = False
        for number, line in enumerate(
            source.read_text(encoding="utf-8").splitlines(), 1
        ):
            location = f"{source.relative_to(ROOT)}:{number}"
            if OLD_REPO.search(line):
                errors.append(f"{location}: use the AeroDock repository URL")
            if line.lstrip().startswith(("```", "~~~")):
                fenced = not fenced
            if fenced or source.suffix != ".md":
                continue
            for href in LINK.findall(line):
                if error := check_link(source, href):
                    errors.append(f"{location}: {error}: {href}")
    if errors:
        raise SystemExit("\n".join(errors))
    print(f"Offline link check passed for {len(sources)} files.")


if __name__ == "__main__":
    main()
