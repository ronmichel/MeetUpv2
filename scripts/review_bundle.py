import json
import os
import subprocess
from pathlib import Path

TEXT_EXTS = {".py", ".json", ".yaml", ".yml"}
HEADER_RESERVE = 4096
max_bytes = int(os.environ.get("MAX_BLOCK_KB", "350")) * 1024

root = Path(".")
manifest = json.loads(
    (root / "custom_components/meetup/manifest.json").read_text(encoding="utf-8")
)
version = manifest.get("version", "unknown")
release_tag = os.environ["RELEASE_TAG"]
commit_sha = subprocess.check_output(
    ["git", "rev-parse", "HEAD"], text=True
).strip()

files = [
    p
    for p in sorted((root / "custom_components/meetup").rglob("*"))
    if p.is_file()
    and p.suffix in TEXT_EXTS
    and "__pycache__" not in p.parts
]

for extra in (Path("hacs.json"), Path(f"release_notes/RELEASE_NOTES_{version}.md")):
    if extra.is_file():
        files.append(extra)

entries = []
for p in files:
    text = p.read_text(encoding="utf-8")
    rel = p.as_posix()
    line_count = len(text.splitlines())
    raw_bytes = len(text.encode("utf-8"))
    chunk = f"\n===== FILE: {rel} =====\n{text.rstrip()}\n"
    entries.append((rel, line_count, raw_bytes, chunk, len(chunk.encode("utf-8"))))

parts = []
current = []
current_bytes = 0
for entry in entries:
    if current and current_bytes + entry[4] + HEADER_RESERVE > max_bytes:
        parts.append(current)
        current = []
        current_bytes = 0
    current.append(entry)
    current_bytes += entry[4]
if current:
    parts.append(current)

out_dir = Path("dist")
out_dir.mkdir(parents=True, exist_ok=True)
summary_rows = []

for idx, part in enumerate(parts, 1):
    toc = [f"- {rel} ({lines} lines, {size} bytes)" for rel, lines, size, _, _ in part]
    part_lines = sum(lines for _, lines, _, _, _ in part)
    header = "\n".join([
        "# MeetUp Integration Bundle",
        f"# Version: {version}",
        f"# Release: {release_tag}",
        f"# Commit: {commit_sha}",
        f"# Part: {idx}/{len(parts)} | Files: {len(part)} | Lines: {part_lines}",
        "",
        "## Table of Contents (this part)",
        *toc,
        "",
    ])
    body = header + "".join(chunk for _, _, _, chunk, _ in part)
    out_name = (
        f"meetup-{version}.txt"
        if len(parts) == 1
        else f"meetup-{version}-part{idx}.txt"
    )
    out_path = out_dir / out_name
    out_path.write_text(body, encoding="utf-8")
    size_kib = out_path.stat().st_size / 1024
    summary_rows.append(
        f"- `{out_name}`: {len(part)} Dateien, {part_lines} Zeilen, {size_kib:.1f} KiB"
    )

with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as fh:
    fh.write(f"### Release Bundle `{release_tag}` (`{commit_sha[:7]}`)\n")
    fh.write("\n".join(summary_rows) + "\n")
