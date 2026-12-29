"""Check the handover snapshot without changing source files."""
from pathlib import Path
from hashlib import sha256
import json
import re
import sys
from urllib.parse import unquote, urlsplit

DOCS = Path(__file__).resolve().parent
ROOT = DOCS.parent


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def links(path):
    data = path.read_text(encoding="utf-8")
    if path.suffix == ".md":
        yield from re.findall(r"\]\(([^)\n]+)\)", data)
    else:
        yield from re.findall(r'(?:href|src)="(?!data:)([^"]+)"', data)


def has_anchor(path, name):
    data = path.read_text(encoding="utf-8")
    if path.suffix == ".md":
        return any(s.strip().lower().replace(" ", "-") == name.lower()
                   for s in re.findall(r"^#+ +(.+)$", data, re.M))
    return bool(re.search(r"""(?:id|name)=["']""" + re.escape(name) + r"""["']""", data))


def main():
    errors = []
    manifest = json.loads((DOCS / "manifest.json").read_text(encoding="utf-8"))
    for row in manifest:
        for key, label in (("source", "來源"), ("copy", "副本")):
            path = ROOT / row[key]
            if not path.is_file() or digest(path) != row[key + "_sha256"]:
                errors.append(f"{label}已變更或缺失 {row[key]}")
    count = 0
    pages = [ROOT / "README.md", *DOCS.rglob("*.md"), *DOCS.rglob("*.html")]
    for page in pages:
        for target in links(page):
            url = urlsplit(target)
            if url.scheme or url.netloc:
                continue
            dest = (page.parent / unquote(url.path)).resolve() if url.path else page
            count += 1
            if not dest.is_file() or (url.fragment and not has_anchor(dest, unquote(url.fragment))):
                errors.append(f"{page.relative_to(ROOT)} -> {target}")
    print(f"{len(manifest)} 組檔案、{len(pages)} 頁、{count} 個本機連結、{len(errors)} 個差異")
    for error in errors:
        print(error)
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
