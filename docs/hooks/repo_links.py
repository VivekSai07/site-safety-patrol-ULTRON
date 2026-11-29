"""MkDocs hook: point links that leave docs/ (source files, README, ros2_ws) at GitHub.

The docs are written to be read on GitHub, where `../src/ultron/memory.py` resolves. On the
Pages site those paths do not exist, so this rewrites them to the repository's blob URL.
"""

import posixpath
import re

REPO = "https://github.com/VivekSai07/site-safety-patrol-ULTRON/blob/main/"
LINK = re.compile(r"\]\((\.\./[^)\s#]+)(#[^)\s]*)?\)")


def on_page_markdown(markdown, page, **_):
    page_dir = posixpath.dirname(page.file.src_uri)

    def rewrite(match):
        target = posixpath.normpath(posixpath.join("docs", page_dir, match.group(1)))
        if target.startswith("docs/"):
            return match.group(0)  # still inside docs/: MkDocs resolves it
        return f"]({REPO}{target}{match.group(2) or ''})"

    return LINK.sub(rewrite, markdown)
