"""Compare Page 1 output with hand-checked expected values."""

import re


def _norm(value):
    text = str(value).lower().replace(",", ".")
    text = re.sub(r"^nr\.?\s*", "", text.strip())
    return re.sub(r"[^0-9a-z.]", "", text).rstrip(".")


def _number(value):
    try:
        return float(str(value).replace(",", ".").replace("m", "").strip())
    except ValueError:
        return None


def match(field, got, want):
    """True if the extracted value `got` equals `want` (or any of its options) for `field`."""
    options = want if isinstance(want, list) else [want]
    if got is None:
        return False
    for option in options:
        if field == "leiterlaenge_m" and _number(got) is not None and _number(got) == _number(option):
            return True
        if _norm(got) == _norm(option):
            return True
    return False


def score(page1, expected):
    """{field: (got, want, ok)} for the fields listed in `expected`."""
    return {
        field: (page1.get(field), want, match(field, page1.get(field), want))
        for field, want in expected.items()
    }
