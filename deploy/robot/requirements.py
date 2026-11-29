"""Print the requirements of the named pyproject.toml extras, one per line.

    python3 requirements.py pyproject.toml protocol dashboard bags detector
    python3 requirements.py --installed torch numpy ...    name==version of those that are installed

Used by Dockerfile.app so the image installs what pyproject.toml lists, without copying the
source into a build layer. Python 3.10 has no tomllib; pip ships a TOML reader.
"""
import sys

try:
    import tomllib as toml
except ModuleNotFoundError:
    try:
        import tomli as toml
    except ModuleNotFoundError:
        from pip._vendor import tomli as toml


def requirements(path, extras):
    with open(path, encoding="utf-8") as handle:  # loads(str) works in every tomli version; load() does not
        optional = toml.loads(handle.read())["project"]["optional-dependencies"]
    missing = [name for name in extras if name not in optional]
    if missing:
        raise SystemExit(f"pyproject.toml has no extra named: {', '.join(missing)}")
    seen = []
    for name in extras:
        for requirement in optional[name]:
            if requirement not in seen:
                seen.append(requirement)
    return seen


def installed(names):
    """`name==version` for each named distribution that is installed: a pip constraints file."""
    from importlib.metadata import PackageNotFoundError, version
    lines = []
    for name in names:
        try:
            lines.append(f"{name}=={version(name)}")
        except PackageNotFoundError:
            pass
    return lines


if __name__ == "__main__":
    if sys.argv[1] == "--installed":
        print("\n".join(installed(sys.argv[2:])))
    else:
        print("\n".join(requirements(sys.argv[1], sys.argv[2:])))
