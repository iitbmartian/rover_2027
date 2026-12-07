"""Write a small tree of files for a rule test."""

from textwrap import dedent


def write(root, files):
    for name, text in files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(dedent(text), encoding="utf-8")
    return root


def package(name, *deps):
    lines = "".join(f"<depend>{d}</depend>" for d in deps)
    return f"<package><name>{name}</name>{lines}</package>"
