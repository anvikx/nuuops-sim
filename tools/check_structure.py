"""Structure rules that ruff, mypy and import-linter cannot check.

Rules (codes printed in the report):
  NS001  one top level class per module
  NS002  no nested classes (in a class or a function)
  NS003  function and method names shorter than the limit in pyproject.toml
  NS004  no static utility classes (every method static or class method)
  NS005  every package __init__.py defines __all__
  NS006  module name = snake case of its class name
         (NavigationController -> navigation_controller.py)

Usage: python tools/check_structure.py src/nuuops_sim
Exit code 1 when a rule fails, so pre-commit and CI stop.
"""

import ast
import re
import sys
import tomllib
from pathlib import Path
from typing import NamedTuple

PYPROJECT = Path("pyproject.toml")
DEFAULT_MAX_NAME = 29
STATIC_DECORATORS = frozenset({"staticmethod", "classmethod"})


class Violation(NamedTuple):
    path: Path
    line: int
    code: str
    message: str


def read_max_name() -> int:
    if not PYPROJECT.exists():
        return DEFAULT_MAX_NAME

    config = tomllib.loads(PYPROJECT.read_text())
    section = config.get("tool", {}).get("nuuops-structure", {})
    return int(section.get("max-function-name", DEFAULT_MAX_NAME))


def snake_case(name: str) -> str:
    # NavigationController -> navigation_controller, ARCLServer -> arcl_server
    first = re.sub(r"(.)([A-Z][a-z]+)", r"\1_\2", name)
    return re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", first).lower()


def decorator_names(node: ast.FunctionDef | ast.AsyncFunctionDef) -> set[str]:
    names = set()
    for decorator in node.decorator_list:
        if isinstance(decorator, ast.Name):
            names.add(decorator.id)
    return names


def check_classes(path: Path, tree: ast.Module) -> list[Violation]:
    found = []
    top_classes = [node for node in tree.body if isinstance(node, ast.ClassDef)]

    if len(top_classes) > 1:
        names = ", ".join(node.name for node in top_classes)
        found.append(Violation(path, top_classes[1].lineno, "NS001", f"several classes: {names}"))

    if len(top_classes) == 1 and path.name != "__init__.py":
        expected = snake_case(top_classes[0].name) + ".py"
        if path.name != expected:
            found.append(
                Violation(path, top_classes[0].lineno, "NS006", f"file must be named {expected}")
            )

    for cls in top_classes:
        methods = [n for n in cls.body if isinstance(n, ast.FunctionDef | ast.AsyncFunctionDef)]
        all_static = methods and all(decorator_names(m) & STATIC_DECORATORS for m in methods)
        if all_static:
            found.append(
                Violation(path, cls.lineno, "NS004", f"{cls.name} is a static utility class")
            )

    return found


def check_nesting_and_names(path: Path, tree: ast.Module, max_name: int) -> list[Violation]:
    found = []

    for parent in ast.walk(tree):
        if not isinstance(parent, ast.ClassDef | ast.FunctionDef | ast.AsyncFunctionDef):
            continue

        for child in ast.walk(parent):
            if child is not parent and isinstance(child, ast.ClassDef):
                found.append(Violation(path, child.lineno, "NS002", f"nested class {child.name}"))

    for node in ast.walk(tree):
        if not isinstance(node, ast.FunctionDef | ast.AsyncFunctionDef):
            continue

        is_dunder = node.name.startswith("__") and node.name.endswith("__")
        if not is_dunder and len(node.name) > max_name:
            found.append(
                Violation(path, node.lineno, "NS003", f"{node.name} is longer than {max_name}")
            )

    return found


def check_package_exports(path: Path, tree: ast.Module) -> list[Violation]:
    if path.name != "__init__.py":
        return []

    for node in tree.body:
        targets = node.targets if isinstance(node, ast.Assign) else []
        if isinstance(node, ast.AnnAssign):
            targets = [node.target]
        if any(isinstance(target, ast.Name) and target.id == "__all__" for target in targets):
            return []

    return [Violation(path, 1, "NS005", "package must define __all__")]


def check_file(path: Path, max_name: int) -> list[Violation]:
    tree = ast.parse(path.read_text(), filename=str(path))
    return [
        *check_classes(path, tree),
        *check_nesting_and_names(path, tree, max_name),
        *check_package_exports(path, tree),
    ]


def main(roots: list[str]) -> int:
    max_name = read_max_name()
    found = []

    for root in roots:
        for path in sorted(Path(root).rglob("*.py")):
            found.extend(check_file(path, max_name))

    # NS002 can be reported twice when a class sits inside a nested function
    unique = sorted(set(found))
    for violation in unique:
        print(f"{violation.path}:{violation.line}: {violation.code} {violation.message}")

    return 1 if unique else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:] or ["src"]))
