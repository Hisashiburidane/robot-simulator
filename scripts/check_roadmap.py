"""Check that roadmap statuses, code links and numbered TODOs agree."""

from collections import defaultdict
import os
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
ROADMAP = ROOT / "docs/roadmap.md"
TASK_ID = r"L\d+-\d{2,}"
TASK = re.compile(rf"^- \[([ xX])\] \*\*({TASK_ID})\*\* ")
CHECKBOX = re.compile(r"^- \[[ xX]\] ")
CODE_LINK = re.compile(r"\[代码入口\]\((\.\./[^)#]+)\)")
LOCAL_LINK = re.compile(r"\]\((\.\./[^)#]+)(?:#[^)]*)?\)")
TODO = re.compile(rf"\bTODO\(({TASK_ID})\)")

SOURCE_ROOTS = ("sim", "src", "examples", "scripts", "tests", "models", "backends")
SOURCE_SUFFIXES = {".py", ".ts", ".tsx", ".js", ".mjs", ".rs", ".yaml", ".yml", ".xml", ".xacro", ".toml"}
BUILD_DIRS = {"__pycache__", "target", "node_modules", "dist"}


def collect_todos(entries):
    files = set(entries)
    for source in SOURCE_ROOTS:
        for folder, dirs, names in os.walk(ROOT / source):
            dirs[:] = [name for name in dirs if name not in BUILD_DIRS and not name.startswith(".")]
            files.update(Path(folder) / name for name in names if Path(name).suffix in SOURCE_SUFFIXES)
    todos = defaultdict(list)
    for path in sorted(files):
        for marker in TODO.finditer(path.read_text(encoding="utf-8")):
            todos[marker[1]].append(path)
    return todos


def read_tasks(errors):
    tasks = {}
    for line_no, line in enumerate(ROADMAP.read_text(encoding="utf-8").splitlines(), 1):
        if not CHECKBOX.match(line):
            continue
        match = TASK.match(line)
        entry = CODE_LINK.findall(line)
        location = f"docs/roadmap.md:{line_no}"
        if not match or len(entry) != 1:
            errors.append(f"{location}: expected a task ID and one code entry link")
            continue
        for link in LOCAL_LINK.findall(line):
            path = (ROADMAP.parent / link).resolve()
            if not path.is_relative_to(ROOT) or not path.is_file():
                errors.append(f"{location}: invalid local link {link}")
        status, task_id = match.groups()
        if task_id in tasks:
            errors.append(f"{location}: duplicate ID {task_id}")
        path = (ROADMAP.parent / entry[0]).resolve()
        tasks[task_id] = (status != " ", path)
    if not tasks:
        errors.append("docs/roadmap.md: no roadmap tasks found")
    return tasks


def main():
    errors = []
    tasks = read_tasks(errors)
    entries = {path for _, path in tasks.values() if path.is_relative_to(ROOT) and path.is_file()}
    todos = collect_todos(entries)
    for task_id, (done, entry) in tasks.items():
        expected = [] if done else [entry]
        actual = todos.get(task_id, [])
        if actual != expected:
            entry_display = entry.relative_to(ROOT) if entry.is_relative_to(ROOT) else entry
            expected_text = "no TODO" if done else str(entry_display)
            locations = ", ".join(str(path.relative_to(ROOT)) for path in actual) or "none"
            errors.append(f"{task_id}: expected {expected_text}, found {locations}")
    errors.extend(f"{task_id}: TODO has no roadmap task" for task_id in sorted(todos.keys() - tasks.keys()))
    if errors:
        print("\n".join(errors), file=sys.stderr)
        return 1
    pending = sum(not done for done, _ in tasks.values())
    print(f"Roadmap matches source: {len(tasks)} tasks, {pending} open TODOs.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
