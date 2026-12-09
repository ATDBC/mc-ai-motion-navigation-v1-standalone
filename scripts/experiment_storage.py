"""Keep experiment data small: report usage, trim finished runs, remove finished worktrees.

Everything is a dry run unless --apply is given. Rules are in docs/experiment_storage.md.

    python scripts/experiment_storage.py report
    python scripts/experiment_storage.py trim [--older-than-days 2] [--only NAME ...] [--apply]
    python scripts/experiment_storage.py worktrees [--keep NAME ...] [--apply]
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
TMP = ROOT / ".tmp"
ARTIFACTS = ROOT / "artifacts"
WORKTREES = ROOT.parent / "mc_ai-wt"
MAIN_BRANCH = "claude/route-reset"

KIB, MIB, GIB = 1024, 1024 ** 2, 1024 ** 3
BUDGET_BYTES = {".tmp": 30 * GIB, "artifacts": 20 * GIB, "mc_ai-wt": 15 * GIB}
MINIMUM_FREE_BYTES = 50 * GIB

# Read by tools, tests or CLAUDE.md; never trimmed.
PROTECTED_TMP = frozenset({"d143-baseline", "d122-gradle-home", "melee-gauge-baseline", "d154-design"})
# Only per-run folders are trimmed. Other artifacts hold native builds and vendored sources.
TRIMMED_ARTIFACTS = ("fabric-deployment", "f1-known-world-following")

TEXT_SUFFIXES = frozenset({
    ".md", ".txt", ".py", ".patch", ".diff", ".csv", ".ps1", ".sh", ".toml", ".yaml", ".yml",
    ".json", ".jsonl", ".html", ".svg", ".png",
})
RESULT_WORDS = ("summary", "report", "result", "runs", "plan", "manifest")
SMALL_LIMIT = 2 * MIB
RESULT_LIMIT = 32 * MIB
LOG_LIMIT = 256 * KIB
DROP_DIRECTORIES = frozenset({
    ".git", ".gradle", ".venv", "__pycache__", "node_modules", "build",
    "traces", "all-traces", "fixed-traces", "runtime-trace",
    "world", "libraries", "versions", "natives", "assets",
})
# A run keeps its own config and logs; these only repeat what the server cache already holds.
FABRIC_SERVER_BINARIES = ("server.jar", "libraries", "versions", "world")


def keeps_file(name: str, size: int) -> bool:
    """Reports, small summaries and scripts stay; traces, archives and binaries go."""
    lowered = name.lower()
    suffix = os.path.splitext(lowered)[1]
    if suffix == ".log":
        return size <= LOG_LIMIT
    if suffix not in TEXT_SUFFIXES:
        return False
    if size <= SMALL_LIMIT:
        return True
    return size <= RESULT_LIMIT and any(word in lowered for word in RESULT_WORDS)


def _extended(path: Path | str) -> str:
    """Use the extended form so deep folders are not cut off by MAX_PATH."""
    text = os.path.abspath(str(path))
    if os.name == "nt" and not text.startswith("\\\\?\\"):
        return "\\\\?\\" + text
    return text


def _is_link(info: os.stat_result) -> bool:
    return (stat.S_ISLNK(info.st_mode)
            or bool(getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT))


@dataclass
class Totals:
    keep_bytes: int = 0
    keep_files: int = 0
    drop_bytes: int = 0
    drop_files: int = 0
    newest_mtime: float = 0.
    errors: list[str] = field(default_factory=list)

    def add(self, other: "Totals") -> None:
        self.keep_bytes += other.keep_bytes
        self.keep_files += other.keep_files
        self.drop_bytes += other.drop_bytes
        self.drop_files += other.drop_files
        self.newest_mtime = max(self.newest_mtime, other.newest_mtime)
        self.errors.extend(other.errors)


def _remove_link(path: str, info: os.stat_result, totals: Totals, apply: bool) -> None:
    """Remove the link itself. A junction must never be walked: its target is real data."""
    if not apply:
        return
    try:
        if stat.S_ISDIR(info.st_mode) or (
                getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_DIRECTORY):
            os.rmdir(path)
        else:
            os.unlink(path)
    except OSError as error:
        totals.errors.append(f"{path}: {error}")


def _remove_file(path: str, totals: Totals) -> None:
    try:
        os.unlink(path)
    except PermissionError:
        try:
            os.chmod(path, stat.S_IWRITE)
            os.unlink(path)
        except OSError as error:
            totals.errors.append(f"{path}: {error}")
    except OSError as error:
        totals.errors.append(f"{path}: {error}")


def remove_tree(path: Path | str, *, apply: bool = True) -> Totals:
    """Delete a folder without ever following a junction or symlink inside it."""
    totals = Totals()
    root = _extended(path)
    info = os.lstat(root)
    if _is_link(info):
        _remove_link(root, info, totals, apply)
        return totals
    _remove_children(root, totals, apply)
    return totals


def _remove_children(directory: str, totals: Totals, apply: bool) -> None:
    try:
        entries = list(os.scandir(directory))
    except OSError as error:
        totals.errors.append(f"{directory}: {error}")
        return
    for entry in entries:
        try:
            info = entry.stat(follow_symlinks=False)
        except OSError as error:
            totals.errors.append(f"{entry.path}: {error}")
            continue
        if _is_link(info):
            _remove_link(entry.path, info, totals, apply)
        elif stat.S_ISDIR(info.st_mode):
            _remove_children(entry.path, totals, apply)
        else:
            totals.drop_bytes += info.st_size
            totals.drop_files += 1
            if apply:
                _remove_file(entry.path, totals)
    if apply:
        try:
            os.rmdir(directory)
        except OSError as error:
            totals.errors.append(f"{directory}: {error}")


def trim_tree(path: Path | str, *, apply: bool) -> Totals:
    """Apply the keep rule under one finished entry. Empty folders are removed."""
    totals = Totals()
    root = _extended(path)
    info = os.lstat(root)
    if _is_link(info):
        _remove_link(root, info, totals, apply)
        return totals
    if not stat.S_ISDIR(info.st_mode):
        name = os.path.basename(root)
        if keeps_file(name, info.st_size):
            totals.keep_bytes += info.st_size
            totals.keep_files += 1
        else:
            totals.drop_bytes += info.st_size
            totals.drop_files += 1
            if apply:
                _remove_file(root, totals)
        return totals
    _trim_children(root, totals, apply)
    return totals


def _trim_children(directory: str, totals: Totals, apply: bool) -> None:
    try:
        entries = list(os.scandir(directory))
    except OSError as error:
        totals.errors.append(f"{directory}: {error}")
        return
    subfolders = {entry.name for entry in entries if entry.is_dir(follow_symlinks=False)}
    if "mc2p" in subfolders:
        # A copy of the source tree; git already has it.
        _remove_children(directory, totals, apply)
        return
    for entry in entries:
        try:
            info = entry.stat(follow_symlinks=False)
        except OSError as error:
            totals.errors.append(f"{entry.path}: {error}")
            continue
        if _is_link(info):
            _remove_link(entry.path, info, totals, apply)
        elif stat.S_ISDIR(info.st_mode):
            if entry.name in DROP_DIRECTORIES:
                _remove_children(entry.path, totals, apply)
            else:
                _trim_children(entry.path, totals, apply)
        elif keeps_file(entry.name, info.st_size):
            totals.keep_bytes += info.st_size
            totals.keep_files += 1
        else:
            totals.drop_bytes += info.st_size
            totals.drop_files += 1
            if apply:
                _remove_file(entry.path, totals)
    if apply:
        try:
            os.rmdir(directory)
        except OSError:
            pass  # still holds kept files


def newest_mtime(path: Path | str) -> float:
    """Newest change under an entry, so a folder being written to is never trimmed."""
    root = _extended(path)
    info = os.lstat(root)
    newest = info.st_mtime
    if _is_link(info) or not stat.S_ISDIR(info.st_mode):
        return newest
    stack = [root]
    while stack:
        current = stack.pop()
        try:
            entries = list(os.scandir(current))
        except OSError:
            continue
        for entry in entries:
            try:
                item = entry.stat(follow_symlinks=False)
            except OSError:
                continue
            newest = max(newest, item.st_mtime)
            if stat.S_ISDIR(item.st_mode) and not _is_link(item):
                stack.append(entry.path)
    return newest


def drop_fabric_server_binaries(run: Path | str) -> Totals:
    """Called when a Fabric run ends: its server copy is about 100 MB and never read again."""
    totals = Totals()
    server = Path(run) / "server"
    for name in FABRIC_SERVER_BINARIES:
        target = server / name
        if not target.is_symlink() and target.is_file():
            totals.drop_bytes += target.stat().st_size
            totals.drop_files += 1
            _remove_file(_extended(target), totals)
        elif target.is_dir():
            totals.add(remove_tree(target))
    return totals


def _trim_entries() -> list[Path]:
    entries = [entry for entry in sorted(TMP.iterdir()) if entry.name not in PROTECTED_TMP]
    for name in TRIMMED_ARTIFACTS:
        folder = ARTIFACTS / name
        if folder.is_dir():
            entries.extend(sorted(folder.iterdir()))
    return entries


def _registered_worktrees() -> dict[str, str]:
    """Registered worktree folder -> its HEAD, leaving out the main workspace."""
    text = subprocess.run(["git", "-C", str(ROOT), "worktree", "list", "--porcelain"],
                          check=True, capture_output=True, text=True).stdout
    found, current = {}, None
    for line in text.splitlines():
        if line.startswith("worktree "):
            current = os.path.normcase(os.path.abspath(line.split(" ", 1)[1]))
        elif line.startswith("HEAD ") and current is not None:
            found[current] = line.split(" ", 1)[1]
    found.pop(os.path.normcase(os.path.abspath(str(ROOT))), None)
    return found


def _protected_worktrees() -> set[str]:
    """Locked worktrees, or ones on a branch outside claude/: the user's own work, never removed."""
    text = subprocess.run(["git", "-C", str(ROOT), "worktree", "list", "--porcelain"],
                          check=True, capture_output=True, text=True).stdout
    protected, current = set(), None
    for line in text.splitlines():
        if line.startswith("worktree "):
            current = os.path.normcase(os.path.abspath(line.split(" ", 1)[1]))
        elif current is not None and (
                line == "locked" or line.startswith("locked ")
                or (line.startswith("branch ")
                    and not line.split(" ", 1)[1].startswith("refs/heads/claude/"))):
            protected.add(current)
    return protected


def _git(*args: str, cwd: Path = ROOT) -> subprocess.CompletedProcess:
    return subprocess.run(["git", "-C", str(cwd), *args], capture_output=True, text=True,
                          encoding="utf-8", errors="replace")


def _in_some_branch(commit: str) -> bool:
    return bool(_git("branch", "--contains", commit, "--format=%(refname:short)").stdout.strip())


def _rescue_worktree(path: Path, commit: str | None, apply: bool) -> list[str]:
    """Save what only exists in this folder before it goes: commits, edits and small evidence."""
    notes = []
    leftovers = TMP / "worktree-leftovers" / path.name
    if commit is not None:
        if not _in_some_branch(commit):
            notes.append(f"unbranched commit {commit[:8]}: kept as keep/wt-{path.name}")
            if apply:
                _git("branch", f"keep/wt-{path.name}", commit)
        status = _git("status", "--porcelain", cwd=path).stdout
        if status.strip():
            notes.append(f"{len(status.splitlines())} uncommitted entries saved")
            if apply:
                leftovers.mkdir(parents=True, exist_ok=True)
                (leftovers / "status.txt").write_text(status, encoding="utf-8", newline="\n")
                (leftovers / "uncommitted.diff").write_text(
                    _git("diff", "HEAD", cwd=path).stdout, encoding="utf-8", newline="\n")
                for line in status.splitlines():
                    if line.startswith("?? "):
                        source = path / line[3:].strip().strip('"')
                        if source.is_file() and keeps_file(source.name, source.stat().st_size):
                            target = leftovers / "untracked" / source.relative_to(path)
                            target.parent.mkdir(parents=True, exist_ok=True)
                            shutil.copyfile(source, target)
    evidence = path / ".tmp"
    if evidence.is_dir() and not evidence.is_symlink():
        copied = _copy_kept_evidence(evidence, TMP, apply)
        if copied:
            notes.append(f"{copied} evidence files copied to .tmp")
    return notes


def _copy_kept_evidence(source: Path, target: Path, apply: bool) -> int:
    copied = 0
    stack = [(_extended(source), target)]
    while stack:
        current, destination = stack.pop()
        try:
            entries = list(os.scandir(current))
        except OSError:
            continue
        subfolders = {entry.name for entry in entries if entry.is_dir(follow_symlinks=False)}
        if "mc2p" in subfolders:
            continue
        for entry in entries:
            try:
                info = entry.stat(follow_symlinks=False)
            except OSError:
                continue
            if _is_link(info):
                continue
            if stat.S_ISDIR(info.st_mode):
                if entry.name not in DROP_DIRECTORIES:
                    stack.append((entry.path, destination / entry.name))
            elif keeps_file(entry.name, info.st_size) and not (destination / entry.name).exists():
                copied += 1
                if apply:
                    destination.mkdir(parents=True, exist_ok=True)
                    try:
                        shutil.copyfile(entry.path, destination / entry.name)
                    except OSError:
                        copied -= 1
    return copied


def _folder_bytes(path: Path) -> int:
    total = 0
    stack = [_extended(path)]
    while stack:
        try:
            entries = list(os.scandir(stack.pop()))
        except OSError:
            continue
        for entry in entries:
            try:
                info = entry.stat(follow_symlinks=False)
            except OSError:
                continue
            if _is_link(info):
                continue
            if stat.S_ISDIR(info.st_mode):
                stack.append(entry.path)
            else:
                total += info.st_size
    return total


def command_report(args) -> int:
    print(json.dumps({"free_gib": round(shutil.disk_usage(ROOT).free / GIB, 1)}))
    over = shutil.disk_usage(ROOT).free < MINIMUM_FREE_BYTES
    folders = {".tmp": TMP, "artifacts": ARTIFACTS, "mc_ai-wt": WORKTREES}
    with ThreadPoolExecutor(3) as pool:
        sizes = dict(zip(folders, pool.map(_folder_bytes, folders.values())))
    for name, size in sizes.items():
        budget = BUDGET_BYTES[name]
        over |= size > budget
        print(f"{name}: {size / GIB:.1f} GiB of {budget / GIB:.0f} GiB budget"
              + ("  OVER" if size > budget else ""))
    if over:
        print("over budget: run trim --apply and worktrees --apply")
    return 1 if over else 0


def command_trim(args) -> int:
    cutoff = time.time() - args.older_than_days * 86400.
    entries = [entry for entry in _trim_entries()
               if not args.only or entry.name in args.only]

    def one(entry: Path):
        if newest_mtime(entry) > cutoff:
            return entry, None
        return entry, trim_tree(entry, apply=args.apply)

    total, skipped, largest = Totals(), [], []
    with ThreadPoolExecutor(args.workers) as pool:
        for entry, totals in pool.map(one, entries):
            if totals is None:
                skipped.append(entry.name)
                continue
            total.add(totals)
            largest.append((totals.drop_bytes, entry.name))
    largest.sort(reverse=True)
    print(json.dumps({
        "apply": args.apply,
        "entries": len(entries),
        "recent_skipped": len(skipped),
        "keep_gib": round(total.keep_bytes / GIB, 2),
        "keep_files": total.keep_files,
        "drop_gib": round(total.drop_bytes / GIB, 2),
        "drop_files": total.drop_files,
        "errors": len(total.errors),
        "first_errors": total.errors[:5],
        "recent_skipped_names": skipped[:60],
        "largest_drops": [(name, round(size / GIB, 2)) for size, name in largest[:25]],
    }, ensure_ascii=False, indent=1))
    return 0


def command_worktrees(args) -> int:
    registered = _registered_worktrees()
    protected = _protected_worktrees()
    targets = []
    if WORKTREES.is_dir():
        targets.extend(sorted(WORKTREES.iterdir()))
    targets.extend(Path(path) for path in registered
                   if Path(path).parent == Path(os.path.normcase(os.path.abspath(str(TMP)))))
    errors = 0
    for path in targets:
        if path.name in args.keep or not path.is_dir():
            continue
        key = os.path.normcase(os.path.abspath(str(path)))
        if key in protected:
            print(f"{path.name}: protected (locked or not a claude/ branch), kept")
            continue
        commit = registered.get(key)
        notes = _rescue_worktree(path, commit, args.apply)
        totals = remove_tree(path, apply=args.apply)
        errors += len(totals.errors)
        print(f"{path.name}: {'registered' if commit else 'not registered'}, "
              f"{totals.drop_bytes / GIB:.2f} GiB, {totals.drop_files} files"
              + (f", {len(totals.errors)} errors" if totals.errors else "")
              + ("; " + "; ".join(notes) if notes else ""))
    if args.apply:
        _git("worktree", "prune")
    print(json.dumps({"apply": args.apply, "errors": errors}))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("report").set_defaults(run=command_report)
    trim = commands.add_parser("trim")
    trim.add_argument("--older-than-days", type=float, default=2.)
    trim.add_argument("--only", nargs="+", default=[])
    trim.add_argument("--workers", type=int, default=16)
    trim.add_argument("--apply", action="store_true")
    trim.set_defaults(run=command_trim)
    worktrees = commands.add_parser("worktrees")
    worktrees.add_argument("--keep", nargs="+", default=[])
    worktrees.add_argument("--apply", action="store_true")
    worktrees.set_defaults(run=command_worktrees)
    args = parser.parse_args(argv)
    return args.run(args)


if __name__ == "__main__":
    sys.exit(main())
