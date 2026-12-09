"""Content and index audit of a read-only dependency, including submodules."""
import hashlib
import json
import os
from pathlib import Path
import subprocess


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def snapshot(root):
    root = Path(root).resolve()
    entries, repositories = {}, []
    for parent, directories, files in os.walk(root, followlinks=False):
        parent = Path(parent)
        if (parent / ".git").exists():
            repositories.append(parent)
        directories[:] = sorted(d for d in directories if d != ".git")
        for name in sorted(files + [d for d in directories if (parent / d).is_symlink()]):
            path = parent / name
            relative = str(path.relative_to(root))
            if path.is_symlink():
                entries[relative] = {"link": os.readlink(path)}
            elif path.is_file():
                entries[relative] = {"sha256": digest(path), "mode": path.stat().st_mode & 0o777}
    env = {**os.environ, "GIT_OPTIONAL_LOCKS": "0"}
    git = {}
    for repo in repositories:
        def query(*args):
            result = subprocess.run(["git", "-C", str(repo), *args], env=env,
                                    capture_output=True, check=True)
            return result.stdout
        gitdir = Path(os.fsdecode(query("rev-parse", "--absolute-git-dir")).strip())
        git[str(repo.relative_to(root))] = {
            "head": query("rev-parse", "HEAD").decode().strip(),
            "status": query("status", "--porcelain=v1", "-z", "--untracked-files=all").hex(),
            "index": digest(gitdir / "index") if (gitdir / "index").exists() else None,
            "staged_diff": hashlib.sha256(query("diff", "--cached", "--binary")).hexdigest(),
        }
    return {"root": str(root), "files": entries, "git": git}


def save(path, value):
    Path(path).write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")


def compare(before, after):
    a, b = before["files"], after["files"]
    changed = [key for key in sorted(a.keys() | b.keys()) if a.get(key) != b.get(key)]
    return {"unchanged": not changed and before["git"] == after["git"],
            "changed_files": changed, "git_unchanged": before["git"] == after["git"]}
