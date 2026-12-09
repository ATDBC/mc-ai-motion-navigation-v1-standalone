"""Build the production server observer offline and verify its source provenance."""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import uuid
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
if __package__ in {None, ""}:
    sys.path.insert(0, str(ROOT))
PROJECT = ROOT / "deployment/fabric-server-observation"
SOURCE_ROOTS = (PROJECT / "src/main/java",
                ROOT / "deployment/fabric-aggro-protocol/src/main/java")


@dataclass(frozen=True, slots=True)
class ServerObservationArtifact:
    jar: Path
    named_jar: Path
    sha256: str
    named_sha256: str
    source_hashes: tuple[tuple[str, str], ...]


def _hash(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def inspect_server_observation(jar: Path) -> dict[str, object]:
    with ZipFile(jar) as archive:
        names = set(archive.namelist())
        descriptor = json.loads(archive.read("fabric.mod.json"))
        provenance = json.loads(archive.read("mc2p-server-observation-sources.json"))
    expected = {path.relative_to(ROOT).as_posix(): _hash(path)
                for source_root in SOURCE_ROOTS for path in source_root.rglob("*.java")}
    if (descriptor.get("environment") != "server"
            or descriptor.get("entrypoints") != {"main": ["com.mc2p.serverobservation.ServerObservationMod"]}
            or "com/mc2p/serverobservation/ServerObservationMod.class" not in names
            or "com/mc2p/aggro/ServerAggroPayload.class" not in names
            or any(name.startswith("com/mc2p/fixture/") for name in names)
            or provenance.get("schema_version") != "mc2p.server-observation-sources.v1"
            or provenance.get("sources") != expected):
        raise ValueError("server observation artifact does not match production sources")
    classpath = provenance.get("classpath_files")
    if type(classpath) is not list or not classpath:
        raise ValueError("server observation compile classpath evidence missing")
    for item in classpath:
        if (type(item) is not dict or set(item) != {"path", "size", "sha256"}
                or type(item["path"]) is not str or ".." in Path(item["path"]).parts
                or type(item["size"]) is not int or item["size"] <= 0
                or re.fullmatch("[0-9a-f]{64}", item["sha256"]) is None):
            raise ValueError("invalid server observation classpath evidence")
        path = ROOT / item["path"]
        if not path.is_file() or path.stat().st_size != item["size"] or _hash(path) != item["sha256"]:
            raise ValueError("server observation classpath drift")
    return {"server_only": True, "sources_match": True,
            "verified_classpath_file_count": len(classpath)}


def build_server_observation(*, timeout_seconds: float = 180) -> ServerObservationArtifact:
    from scripts.bounded_process import run_bounded_process
    from scripts.control_probe_core import write_json_atomic
    from mc2p.runtime.trace import trace_projection

    gradle, = (ROOT / ".gradle/wrapper/dists/gradle-8.8-bin").glob("*/gradle-8.8/bin/gradle.bat")
    environment = dict(os.environ, JAVA_HOME=str(ROOT / ".venv/Library"),
                       GRADLE_USER_HOME=str(ROOT / ".gradle"))
    log_dir = ROOT / ".tmp/codex-T138/server-observation-build" / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ") + "-" + uuid.uuid4().hex[:8])
    log_dir.mkdir(parents=True, exist_ok=False)
    result = run_bounded_process(
        [str(gradle), "--offline", "--no-daemon", "--console=plain", "build"],
        cwd=PROJECT, environment=environment, log_path=log_dir / "build.log",
        timeout_seconds=timeout_seconds,
    )
    write_json_atomic(log_dir / "result.json", trace_projection(result))
    if result.return_code != 0 or result.primary_failure or result.cleanup_failures or not result.process_stopped:
        raise RuntimeError(f"server observation offline build failed; evidence: {log_dir}")
    jar = PROJECT / "build/libs/mc2p-server-observation-0.1.0.jar"
    named_jar = PROJECT / "build/devlibs/mc2p-server-observation-0.1.0-dev.jar"
    evidence = inspect_server_observation(jar)
    inspect_server_observation(named_jar)
    artifact = ServerObservationArtifact(
        jar.absolute(), named_jar.absolute(), _hash(jar), _hash(named_jar),
        tuple(sorted((path.relative_to(ROOT).as_posix(), _hash(path))
                     for source_root in SOURCE_ROOTS for path in source_root.rglob("*.java"))),
    )
    write_json_atomic(log_dir / "artifact.json", {
        "jar": str(artifact.jar), "sha256": artifact.sha256,
        "named_jar": str(artifact.named_jar), "named_sha256": artifact.named_sha256,
        "source_hashes": dict(artifact.source_hashes), **evidence,
    })
    return artifact


if __name__ == "__main__":
    artifact = build_server_observation()
    print(artifact.jar)
    print(artifact.named_jar)
    print("FABRIC_SERVER_OBSERVATION_BUILD_OK")
