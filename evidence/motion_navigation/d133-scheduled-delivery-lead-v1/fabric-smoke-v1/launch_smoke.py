"""Launch one D133 Fabric smoke with the repository-bound D128 JDK."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[4]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.d128_repository_jdk import (  # noqa: E402
    bound_environment,
    resolve_repository_jdk,
)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--server-port", type=int, required=True)
    parser.add_argument("--ipc-port", type=int, required=True)
    parser.add_argument("--identity-output", type=Path, required=True)
    args = parser.parse_args()

    binding = resolve_repository_jdk(repository_root=ROOT)
    environment = bound_environment(binding)
    command = [
        sys.executable,
        str(ROOT / "scripts/probe_fabric_deployment_observation.py"),
        "--d130-scheduled-trial",
        "--time-diagnostics",
        "--physics-tick-diagnostics",
        "--ftick-diagnostics",
        "--server-port", str(args.server_port),
        "--ipc-port", str(args.ipc_port),
        "--timeout-seconds", "600",
    ]
    identity = {
        "schema": "mc2p.d133-fabric-smoke-launch.v1",
        "command": command,
        "cwd": str(ROOT),
        "java_tool_identity": binding.identity(),
    }
    args.identity_output.parent.mkdir(parents=True, exist_ok=True)
    args.identity_output.write_text(
        json.dumps(identity, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    return subprocess.call(command, cwd=ROOT, env=environment)


if __name__ == "__main__":
    raise SystemExit(main())
