"""Time evidence exported by the retained local Runtime host."""
from __future__ import annotations
from pathlib import Path
from scripts.client_time_evidence import _read_jsonl, export_time_evidence
from scripts.control_probe_core import write_json_atomic


def export_follow_time_evidence(directory: Path) -> dict:
    """Include the real close_release sample without fabricating a Runtime step."""
    try:
        records = _read_jsonl(directory/"trace.jsonl")
        rows = _read_jsonl(directory/"diagnostics.jsonl")
        observations = [r["payload"]["result"]["observation"] if r["record_type"] == "reset"
                        else r["payload"]["backend_result"]["observation"] for r in records
                        if r["record_type"] in {"reset", "step", "close_release"}]
        result = export_time_evidence(directory/"mc2p-client-time.jsonl", 0, directory, observations=observations)
        if result["status"] == "passed":
            if (len(rows) != len(observations) or len(result["intervals"]) != len(observations)-1
                    or not all(o["source_backend"] == "fabric" and o["sequence_id"] == i
                               and row["observation_sequence_id"] == i and row["episode_id"] == o["episode_id"]
                               for i, (o,row) in enumerate(zip(observations,rows)))):
                raise ValueError("follow timing does not cover every reset/step/close sample")
            if not all(interval["client_tick_calls"] == b["diagnostics"]["client_tick"]-a["diagnostics"]["client_tick"]
                       for interval,a,b in zip(result["intervals"],rows,rows[1:])):
                raise ValueError("follow timing differs from actual client counters")
    except (OSError, KeyError, IndexError, TypeError, ValueError) as error:
        result = dict(schema_version="mc2p.client-time-evidence.v1", status="failed", errors=[str(error)])
    write_json_atomic(directory/"time-report.json", result)
    return result
