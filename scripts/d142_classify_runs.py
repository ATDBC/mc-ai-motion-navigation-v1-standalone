"""归类 D142 扰动结果，并用同一冲量判定比较改动前后。"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

CATEGORIES = ("harness", "success", "unrecoverable", "reached_harmed", "handling_failure")


def category_of(row):
    if row["outcome"] in {"exception", "timeout"}:
        return "harness"
    reached = row["outcome"] == "success"
    if reached and row["damage"] <= row["damage_budget"] and row["violations"]["count"] == 0:
        return "success"
    if row["recoverable"] is False:
        return "unrecoverable"
    return "reached_harmed" if reached else "handling_failure"


def key_of(row):
    return row["course"], row["disturbance"], row["tick"]


def sample_of(row):
    return {key: row[key] for key in ("course", "disturbance", "tick")}


def group_counts(rows):
    counts = Counter(row["category"] for row in rows)
    applied = [row for row in rows if row["applied"]]
    applied_counts = Counter(row["category"] for row in applied)
    denominator = len(applied) - applied_counts["harness"]
    recoverable_denominator = denominator - applied_counts["unrecoverable"]
    successes = applied_counts["success"]
    return dict(runs=len(rows), applied=len(applied), unapplied=len(rows)-len(applied),
                categories={key: counts[key] for key in CATEGORIES},
                applied_categories={key: applied_counts[key] for key in CATEGORIES},
                successes=successes, denominator=denominator,
                recoverable_denominator=recoverable_denominator,
                success_rate=successes / denominator if denominator else None,
                recoverable_success_rate=successes / recoverable_denominator
                if recoverable_denominator else None)


def summarize_rows(rows):
    by_phase, by_course, reasons = defaultdict(list), defaultdict(list), defaultdict(list)
    for row in rows:
        by_phase[row["phase"], row["disturbance"]].append(row)
        by_course[row["course"]].append(row)
        if row["category"] == "handling_failure":
            reasons[row["reason"]].append(row)
    cross_checks = [sample_of(row) for row in rows
                    if row["recoverable"] is False and row["outcome"] == "success"]
    totals = group_counts(rows)
    unrecoverable = totals["categories"]["unrecoverable"]
    return dict(
        totals=totals,
        by_phase_disturbance=[dict(phase=p, disturbance=d, **group_counts(group))
                              for (p, d), group in sorted(by_phase.items())],
        by_course=[dict(course=c, **group_counts(group)) for c, group in sorted(by_course.items())],
        failure_reasons=[dict(reason=reason, count=len(group),
                             samples=[sample_of(row) for row in group[:2]])
                         for reason, group in sorted(reasons.items(), key=lambda item: (-len(item[1]), item[0]))],
        recoverability_cross_check=dict(count=len(cross_checks), runs=cross_checks,
                                       unrecoverable_count=unrecoverable,
                                       exceeds_ten_percent=len(cross_checks) > unrecoverable * .1),
    )


def percent(rate):
    return "—" if rate is None else f"{rate:.2%}"


def _cells(group):
    return [*[str(group["categories"][key]) for key in CATEGORIES],
            f'{group["successes"]}/{group["denominator"]} ({percent(group["success_rate"])})',
            f'{group["successes"]}/{group["recoverable_denominator"]} '
            f'({percent(group["recoverable_success_rate"])})']


def render_summary(summary):
    versions = summary.get("versions", {summary.get("label", "本次"): summary})
    lines = ["# D142 扰动分类", "",
             "五类按表中顺序判定；成功要求到达、伤害未超额且无违规。分类计数包含未施加运行；"
             "成功率仅统计已施加运行，先排除 harness，再另报排除 unrecoverable 的口径。", "",
             "可挽回判定：冲量刚叠加后的完整状态，8 个朝向 × 前进/潜行前进，加松开/潜行松开，"
             "共 18 个恒定输入，各推演最多 60 tick；落地、水平速度 < 0.002 且累计伤害在剩余额度内即通过。"
             "计算器报错算该候选失败。late 和未施加记 null。恒定输入比真实控制弱，核对数单列。", ""]
    for title, group_key, identity in (("总计", None, ()),
                                        ("phase × 扰动", "by_phase_disturbance", ("phase", "disturbance")),
                                        ("地形", "by_course", ("course",))):
        labels = list(versions)
        groups = {label: ({(): versions[label]["totals"]} if group_key is None else
                          {tuple(group[k] for k in identity): group for group in versions[label][group_key]})
                  for label in labels}
        lines += [f"## {title}", "", "| 分组 | " + " | ".join(
            f"{label} {column}" for label in labels for column in
            (*CATEGORIES, "成功/排除模拟器", "成功/再排除无法挽回")) + " |",
            "|---|" + "---:|" * (7 * len(labels))]
        for key in sorted(set().union(*(set(group) for group in groups.values()))):
            cells = [" × ".join(key) or "全部"]
            for label in labels:
                cells += _cells(groups[label][key]) if key in groups[label] else ["—"] * 7
            lines.append("| " + " | ".join(cells) + " |")
        lines.append("")
    for label, version in versions.items():
        lines += [f"## {label}：handling_failure 原因（全部）", "",
                  "| 原因 | 次数 | 样本（地形 / 扰动 / tick） |", "|---|---:|---|"]
        for item in version["failure_reasons"]:
            reason = item["reason"].replace("|", "\\|").replace("\n", " ")
            samples = "；".join(f'{r["course"]} / {r["disturbance"]} / {r["tick"]}' for r in item["samples"])
            lines.append(f'| {reason} | {item["count"]} | {samples} |')
        check = version["recoverability_cross_check"]
        lines += ["", f'## {label}：不可挽回却实际到达的核对数', "",
                  f'{check["count"]} 条；unrecoverable 总数 {check["unrecoverable_count"]}。'
                  f'是否超过其 10%：{"是，停止并报告" if check["exceeds_ten_percent"] else "否"}。', ""]
        lines += [f'- {r["course"]} / {r["disturbance"]} / tick={r["tick"]}' for r in check["runs"]] or ["无。"]
        lines.append("")
    if "verification" in summary:
        lines += ["## 证据核对", "", "```json",
                  json.dumps(summary["verification"], ensure_ascii=False, indent=2), "```", ""]
    return "\n".join(lines)


def read_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def write_summary(output, summary):
    output.mkdir(parents=True, exist_ok=True)
    (output / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                                         encoding="utf-8", newline="\n")
    (output / "summary.md").write_text(render_summary(summary), encoding="utf-8", newline="\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--before", type=Path, required=True)
    parser.add_argument("--after", type=Path, required=True)
    parser.add_argument("--expected-after", type=Path, required=True)
    parser.add_argument("--trajectory-check", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    trajectories = json.loads(args.trajectory_check.read_text(encoding="utf-8"))
    if len(trajectories) != 17 or not all(row["identical"] for row in trajectories):
        raise ValueError("unperturbed trajectories differ or are incomplete")
    before, after, expected = map(read_rows, (args.before, args.after, args.expected_after))
    if len(after) != len(expected) or any(
            any(a[k] != b[k] for k in ("course", "disturbance", "tick", "outcome", "reason", "ticks", "damage"))
            for a, b in zip(after, expected)):
        raise ValueError("after results differ from current HEAD reference")
    verdicts = {key_of(row): row["recoverable"] for row in after}
    if len(verdicts) != len(after) or len(before) != len(after) or set(map(key_of, before)) != set(verdicts):
        raise ValueError("matrix identities differ")
    for row in before:
        row["recoverable"] = verdicts[key_of(row)] if row["applied"] and row["disturbance"] != "late" else None
        if row["applied"] and row["disturbance"] != "late" and row["recoverable"] is None:
            raise ValueError(f"missing shared impulse verdict: {key_of(row)}")
        row["category"] = category_of(row)
    before_output = args.output / "before"
    before_output.mkdir(parents=True, exist_ok=True)
    if (before_output / "runs.jsonl").exists():
        raise ValueError("before evidence already exists")
    with (before_output / "runs.jsonl").open("w", encoding="utf-8", newline="\n") as stream:
        for row in before:
            stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")
    versions = {}
    after_metadata = json.loads((args.after.parent / "summary.json").read_text(encoding="utf-8"))
    for label, rows, directory in (("改动前", before, before_output), ("改动后", after, args.after.parent)):
        metadata = after_metadata if label == "改动后" else dict(source=str(args.before))
        versions[label] = dict(metadata, label=label, **summarize_rows(rows))
        write_summary(directory, versions[label])
    summary = dict(versions=versions, verification=dict(
        unperturbed_courses=17, exact_position_velocity_match=True,
        unperturbed_ticks=sum(row["after_ticks"] for row in trajectories),
        matched_after_rows=len(after), compared_fields=["outcome", "reason", "ticks", "damage"],
        before_source=str(args.before), after_reference=str(args.expected_after),
        trajectory_check=str(args.trajectory_check)))
    write_summary(args.output, summary)
    return 1 if any(v["recoverability_cross_check"]["exceeds_ten_percent"] for v in versions.values()) else 0


if __name__ == "__main__":
    raise SystemExit(main())
