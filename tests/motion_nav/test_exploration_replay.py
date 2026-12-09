"""Offline replay keeps one run self-contained and safely embeds its evidence."""
import gzip
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
REPLAY = ROOT / "experiments/rolling-ground-route-v1"


class ExplorationGateReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location(
            "build_exploration_replay", REPLAY / "build_exploration_replay.py")
        cls.builder = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.builder)

    def test_gate_events_keep_identity_and_local_geometry(self):
        event = dict(tick=5, type="意外", reason=3, gate_id=7,
                     point=[104., 64., 208.], direction=[.6, .8],
                     half_width=[-.75, 1.5], body_position=[102., 64., 207.])
        record = self.builder.target_records([], gate_events=[event], offset=(100, 64, 200))
        self.assertEqual(record["gate_events"], [dict(event, point=[4., 8.],
                                                       body_position=[2., 7.])])
        self.assertEqual(event["point"], [104., 64., 208.])

    def test_old_records_do_not_acquire_gate_evidence(self):
        self.assertNotIn("gate_events", self.builder.target_records([]))
        self.assertEqual(self.builder.target_records([], gate_events=[])["gate_events"], [])

    @unittest.skipUnless(shutil.which("node"), "Node.js required for replay canvas behavior")
    def test_gate_lines_follow_time_and_resolve_passed_replaced_pending(self):
        template = (REPLAY / "exploration_replay.html").read_text(encoding="utf-8")
        start = template.index("function gateSegments(")
        script = template[start:template.index("\nfunction draw()", start)]
        harness = r'''
const assert=require('assert');
const tokens={walk:'passed',point:'replaced',slow:'pending'};
const X=x=>x*10,Z=z=>z*10,unit=10;
const calls=[];
const ctx={save(){},restore(){},beginPath(){},moveTo(x,z){this.from=[x,z]},
  lineTo(x,z){this.to=[x,z]},stroke(){calls.push([this.from,this.to,this.strokeStyle])}};
const base={gate_id:1,tick:5,type:'放下',point:[4,8],direction:[.6,.8],half_width:[-.75,1.5]};
const events=[base,{...base,tick:6,type:'提交'},
  {...base,gate_id:2,tick:7,type:'临时门',point:[8,9]},
  {...base,tick:9,type:'穿过'},
  {...base,gate_id:2,tick:10,type:'被取代',point:[8,9]},
  {...base,gate_id:3,tick:11,point:[10,12]}];
assert.deepStrictEqual(gateSegments(undefined,99),[]);
assert.deepStrictEqual(gateSegments(events,4),[]);
assert.deepStrictEqual(gateSegments(events,8).map(g=>g.status),['待定','待定']);
assert.deepStrictEqual(gateSegments(events,9).map(g=>g.status),['穿过','待定']);
assert.deepStrictEqual(gateSegments(events,11).map(g=>g.status),['穿过','被取代','待定']);
assert.strictEqual(gateSegments([base,{...base,tick:6,type:'临时门转正'}],6)[0].status,'被取代');
drawGates({gate_events:events},11);
assert.strictEqual(calls.length,3);
assert.deepStrictEqual(calls.map(c=>c[2]),['passed','replaced','pending']);
assert.ok(Math.abs(calls[0][0][0]-46)<1e-9);
assert.ok(Math.abs(calls[0][0][1]-75.5)<1e-9);
assert.ok(Math.abs(calls[0][1][0]-28)<1e-9);
assert.ok(Math.abs(calls[0][1][1]-89)<1e-9);
calls.length=0;drawGates({},99);assert.deepStrictEqual(calls,[]);
'''
        result = subprocess.run([shutil.which("node"), "-e", harness.split("const base=")[0]
                                 + script + "\nconst base=" + harness.split("const base=", 1)[1]],
                                text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


class ExplorationReplayTests(unittest.TestCase):
    def write_run(self, directory, *, name="corner"):
        root = Path(directory)
        frames = [dict(movement_tick=4, position=[.5, 100., 1.5], displacement=0.,
                       yaw_radians=0., pitch_radians=0., s_position=[.5, 100., 3.5],
                       submitted_position=[.5, 100., 3.5], route_points=[[.5, 100., 3.5]]),
                  dict(movement_tick=5, position=[.5, 100., 1.75], displacement=.25,
                       yaw_radians=.2, pitch_radians=.1, s_position=[.5, 100., 3.5],
                       submitted_position=[.5, 100., 3.5], route_points=[])]
        trace = root / "frames.jsonl.gz"
        with gzip.open(trace, "wt", encoding="utf-8", newline="\n") as stream:
            for row in frames:
                stream.write(json.dumps(row) + "\n")
        summary = root / "summary.json"
        summary.write_text(json.dumps(dict(id=name, start=[.5, 100., 1.5],
            goal=[20.5, 100., 18.5], outcome="arrived", trace_file=trace.name,
            submissions=[dict(tick=4, position=[.5, 100., 3.5])])), encoding="utf-8")
        return summary, trace, frames

    def test_fake_gzip_run_generates_portable_html(self):
        from scripts.exploration_replay import main
        with tempfile.TemporaryDirectory() as directory:
            summary, trace, frames = self.write_run(directory)
            output = Path(directory) / "replay.html"
            self.assertEqual(main(["--summary", str(summary), "--output", str(output)]), 0)
            html = output.read_text(encoding="utf-8")
            self.assertIn('<input id="tick" type="range"', html)
            self.assertIn('<canvas id="map"', html)
            self.assertNotIn("<script src=", html)
            self.assertNotIn("<link ", html)
            payload = html.split('<script id="evidence" type="application/json">', 1)[1].split("</script>", 1)[0]
            decoded = json.loads(payload)
            self.assertEqual(decoded["frames"], frames)
            self.assertEqual(decoded["summary"]["outcome"], "arrived")

    def test_summary_text_cannot_close_the_embedded_script(self):
        from scripts.exploration_replay import main
        with tempfile.TemporaryDirectory() as directory:
            attack = '</script><script>alert("x")</script>'
            summary, trace, _ = self.write_run(directory, name=attack)
            output = Path(directory) / "safe.html"
            main(["--summary", str(summary), "--trace", str(trace), "--output", str(output)])
            html = output.read_text(encoding="utf-8")
            self.assertNotIn(attack, html)
            payload = html.split('<script id="evidence" type="application/json">', 1)[1].split("</script>", 1)[0]
            self.assertEqual(json.loads(payload)["summary"]["id"], attack)

    def test_batch_requires_explicit_trial_and_resolves_relative_trace(self):
        from scripts.exploration_replay import main
        with tempfile.TemporaryDirectory() as directory:
            summary, trace, _ = self.write_run(directory)
            trial = json.loads(summary.read_text(encoding="utf-8"))
            summary.write_text(json.dumps(dict(trials=[trial, dict(trial, id="maze_01")])), encoding="utf-8")
            output = Path(directory) / "maze.html"
            with self.assertRaises(SystemExit):
                main(["--summary", str(summary), "--output", str(output)])
            self.assertEqual(main(["--summary", str(summary), "--trial", "maze_01",
                                   "--output", str(output)]), 0)
            self.assertTrue(output.is_file())

    def test_empty_trace_is_reported_as_invalid_input(self):
        from scripts.exploration_replay import main
        with tempfile.TemporaryDirectory() as directory:
            summary, trace, _ = self.write_run(directory)
            with gzip.open(trace, "wt", encoding="utf-8"):
                pass
            with self.assertRaises(SystemExit):
                main(["--summary", str(summary), "--output", str(Path(directory) / "empty.html")])


if __name__ == "__main__":
    unittest.main()
