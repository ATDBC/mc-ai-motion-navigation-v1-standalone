"""Render one exploration run as portable HTML, without fixture geometry.

Usage: python scripts/exploration_replay.py --summary SUMMARY --output replay.html
       [--trace frames.jsonl.gz] [--trial corner]
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
from pathlib import Path


HTML = r'''<!doctype html>
<html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>探索轨迹回放</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#10151e;color:#e6edf6;
font:15px system-ui,sans-serif}main{max-width:1120px;margin:auto;padding:22px}
h1{font-size:24px;margin:0 0 8px}p{line-height:1.6;color:#afbed1}
canvas{width:100%;height:min(65vh,720px);background:#17212e;border:1px solid #40516a;
border-radius:8px;display:block}.controls{display:flex;align-items:center;gap:12px;margin:16px 0}
input[type=range]{flex:1;min-width:90px}button{background:#263c54;color:#e6edf6;
border:1px solid #6d8299;border-radius:4px;padding:6px 11px;cursor:pointer}
#state{white-space:pre-wrap;font-family:ui-monospace,monospace;line-height:1.8}
.legend{display:flex;gap:20px;flex-wrap:wrap;margin:12px 0;font-size:13px}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:5px}
details{margin-top:18px}pre{overflow:auto;max-height:350px;font-size:12px}
</style><main>
<h1 id="title">探索轨迹回放</h1><p id="result"></p>
<canvas id="map" aria-label="身体轨迹俯视图"></canvas>
<div class="legend">
<span><i class="dot" style="background:#f1b84b"></i>低速 &lt; 0.108 格/tick</span>
<span><i class="dot" style="background:#53c9ad"></i>步行 0.108—0.24 格/tick</span>
<span><i class="dot" style="background:#59aaff"></i>疾跑 &gt; 0.24 格/tick</span>
<span>绿色 S：起点　红色 G：目标　橙色：当前点　数字：提交顺序</span></div>
<p>粉红色 P：施加推力的位置；标注数字为命令发出的 movement tick。</p>
<div class="controls"><button id="previous" type="button">上一帧</button>
<input id="tick" type="range" min="0" value="0" step="1" aria-label="选择 tick">
<button id="next" type="button">下一帧</button><output id="tick-label"></output></div>
<div id="state" role="status"></div>
<p>横轴为 X，纵轴为 Z（向下增大）。轨迹颜色按相邻观测的水平位移除以 tick 间隔计算；
观测之间没有采样的 tick 无法逐帧还原。只显示轨迹和路线点，不显示墙或未知格。</p>
<details><summary>本次运行的 summary</summary><pre id="summary"></pre></details>
</main>
<script id="evidence" type="application/json">__EVIDENCE__</script>
<script>
'use strict';
const evidence=JSON.parse(document.getElementById('evidence').textContent);
const summary=evidence.summary,frames=evidence.frames;
const canvas=document.getElementById('map'),ctx=canvas.getContext('2d');
const slider=document.getElementById('tick');slider.max=frames.length-1;
const position=p=>Array.isArray(p)?p:(p&&p.position);
const valid=p=>Array.isArray(p)&&p.length>=3&&p.every(Number.isFinite);
const submissions=(summary.submissions||[]).filter(s=>valid(position(s.position)));
const pushes=(summary.push?.events||summary.pushes||[]).filter(s=>valid(s.position));
const points=frames.map(f=>f.position);
for(const p of [summary.start,summary.goal,...submissions.map(s=>position(s.position))])
  if(valid(p))points.push(p);
const xs=points.map(p=>p[0]),zs=points.map(p=>p[2]);
const bounds=[Math.min(...xs),Math.max(...xs),Math.min(...zs),Math.max(...zs)];
// Keep very short or stationary traces visible at a useful scale.
const cx=(bounds[0]+bounds[1])/2,cz=(bounds[2]+bounds[3])/2;
const spanX=Math.max(4,bounds[1]-bounds[0]),spanZ=Math.max(4,bounds[3]-bounds[2]);
let width,height,scale;
function project(p){return [width/2+(p[0]-cx)*scale,height/2+(p[2]-cz)*scale];}
function line(a,b,color,widthValue=2){const x=project(a),y=project(b);ctx.strokeStyle=color;
 ctx.lineWidth=widthValue;ctx.beginPath();ctx.moveTo(...x);ctx.lineTo(...y);ctx.stroke();}
function point(p,color,label,radius=5){if(!valid(p))return;const [x,y]=project(p);
 ctx.fillStyle=color;ctx.beginPath();ctx.arc(x,y,radius,0,2*Math.PI);ctx.fill();
 if(label){ctx.font='bold 13px system-ui';ctx.fillText(label,x+8,y-8);}}
function speed(i){const dt=frames[i].movement_tick-frames[i-1].movement_tick;
 if(dt<=0)return null;const a=frames[i-1].position,b=frames[i].position;
 return Math.hypot(b[0]-a[0],b[2]-a[2])/dt;}
function color(v){return v===null?'#748398':v>.24?'#59aaff':v<.108?'#f1b84b':'#53c9ad';}
function draw(){const index=Number(slider.value),f=frames[index];ctx.clearRect(0,0,width,height);
 for(let i=1;i<frames.length;i++)line(frames[i-1].position,frames[i].position,color(speed(i)),2.5);
 // Current planned route is diagnostic evidence, not an omniscient map.
 const route=(f.route_points||[]).map(position).filter(valid);
 ctx.setLineDash([5,5]);let prior=f.position;
 for(const p of route){line(prior,p,'#8c8ea3',1);prior=p;}ctx.setLineDash([]);
 submissions.forEach((s,i)=>point(position(s.position),'#ce9ff2',String(i+1),3));
 pushes.forEach(p=>point(p.position,'#ff66c4',`P ${p.movement_tick??p.tick}`,7));
 point(summary.start,'#6ce59c','S',6);point(summary.goal,'#ff7d86','G',6);
 const current=position(f.s_position)||position(f.submitted_position);
 if(valid(current)){line(f.position,current,'#f9a74a',1);point(current,'#f9a74a','当前点',6);}
 const [x,y]=project(f.position),yaw=f.yaw_radians||0;
 ctx.save();ctx.translate(x,y);ctx.rotate(yaw);ctx.beginPath();ctx.moveTo(0,13);
 ctx.lineTo(-7,-8);ctx.lineTo(7,-8);ctx.closePath();ctx.fillStyle='#fff';ctx.fill();
 ctx.strokeStyle='#10151e';ctx.lineWidth=2;ctx.stroke();ctx.restore();
 const v=index?speed(index):null;
 document.getElementById('tick-label').textContent=`tick ${f.movement_tick} · ${index+1}/${frames.length}`;
 const fmt=p=>valid(p)?p.map(v=>v.toFixed(3)).join(', '):'无';
 document.getElementById('state').textContent=
  `位置：${fmt(f.position)}　水平速度：${v===null?'无相邻 tick 数据':v.toFixed(4)+' 格/tick'}\n`+
  `朝向：${((f.yaw_radians||0)*180/Math.PI).toFixed(1)}°　俯角：${((f.pitch_radians||0)*180/Math.PI).toFixed(1)}°\n`+
  `当前点：${fmt(current)}　探索：${f.exploration_state||''}　原因：${f.exploration_reason||''}`;
}
function resize(){const rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;
 width=rect.width;height=rect.height;canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);
 ctx.setTransform(dpr,0,0,dpr,0,0);scale=Math.min((width-80)/spanX,(height-80)/spanZ);draw();}
document.getElementById('title').textContent=`探索轨迹 · ${summary.id||summary.scene||'单次运行'}`;
document.getElementById('result').textContent=`结果：${summary.outcome||'未记录'}　结束原因：${summary.reason||summary.end_reason||''}`;
document.getElementById('summary').textContent=JSON.stringify(summary,null,2);
slider.addEventListener('input',draw);
document.getElementById('previous').addEventListener('click',()=>{slider.value=Math.max(0,Number(slider.value)-1);draw();});
document.getElementById('next').addEventListener('click',()=>{slider.value=Math.min(frames.length-1,Number(slider.value)+1);draw();});
window.addEventListener('resize',resize);resize();
</script></html>
'''


def _valid_position(value):
    return (isinstance(value, (list, tuple)) and len(value) == 3
            and all(isinstance(v, (int, float)) and math.isfinite(v) for v in value))


def render_replay(summary: dict, frames: list[dict]) -> str:
    """Return a complete document. Metadata is data, never executable markup."""
    if not frames:
        raise ValueError("trace contains no frames")
    for index, frame in enumerate(frames):
        if (not isinstance(frame, dict) or not _valid_position(frame.get("position"))
                or not isinstance(frame.get("movement_tick"), int)):
            raise ValueError(f"invalid position or movement_tick in frame {index}")
    payload = json.dumps(dict(summary=summary, frames=frames), ensure_ascii=False,
                         allow_nan=False, separators=(",", ":"))
    for char, escaped in (("&", "\\u0026"), ("<", "\\u003c"), (">", "\\u003e"),
                          ("\u2028", "\\u2028"), ("\u2029", "\\u2029")):
        payload = payload.replace(char, escaped)
    return HTML.replace("__EVIDENCE__", payload)


def read_run(summary_path: Path, trace_path: Path | None = None,
             trial_id: str | None = None) -> tuple[dict, list[dict]]:
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    trials = summary.get("trials")
    if trials is not None:
        choices = [trial for trial in trials if trial_id is None or trial.get("id") == trial_id]
        if len(choices) != 1:
            raise ValueError("select exactly one run with --trial ID")
        summary = choices[0]
    elif trial_id is not None and summary.get("id") != trial_id:
        raise ValueError(f"unknown trial: {trial_id}")
    if trace_path is None:
        if not summary.get("trace_file"):
            raise ValueError("summary has no trace_file; provide --trace")
        trace_path = summary_path.parent / summary["trace_file"]
    opener = gzip.open if trace_path.suffix == ".gz" else open
    with opener(trace_path, "rt", encoding="utf-8") as stream:
        frames = [json.loads(line) for line in stream if line.strip()]
    return summary, frames


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", required=True, type=Path)
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--trial", help="select a single trial from a batch summary")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        summary, frames = read_run(args.summary, args.trace, args.trial)
        html = render_replay(summary, frames)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", encoding="utf-8", newline="\n") as stream:
            stream.write(html)
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
