"""Opt-in visible observer plus the current formal navigation, not legacy follow."""
from dataclasses import asdict
from datetime import datetime, timezone
import argparse
import hashlib
import json
import math
from pathlib import Path
import queue
import sys
import time
import traceback
import uuid
import webbrowser

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.world_model import Aabb
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver, RuntimeNavigationDriverState, remote_rejection_can_continue
from scripts.control_probe_core import append_jsonl, write_json_atomic
from scripts.r25_planning_information_runtime import _task
from scripts.visual_demo_host import VisualRuntimeHost, DemoStopped
from tools.current_navigation_demo.server import DemoState, route_points, start_server

PROFILE = BehaviorProfileV0()
ROBOT = 'MC2PFollower'
VIEWER = 'MC2PLeader'


def goal_at(position):
    x, y, z = position
    return GoalState(Aabb(x-.25,y-.08,z-.25,x+.25,y+.08,z+.25), GoalSupport.SOLID,
                     frozenset({MovementMode.WALK}), frozenset({'standing'}), .6)


class Demonstration:
    def __init__(self, host, state, directory):
        self.host, self.state, self.directory = host, state, directory
        self.runtime = host.follower
        self.profiles = NavigationSessionProfiles.load(ROOT/'config/motion-navigation')
        self.driver = self.session = None
        self.scene = state.catalog['flat']
        self.goal = self.scene['goal']
        self.case_count = 0
        self.started_tick = self.event_tick = None
        self.revision = 1
        self.auto_event = None
        self.case_id = 'preparation'

    def fixture(self, commands):
        # Console exists only on this freshly owned local TEST_ORACLE server.
        for command in commands:
            if any(c in command for c in '\r\n'):
                raise ValueError('fixture command must be a single line')
            self.host.server.stdin.write((command+'\n').encode())
        self.host.server.stdin.flush()
        append_jsonl(self.directory/'fixture-commands.jsonl', dict(commands=commands, case=self.case_id))

    def neutral(self, request=None):
        deadline = time.perf_counter_ns()+500_000_000
        result = self.runtime.step(_task(deadline), PROFILE, deadline, observation_request=request)
        if result.report.failure is not None:
            raise RuntimeError(result.report.failure)
        return result

    def camera(self):
        ox = self.scene['origin']
        high = max(self.scene['start'][1], self.scene['goal'][1])+6
        self.fixture((f'gamemode spectator {VIEWER}',
                      f'tp {VIEWER} {ox-8.5} {high} 6.5 -90 35'))

    def prepare(self, scene):
        self.retire('demo_change_scene')
        self.scene, self.goal = scene, scene['goal']
        self.case_count += 1
        self.case_id = f"demo-{self.case_count}-{scene['id']}"
        self.state.begin(scene)
        ox = scene['origin']
        self.fixture((f'forceload add {ox-16} -16 {ox+16} 16',
                      f'fill {ox-12} 88 -5 {ox+12} 108 18 minecraft:air replace',
                      f'fill {ox-12} 89 -5 {ox+12} 89 18 minecraft:stone replace',
                      'difficulty peaceful', 'time set noon',
                      'gamerule doDaylightCycle false', 'gamerule doWeatherCycle false',
                      'weather clear', f'gamemode survival {ROBOT}',
                      f'effect clear {ROBOT}'))
        self.fixture(tuple(f"setblock {p['position'][0]} {p['position'][1]} {p['position'][2]} {p['block']}"
                           for p in scene['blocks']))
        self.camera()
        low, high = min(scene['start'][1],scene['goal'][1]), max(scene['start'][1],scene['goal'][1])
        requested = tuple((x,y,z) for x in range(ox-4,ox+5)
                          for y in range(int(low)-2,int(high)+4) for z in range(-1,15))
        poses = ((ox-4.5,scene['start'][1],3.5,-90,35),
                 (ox+4.5,scene['goal'][1],9.5,90,35),
                 (ox-4.5,high,7.5,-90,-25),(ox+4.5,high,3.5,90,-25))
        if scene['id'] == 'gap':
            # Match the passed continuity fixture: observe the gap's lower
            # volume and jump clearance through the actual profile-4 sensor.
            poses = ((ox-1.5,100.,2.5,-45,45), (ox+1.5,100.,4.5,135,45),
                     (ox-1.5,100.,2.5,-45,-30), (ox+1.5,100.,4.5,135,-30))
        authored = {tuple(block['position']) for block in scene['blocks']}
        platforms = set()
        for x,y,z,yaw,pitch in poses:
            self.host.check_stop()
            if self.state.stop.is_set():
                raise DemoStopped('user_stop')
            p = (math.floor(x),int(y)-1,math.floor(z))
            if p not in authored:
                platforms.add(p)
                self.fixture((f'setblock {p[0]} {p[1]} {p[2]} minecraft:stone',))
            self.fixture((f'tp {ROBOT} {x} {y} {z} {yaw} {pitch}',))
            for offset in range(0,len(requested),128):
                self.neutral(ObservationRequestV3('navigation_v1',requested[offset:offset+128]))
        self.fixture(tuple(f'setblock {x} {y} {z} minecraft:air' for x,y,z in platforms))
        x,y,z = scene['start']
        self.fixture((f'tp {ROBOT} {x} {y} {z} 0 0',))
        for _ in range(4):
            self.neutral()
        actual = self.runtime.navigation_observation_adapter.latest_frame.body.position
        if math.dist(actual, scene['start']) > .15:
            raise RuntimeError(f'fixture start was not observed: {actual}')
        self.revision = 1
        self.state.update(phase='ready', ready=True, message='场景已准备，点击“开始本场”', goal=self.goal)
        self.sample()

    def play(self, scene):
        self.prepare(scene)
        self.session = NavigationSession(self.case_id, self.profiles,
            observation_adapter=self.runtime.navigation_observation_adapter)
        self.driver = RuntimeNavigationDriver(self.runtime,self.session)
        self.driver.start(self.case_id,1,goal_at(self.goal),time.perf_counter_ns())
        self.started_tick = self.runtime.navigation_observation_adapter.latest_frame.body.movement_tick_id
        self.auto_event = 'revise' if scene['id']=='revise' else 'cancel' if scene['id']=='cancel' else None
        self.state.update(phase='running',ready=True,message='当前正式导航正在执行',result=None)

    def sample(self):
        frame = self.runtime.navigation_observation_adapter.latest_frame
        body = frame.body
        diagnostics = None if self.session is None else self.session.diagnostics
        fd = None if self.driver is None else self.driver.last_frame_diagnostics
        movement = None if fd is None or fd.action_movement is None else asdict(fd.action_movement)
        route_id = None if diagnostics is None else diagnostics.route_id
        route = route_points(None if self.session is None else self.session.body_route_snapshot)
        row = dict(tick=body.movement_tick_id,received_at=time.time(),position=body.position,
            velocity=body.velocity_blocks_per_second,yaw=math.degrees(body.yaw_radians),
            on_ground=body.is_on_ground,pose=body.pose,health=body.health_points,
            state='idle' if self.driver is None else self.driver.state.value,
            reason='waiting_for_demo_request' if self.driver is None else self.driver.reason,
            action=None if diagnostics is None else diagnostics.action_kind,
            owners=[] if diagnostics is None else diagnostics.controller_ids,
            phase=None if diagnostics is None else diagnostics.controller_phase,
            route_id=route_id,route=route,goal=self.goal,movement=movement,
            source_bound=self.driver is not None and self.driver.source is not None)
        self.state.update(route=route,goal=self.goal,latest=row)
        # Keep a completed task's playback; idle samples do not displace it.
        if self.driver is not None or not self.state.frames:
            self.state.record(row)
            append_jsonl(self.directory/'navigation-frames.jsonl', dict(row,case=self.case_id))

    def revise(self):
        if self.driver is None or self.driver.state in {RuntimeNavigationDriverState.SUCCESS,RuntimeNavigationDriverState.FAILED,RuntimeNavigationDriverState.CANCELLED}:
            self.state.update(message='当前没有活动目标，请先开始一场')
            return
        self.revision += 1
        ox = self.scene['origin']
        self.goal = (ox-2.1,100.,11.5) if self.scene['id'] in {'flat','wall','revise','cancel','wall_limit'} else self.scene['goal']
        self.driver.replace_goal(self.case_id,self.revision,goal_at(self.goal),time.perf_counter_ns())
        append_jsonl(self.directory/'task-requests.jsonl',dict(case=self.case_id,action='revise',goal=self.goal,revision=self.revision))

    def cancel(self):
        if self.driver is not None and self.driver.source is not None:
            self.driver.release('demo_user_cancel')
            self.state.update(message='已请求取消，原控制者继续负责安全收尾')

    def retire(self, reason):
        if self.driver is None:
            return
        deadline = time.perf_counter_ns()+8_000_000_000
        while self.driver.source is not None and not self.driver.release(reason):
            if time.perf_counter_ns() >= deadline:
                raise RuntimeError('demo stop did not acquire real safe release evidence')
            self.driver.tick(PROFILE,min(deadline,self.host.deadline_ns,time.perf_counter_ns()+5_000_000_000))
            self.sample()
        self.session.close()
        self.driver = self.session = None

    def advance(self):
        if self.driver is None:
            self.neutral()
            self.sample()
            # No body owner is active. Still collect every client's input
            # sample on each response; reduce idle I/O, not active control.
            time.sleep(.15)
            return
        terminal = self.driver.state in {RuntimeNavigationDriverState.SUCCESS,RuntimeNavigationDriverState.FAILED,RuntimeNavigationDriverState.CANCELLED}
        if terminal:
            result = dict(state=self.driver.state.value,reason=self.driver.reason,task_success=self.driver.state==RuntimeNavigationDriverState.SUCCESS)
            self.state.update(phase='finished',message='本场已结束；结果按正式报告显示',result=result)
            append_jsonl(self.directory/'results.jsonl',dict(result,case=self.case_id))
            self.retire('demo_case_end')
            return
        tick = self.runtime.navigation_observation_adapter.latest_frame.body.movement_tick_id
        if self.auto_event is not None and tick-self.started_tick >= 16:
            action,self.auto_event = self.auto_event,None
            self.revise() if action=='revise' else self.cancel()
        if tick-self.started_tick > 400:
            self.cancel()
        if self.driver.source is None:
            self.sample()
            return
        result = self.driver.tick(PROFILE,min(self.host.deadline_ns,time.perf_counter_ns()+5_000_000_000))
        self.sample()
        handled_rejection = remote_rejection_can_continue(self.runtime, result)
        if result.report.failure is not None and not handled_rejection:
            raise RuntimeError(result.report.failure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--web-port',type=int,default=8768)
    parser.add_argument('--duration-seconds',type=int,default=1800)
    parser.add_argument('--no-browser',action='store_true')
    args = parser.parse_args()
    if not 60 <= args.duration_seconds <= 1800:
        parser.error('demo duration must be 60..1800 seconds')
    run_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'-'+uuid.uuid4().hex[:8]
    directory = ROOT/'artifacts/current-navigation-demo'/run_id
    directory.mkdir(parents=True,exist_ok=False)
    state = DemoState(stop_path=directory/'stop-request.json')
    state.update(run_id=run_id)
    server = start_server(state,args.web_port)
    url = f'http://127.0.0.1:{args.web_port}/'
    write_json_atomic(directory/'manifest.json',dict(run_id=run_id,url=url,seed=21001,
        scope='isolated visible demo; profile-4 observations and current formal RuntimeNavigationDriver',
        sources={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in (
            'mc2p/motion_nav/navigation_session.py','mc2p/motion_nav/known_map_planner.py',
            'mc2p/motion_nav/route_admission.py','mc2p/skills/navigation_session_driver.py',
            'scripts/navigation_current_demo.py','tools/current_navigation_demo/server.py',
            'tools/current_navigation_demo/web/app.js')}))
    write_json_atomic(ROOT/'artifacts/current-navigation-demo/current.json',dict(run_directory=str(directory),url=url,run_id=run_id))
    print(f'CURRENT_NAVIGATION_DEMO={url}\nDEMO_DIRECTORY={directory}',flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    host = VisualRuntimeHost(directory/'game',mode='manual',stop_path=directory/'stop-request.json',
        seed=21001,server_port=25598,follower_port=8141,leader_port=8142,
        requested_action_schema='mc2p.client_action.v3',
        deadline_ns=time.perf_counter_ns()+150_000_000_000)
    demo = None
    failure = None
    try:
        with host:
            host.deadline_ns = time.perf_counter_ns()+args.duration_seconds*1_000_000_000
            demo = Demonstration(host,state,directory)
            try:
                demo.prepare(state.catalog['flat'])
                write_json_atomic(directory/'ready.json',dict(url=url,window=host.window_proof,seed=21001))
                while time.perf_counter_ns()<host.deadline_ns and not state.stop.is_set():
                    host.check_stop()
                    try:
                        command = state.commands.get_nowait()
                    except queue.Empty:
                        command = None
                    if command is not None:
                        action = command['action']
                        if action=='play':demo.play(state.catalog[command['scene']])
                        elif action=='revise':demo.revise()
                        elif action=='cancel':demo.cancel()
                        elif action=='camera':demo.camera()
                    demo.advance()
            finally:
                # Keep the live Runtime and its owner until release is proved.
                demo.retire('demo_session_end')
    except DemoStopped as error:
        state.update(message=str(error))
    except Exception:
        failure = traceback.format_exc()
        (directory/'failure.txt').write_text(failure,'utf-8')
    finally:
        host.close()
        state.update(phase='closed',ready=False,message='演示已结束' if failure is None else '演示停止，保留失败记录',failure=failure)
        write_json_atomic(directory/'result.json',dict(failure=failure,cleanup_failures=host.cleanup_failures))
        server.shutdown()
        server.server_close()
    return int(failure is not None or bool(host.cleanup_failures))


if __name__=='__main__':
    raise SystemExit(main())
