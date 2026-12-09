"""Incremental prefixes match frozen full scans under current request rules."""
from dataclasses import asdict, replace
from collections import Counter
import random
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import WorldView
from tests.motion_nav.exploration_search_basis_reference import FullScanClient
from tests.motion_nav.test_exploration_search_client import (
    FakeWorker, WorldFixture, result_for, task_for,
)


class NoIterationTuple(tuple):
    def __iter__(self):
        raise AssertionError('unchanged frame scanned every route leg')


class NoIterationDict(dict):
    def __iter__(self):
        raise AssertionError('delta processing iterated every dependency cell')


def equivalent_view(client):
    return asdict(client.view)


def compare_client_replay(states, tasks, results, delay):
    """Run exactly the prior complete-result schedule against both clients."""
    class ReplayWorker(FakeWorker):
        def __init__(self):
            super().__init__()
            self.frame = 0
            self.due = None

        def submit(self, task, world, changed_cells=None):
            if not super().submit(task, world, changed_cells):
                return False
            result = replace(results[min(self.frame, len(results) - 1)],
                identity=task.identity, sequence=task.sequence, version=task.version,
                submitted_ns=task.submitted_ns, request_id=f'exploration-{task.sequence}')
            self.due = self.frame + delay, result
            return True

        def poll(self):
            if self.due is not None and self.frame >= self.due[0]:
                self.deliver(self.due[1])
                self.due = None
            return super().poll()

    clock = [0]
    workers = [ReplayWorker(), ReplayWorker()]
    clients = [cls(worker, clock_ns=lambda: clock[0]) for cls, worker in
               zip((FullScanClient, search.ExplorationSearchClient), workers)]
    differences = []
    frames = 0
    try:
        sequence = list(enumerate(states))
        sequence.extend((len(states) - 1, states[-1]) for _ in range(delay + 1))
        for frame, (index, state) in enumerate(sequence):
            clock[0] = (frame if frame < len(states) else frame + 1) * 50_000_000
            for worker in workers:
                worker.frame = frame
            for client in clients:
                client.observe(state['world'], tasks[index])
            frames += 1
            views = [equivalent_view(client) for client in clients]
            if views[0] != views[1] or clients[0].diagnostics != clients[1].diagnostics:
                differences.append(dict(frame=frame, tick=state['tick'], delay=delay,
                    fields=[field for field in views[0] if views[0][field] != views[1][field]],
                    old=views[0], new=views[1], diagnostics_equal=clients[0].diagnostics == clients[1].diagnostics))
        return dict(delay=delay, frames=frames, differences=differences,
                    submitted=clients[0].diagnostics['submitted'],
                    adopted=clients[0].diagnostics['adopted'],
                    rejected=clients[0].diagnostics['rejected'])
    finally:
        for client in clients:
            client.close()


def abstract_certificate(task, world, frame, seed):
    """A fixed-version fact certificate; movement is owned by other tests."""
    rng = random.Random(seed * 1000 + frame)
    count = rng.randint(5, 12)
    points = tuple(search.SearchPoint((index * 20., 0., 0.), (index, 0, 0, 0))
                   for index in range(count + 1))
    air = ('air', None)
    leg_cells = [{(4 + index, 0, 0)} for index in range(count)]
    # Repeated dependencies exercise unique group counts and reverse fan-out.
    for index in range(1, count):
        if rng.random() < .5:
            leg_cells[index].add((4 + index - 1, 0, 0))
    groups = []
    index = 0
    while index < count:
        end = min(count, index + rng.choice((1, 1, 2, 3)))
        if end - index > 1:
            groups.append(search.ProofGroup(index, end))
            union = set().union(*leg_cells[index:end])
            for member in range(index, end):
                leg_cells[member] = union
        index = end
    legs = []
    for index, cells in enumerate(leg_cells):
        real, synthetic = [], []
        for position in sorted(cells):
            value = search.fact_value(world.cell(position))
            (synthetic if value[0] == 'unknown' else real).append(
                search.SearchDependency(position, air if value[0] == 'unknown' else value))
        own_dependencies = tuple((*real, *synthetic))
        faces = tuple(search.SearchFace(point, own_dependencies,
            tuple(dep.position for dep in synthetic)) for point in points[index:index + 2])
        legs.append(search.SearchLeg(points[index], points[index + 1], points[index:index + 2],
                                     tuple(real), tuple(synthetic), faces))
    origin_real = (search.SearchDependency((0, -1, 0), search.fact_value(world.cell((0, -1, 0)))),)
    origin_position = (0, 1, 0)
    origin_synthetic = ((search.SearchDependency(origin_position, air),)
                        if frame % 7 == 0 and world.cell(origin_position).knowledge.value == 'unknown' else ())
    owners = {group.first_leg: group.end_leg for group in groups}
    boundary = 0
    while not origin_synthetic and boundary < len(legs):
        end = owners.get(boundary, boundary + 1)
        if any(leg.synthetic_dependencies for leg in legs[boundary:end]):
            break
        boundary = end
    return search.SearchResult(task.identity, task.sequence, task.version, 'complete',
        route=points, legs=tuple(legs), groups=tuple(groups),
        origin_real_dependencies=origin_real, origin_synthetic_dependencies=origin_synthetic,
        prefix_boundary=boundary, prefix_points=() if origin_synthetic else points[:boundary + 1],
        prefix_faces=() if origin_synthetic else tuple(face for leg in legs[:boundary] for face in leg.faces),
        start_missing=(origin_position,) if origin_synthetic else (),
        all_known=not origin_synthetic and boundary == len(legs),
        bounds=(-10, 300, -2, 3, -10, 10, False, 0),
        submitted_ns=task.submitted_ns, worker_started_ns=11, worker_finished_ns=12)


def random_client_sequence(seed, frames=160, coverage=None):
    fixture = WorldFixture()
    clock = [0]
    frame_number = [0]
    rng = random.Random(seed)
    task = task_for(fixture)

    class RandomWorker(FakeWorker):
        def __init__(self):
            super().__init__()
            self.due = None

        def submit(self, task, world, changed_cells=None):
            if not super().submit(task, world, changed_cells):
                return False
            certificate = abstract_certificate(task, world, frame_number[0], seed)
            self.due = frame_number[0] + (seed + frame_number[0]) % 5, certificate
            return True

        def poll(self):
            if self.due is not None and frame_number[0] >= self.due[0]:
                self.deliver(self.due[1])
                self.due = None
            return super().poll()

    workers = [RandomWorker(), RandomWorker()]
    clients = [cls(worker, clock_ns=lambda: clock[0]) for cls, worker in
               zip((FullScanClient, search.ExplorationSearchClient), workers)]
    events = []
    coverage = coverage if coverage is not None else Counter()
    try:
        for frame in range(frames):
            clock[0] = (frame + 1) * 50_000_000
            frame_number[0] = frame
            position = (rng.randrange(4, 16), 0, 0)
            event = rng.randrange(10)
            if event == 7:
                position = (0, 1, 0)
            elif event >= 8:
                position = (90, 0, 90)
            previous = fixture.facts.get(position)
            was_confirmed = position in clients[0]._confirmed
            previous_boundary = clients[0].view.prefix_boundary
            previous_sequence = clients[0].view.sequence
            previous_route = clients[0]._route
            previous_adopted = clients[0].diagnostics['adopted']
            was_inflight = clients[0].inflight is not None
            future_synthetic = (previous_route is not None and any(
                index > previous_boundary and any(d.position == position for d in leg.synthetic_dependencies)
                for index, leg in enumerate(previous_route.legs)))
            synthetic_cell = previous_route is not None and any(
                dependency.position == position
                for dependency in (*previous_route.origin_synthetic_dependencies,
                    *(d for leg in previous_route.legs for d in leg.synthetic_dependencies)))
            previously_valid_suffix = clients[0].view.suffix_valid
            if event < 3:
                fixture.put(position, 'air')
            elif event < 5:
                fixture.put(position, 'block')
            elif event < 7:
                fixture.put(position, 'unknown')
            elif event == 7:
                fixture.put(position, rng.choice(('air', 'unknown', 'block')))
            elif event == 8 and frame % 17 == 0:
                task = replace(task, identity=replace(task.identity, goal=('goal', frame)))
            else:
                fixture.put(position, rng.choice(('air', 'block', 'unknown')))
            current = fixture.facts.get(position)
            before_fact = None if previous is None else search.fact_value(previous)
            after_fact = None if current is None else search.fact_value(current)
            if before_fact != after_fact:
                if was_inflight:
                    coverage['inflight_fact_change'] += 1
                if was_confirmed:
                    coverage['confirmed_forgotten' if current is None else 'confirmed_overwritten'] += 1
                if before_fact is None and after_fact == ('air', None) and synthetic_cell:
                    coverage['confirmed_air'] += 1
            if frame % 19 == 1:
                for client in clients:
                    client.route_rejected('route_advice_not_attachable')
            if frame % 31 == 1:
                for client in clients:
                    client.body_displaced()
            task = replace(task, body=SimpleNamespace(position=(frame * .2, 0., 0.)))
            views = [asdict(client.observe(fixture.world(), task)) for client in clients]
            events.append((frame, position, event))
            if (future_synthetic and previously_valid_suffix and before_fact is None
                    and after_fact == ('air', None) and views[0]['sequence'] == previous_sequence
                    and views[0]['prefix_boundary'] == previous_boundary):
                coverage['out_of_order_confirmation'] += 1
            if clients[0].diagnostics['adopted'] > previous_adopted and not views[0]['suffix_valid']:
                coverage['stale_suffix_adopted_prefix'] += 1
            if previous_sequence == views[0]['sequence'] and views[0]['prefix_boundary'] < previous_boundary:
                coverage['prefix_retreat'] += 1
            if (previous_route is not None and previous_sequence == views[0]['sequence']
                    and any(previous_boundary <= g.first_leg < g.end_leg <= views[0]['prefix_boundary']
                            for g in previous_route.groups)):
                coverage['atomic_group_advance'] += 1
            if views[0] != views[1] or clients[0].diagnostics != clients[1].diagnostics:
                return dict(seed=seed, frame=frame, events=events,
                    fields=[name for name in views[0] if views[0][name] != views[1][name]],
                    old=views[0], new=views[1], diagnostics_equal=clients[0].diagnostics == clients[1].diagnostics,
                    old_diagnostics=clients[0].diagnostics, new_diagnostics=clients[1].diagnostics)
        return None
    finally:
        for client in clients:
            client.close()


class ExplorationSearchDeltaTests(unittest.TestCase):
    def test_random_multiframe_matches_frozen_full_scan_reference(self):
        coverage = Counter()
        for seed in range(32):
            with self.subTest(seed=seed):
                self.assertIsNone(random_client_sequence(seed, coverage=coverage))
        for category in ('inflight_fact_change', 'confirmed_forgotten', 'confirmed_overwritten',
                         'out_of_order_confirmation', 'stale_suffix_adopted_prefix',
                         'prefix_retreat', 'atomic_group_advance'):
            self.assertGreater(coverage[category], 0, category)

    def test_admission_reads_only_facts_changed_since_submission(self):
        fixture = WorldFixture()
        fixture.put((25, 0, 0), 'air').put((45, 0, 0), 'air')
        worker = FakeWorker()
        task = task_for(fixture)
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(fixture.world(), task)
        worker.deliver(result_for(worker.submitted[-1], fixture, known=True, prefix=3))
        reads = []
        native = WorldView.cell
        def record(world, position):
            reads.append(position)
            return native(world, position)
        with patch.object(WorldView, 'cell', record):
            view = client.observe(fixture.world(), task)
        self.assertTrue(view.all_known)
        self.assertEqual(reads, [])

    def test_unchanged_frame_does_not_iterate_all_legs(self):
        fixture = WorldFixture()
        worker = FakeWorker()
        task = task_for(fixture)
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(fixture.world(), task)
        worker.deliver(result_for(worker.submitted[-1], fixture))
        client.observe(fixture.world(), task)
        client._route = replace(client._route, legs=NoIterationTuple(client._route.legs))
        view = client.observe(fixture.world(), task)
        self.assertEqual(view.prefix_boundary, 1)

    def test_unrelated_change_does_not_iterate_dependency_dictionary(self):
        fixture = WorldFixture()
        worker = FakeWorker()
        task = task_for(fixture)
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(fixture.world(), task)
        worker.deliver(result_for(worker.submitted[-1], fixture))
        client.observe(fixture.world(), task)
        client._dependencies = NoIterationDict(client._dependencies)
        fixture.put((90, 0, 90), 'air')
        self.assertEqual(client.observe(fixture.world(), task).prefix_boundary, 1)


if __name__ == '__main__':
    unittest.main()
