"""Snapshot query reuse must preserve facts, expiry, and hostile graph checks."""
import pickle
import unittest
from dataclasses import dataclass

from mc2p.contracts.common import ContractViolation
from mc2p.contracts.motion_activation import require_immutable_graph, validate_frozen_value
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.world_model import (
    Aabb, ObservationStamp, WorldKnowledge, WorldSessionId, WorldView,
    CellKnowledge,
)


@dataclass(frozen=True, slots=True)
class Leaf:
    value: float


@dataclass(frozen=True, slots=True)
class Pair:
    left: object
    right: object


class EquivalentQueryTests(unittest.TestCase):
    def test_unknown_snapshot_queries_survive_pickle_without_becoming_air(self):
        view = WorldView.detached(WorldSessionId('t129'), 0, 0, {})
        world = PhysicsWorldView(view, JAVA_1_21_RULESET)
        body = Aabb(.2, 64., .2, .8, 65.8, .8)
        expected = world.shapes_for_sweep(body, (0., 0., 0.))
        self.assertTrue(expected.missing_cells)
        self.assertEqual(world.shapes_for_sweep(body, (0., 0., 0.)), expected)
        restored = pickle.loads(pickle.dumps(world))
        self.assertEqual(restored.shapes_for_sweep(body, (0., 0., 0.)), expected)
        self.assertEqual(restored.support(body), world.support(body))
        # bool compares and hashes like int, but is not a legal cell coordinate.
        world.cell((0, 0, 0))
        world.collision_boxes((0, 0, 0))
        for query in (world.cell, world.collision_boxes):
            with self.assertRaises(ContractViolation):
                query((False, 0, 0))

    def test_shared_graph_is_rechecked_on_each_validation(self):
        leaf = Leaf(1.)
        pair = Pair(leaf, leaf)
        validate_frozen_value(pair)
        object.__setattr__(leaf, 'value', float('nan'))
        with self.assertRaisesRegex(ContractViolation, 'nonfinite'):
            validate_frozen_value(pair)

    def test_owned_live_cache_rejects_evidence_refresh_in_every_query(self):
        session = WorldSessionId('t129')
        known = WorldKnowledge(session)
        stamp = ObservationStamp(session, 1, 1, 't129-clock', 1)
        known.confirm_air(stamp, ((0, 63, 0), (0, 64, 0), (0, 65, 0)))
        world = PhysicsWorldView(known.view(), JAVA_1_21_RULESET)
        body = Aabb(.2, 64., .2, .8, 65.8, .8)
        queries = (lambda: world.cell((0, 64, 0)),
                   lambda: world.collision_boxes((0, 64, 0)),
                   lambda: world.support(body),
                   lambda: world.shapes_for_sweep(body, (0., 0., 0.)),
                   lambda: world.shapes_for_sweep(body, (.1, 0., 0.)))
        for query in queries:
            query()
        # An unrelated section can advance without expiring these queries.
        known.confirm_air(ObservationStamp(session, 2, 2, 't129-clock', 2), ((40, 64, 0),))
        for query in queries:
            query()
        known.confirm_air(ObservationStamp(session, 3, 3, 't129-clock', 3),
                          ((0, 63, 0), (0, 64, 0)))
        for query in queries:
            with self.assertRaisesRegex(ContractViolation, 'expired'):
                query()

    def test_warm_type_metadata_does_not_skip_wrong_field_type(self):
        validate_frozen_value(Leaf(1.))
        with self.assertRaisesRegex(ContractViolation, 'declared contract type'):
            validate_frozen_value(Leaf('wrong'))

    def test_warm_validation_does_not_trust_a_modified_project_enum(self):
        node = Pair(CellKnowledge.AIR, CellKnowledge.AIR)
        validate_frozen_value(node)
        object.__setattr__(CellKnowledge.AIR, 'hidden', [])
        try:
            with self.assertRaisesRegex(ContractViolation, 'nonstandard member storage'):
                validate_frozen_value(node)
        finally:
            object.__delattr__(CellKnowledge.AIR, 'hidden')

    def test_shadowed_base_slot_is_still_checked(self):
        @dataclass(frozen=True, slots=True)
        class Base:
            value: object

        @dataclass(frozen=True)
        class Child(Base):
            pass

        # Writable dictionaries remain forbidden even for frozen subclasses.
        with self.assertRaises(ContractViolation):
            require_immutable_graph(Child(1))

        @dataclass(frozen=True)
        class Shadow(Base):
            __slots__ = ('value',)

        shadow = Shadow(())
        Base.value.__set__(shadow, [])
        with self.assertRaisesRegex(ContractViolation, 'mutable container'):
            require_immutable_graph(shadow)

        @dataclass(frozen=True)
        class Extra(Base):
            __slots__ = ('hidden',)

        with self.assertRaisesRegex(ContractViolation, 'nonfield instance slot'):
            require_immutable_graph(Extra(()))

        instance = Base(())
        object.__setattr__(instance, 'value', instance)
        with self.assertRaisesRegex(ContractViolation, 'cycle'):
            require_immutable_graph(instance)


if __name__ == '__main__':
    unittest.main()
