"""Strict Runtime transport fixture shared by current recovery tests."""
from dataclasses import replace
from mc2p.contracts.action_v1 import ActionSnapshotV1
from mc2p.contracts.action_receipt import ClientBehaviorReceiptV2
from mc2p.contracts.reset import ResetResultV0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.runtime.backend_v1 import BackendStepResultV1
from tests.follow_v3_fixtures import follow_snapshot, player_value, observed_block
from tests.test_action_receipt import receipt_value


class FollowBackend:
    """Strict transport-boundary double; it does not simulate Minecraft movement."""
    action_schema_version = "mc2p.action-snapshot.v1"
    observation_schema_version = "mc2p.client_observation.v3"

    def __init__(self, clock):
        self.clock = clock
        self.sequence = 0
        self.actions = []
        self.requests = []
        self.closed = False
        self.receipt_changes = {}
        self.error = None

    def observation(self):
        floors = [(x, 63, z) for x in range(-1, 2) for z in range(-1, 7)]
        return follow_snapshot(sequence=self.sequence, received=self.clock[0], position=(.5, 64, .5),
            entities=[player_value(relative=(0, 0, 4))],
            blocks=[observed_block(block) for block in floors])

    def reset(self, request):
        return ResetResultV0(request.request_id, request.episode_id, True, self.observation())

    def step(self, action, deadline, *, observation_request=None):
        if type(observation_request) is not ObservationRequestV3: raise AssertionError('missing V3 request')
        if observation_request.field_profile!='navigation_v1': raise AssertionError('not a navigation request')
        self.requests.append(observation_request)
        if type(action) is not ActionSnapshotV1: raise AssertionError("wrong action boundary")
        self.actions.append(action)
        if self.error: raise self.error
        self.sequence += 1
        self.clock[0] += 1_000_000
        obs = replace(self.observation(), request_sequence_id=action.request_sequence_id)
        receipt = receipt_value(episode_id=action.episode_id, request_sequence_id=action.request_sequence_id,
                                generation_id=self.sequence,world_tick=obs.world_time_ticks.value)
        receipt.update(self.receipt_changes)
        return BackendStepResultV1(obs, 0, False, False, ClientBehaviorReceiptV2.from_mapping(receipt))

    def close(self): self.closed = True
