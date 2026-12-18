"""Event-driven queue model. No ROS commands or live inventory writes.

An eventual motion adapter must validate each proposal against the other arm's
active trajectory, then supply physical completion evidence. Zone locks alone
are not a robot collision check.
"""
import copy
from functools import wraps
import threading
import uuid
from dataclasses import asdict, dataclass
from .inventory import Inventory


class PipelineError(ValueError):
    pass


@dataclass(frozen=True)
class Proposal:
    revision: int
    arm: str
    stage: str
    task_id: str | None
    object_id: str | None


@dataclass(frozen=True)
class Active:
    session_id: str
    token: int
    proposal: Proposal


EVIDENCE = {
    'pick_source': {'grasp_verified', 'lift_verified'},
    'place_table': {'support_verified', 'release_verified', 'shared_zone_clear'},
    'pick_table': {'grasp_verified', 'lift_verified', 'shared_zone_clear'},
    'place_target': {'support_verified', 'release_verified', 'retreat_verified'},
    'park': {'park_verified'},
}
SHARED = {'place_table', 'pick_table'}


def serialized(method):
    @wraps(method)
    def call(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    return call


class Pipeline:
    def __init__(self, inventory):
        self._lock = threading.RLock()
        self.session_id = uuid.uuid4().hex
        data = Inventory(inventory).data
        if data['needs_reconciliation'] or any(t['status'] == 'running' for t in data['tasks']):
            raise PipelineError('Physical reconciliation required before creating a queue.')
        self.source_revision = data['revision']
        self.objects = copy.deepcopy(data['objects'])
        self.cells = copy.deepcopy(data['cells'])
        self.tasks = {t['id']: dict(t, phase='source') for t in data['tasks'] if t['status'] == 'prepared'}
        self.order = tuple(self.tasks)
        self.active = {}
        self.table = None  # task id; remains occupied until pickup AND zone exit are verified
        self.held = {'left': None, 'right': None}
        self.shared_owner = None
        self.parked = set() if self.order else {'left', 'right'}
        self.revision = 0
        self.serial = 0
        self.fault = None
        self.events = []

    @property
    @serialized
    def done(self):
        return not self.fault and all(t['phase'] == 'target' for t in self.tasks.values()) and len(self.parked) == 2

    @serialized
    def proposals(self):
        if self.fault or self.done:
            return ()
        result = []
        def add(arm, stage, task_id=None):
            obj = self.tasks[task_id]['object_id'] if task_id else None
            result.append(Proposal(self.revision, arm, stage, task_id, obj))
        if all(t['phase'] == 'target' for t in self.tasks.values()):
            for arm in ('left', 'right'):
                if arm not in self.active and arm not in self.parked:
                    add(arm, 'park')
            return tuple(result)
        if 'right' not in self.active:
            if self.held['right']:
                add('right', 'place_target', self.held['right'])
            elif self.table and self.shared_owner is None:
                add('right', 'pick_table', self.table)
        if 'left' not in self.active:
            if self.held['left']:
                if self.table is None and self.shared_owner is None:
                    add('left', 'place_table', self.held['left'])
            else:
                task_id = next((i for i in self.order if self.tasks[i]['phase'] == 'source'), None)
                if task_id:
                    add('left', 'pick_source', task_id)
        return tuple(result)

    @serialized
    def start(self, proposal, motion_check=None):
        """Reserve an action only after an external check of this exact snapshot.

        motion_check(snapshot, proposal) must include active robot motion, held
        objects, environment and trajectory timing. This module cannot do that
        check and never sends an action to a robot. No check means no start.
        """
        if proposal not in self.proposals():
            raise PipelineError('Stale or unavailable action proposal.')
        if not callable(motion_check):
            raise PipelineError('A motion check is required; no robot adapter is connected.')
        revision = self.revision
        approved = motion_check(self.snapshot(), proposal)
        if self.revision != revision or approved is not True:
            raise PipelineError('Motion check rejected or queue changed during approval.')
        self.serial += 1
        action = Active(self.session_id, self.serial, proposal)
        self.active[proposal.arm] = action
        if proposal.stage in SHARED:
            self.shared_owner = proposal.arm
        if proposal.task_id:
            self.tasks[proposal.task_id]['status'] = 'running'
        self.revision += 1
        self.events.append({'event': 'start', **asdict(action)})
        return action

    @serialized
    def complete(self, action, evidence):
        if self.fault or self.active.get(action.proposal.arm) != action:
            raise PipelineError('Unknown, stale or already completed action.')
        required = EVIDENCE[action.proposal.stage]
        if not isinstance(evidence, dict) or any(evidence.get(k) is not True for k in required):
            self.fail(action, 'Missing physical completion evidence')
            raise PipelineError('Queue halted: physical completion was not verified.')
        arm, stage, task_id = action.proposal.arm, action.proposal.stage, action.proposal.task_id
        task = self.tasks.get(task_id)
        if stage == 'pick_source':
            self.cells[task['source']] = {'state': 'empty', 'object_id': None}
            self.held[arm] = task_id
            task['phase'] = 'left'
        elif stage == 'place_table':
            self.table = task_id
            self.held['left'] = None
            task['phase'] = 'table'
        elif stage == 'pick_table':
            self.table = None
            self.held['right'] = task_id
            task['phase'] = 'right'
        elif stage == 'place_target':
            self.cells[task['target']] = {'state': 'occupied', 'object_id': task['object_id']}
            self.held['right'] = None
            task.update(phase='target', status='succeeded')
        elif stage == 'park':
            self.parked.add(arm)
        if stage in SHARED:
            self.shared_owner = None
        del self.active[arm]
        self.revision += 1
        self.events.append({'event': 'complete', **asdict(action), 'evidence': dict(evidence)})

    @serialized
    def fail(self, action, reason):
        if self.fault or self.active.get(action.proposal.arm) != action:
            raise PipelineError('Cannot fail an inactive action.')
        self.fault = {'reason': str(reason), 'failed_token': action.token,
                      'stop_required': sorted(self.active), 'needs_reconciliation': True}
        # Both arms may still be moving. Keep active tokens for stop handling,
        # and do not infer final object locations from an incomplete movement.
        for task in self.tasks.values():
            if task['status'] == 'running':
                task.update(phase='unknown', status='failed')
                for cell in (task['source'], task['target']):
                    self.cells[cell] = {'state': 'unknown', 'object_id': None}
        self.revision += 1
        self.events.append({'event': 'halt', 'fault': copy.deepcopy(self.fault)})

    @serialized
    def snapshot(self):
        return copy.deepcopy({'pipeline_schema_version': 1, 'revision': self.revision,
                              'session_id': self.session_id,
                              'source_inventory_revision': self.source_revision,
                              'objects': self.objects,
                              'cells': self.cells, 'tasks': list(self.tasks.values()),
                              'active': {a: asdict(t) for a, t in self.active.items()},
                              'table': self.table, 'held': self.held,
                              'shared_owner': self.shared_owner, 'parked': sorted(self.parked),
                              'fault': self.fault, 'done': self.done})


def logical_replay(inventory):
    """Explicit logical example, NOT physical evidence or trajectory validation."""
    queue = Pipeline(inventory)
    overlap = False
    while not queue.done:
        # Re-query after every start: a proposal belongs to one queue revision.
        while queue.proposals():
            queue.start(queue.proposals()[0], lambda _snapshot, _proposal: True)
        overlap |= len(queue.active) == 2 and all(a.proposal.stage != 'park' for a in queue.active.values())
        actions = list(queue.active.values())
        if not actions:
            raise PipelineError('Queue deadlock in logical replay.')
        for action in actions:
            queue.complete(action, dict.fromkeys(EVIDENCE[action.proposal.stage], True))
    return {'kind': 'logical_replay_only', 'motion_connected': False,
            'physical_transfer_validated': False, 'overlap_in_logical_schedule': overlap,
            'task_count': len(queue.tasks), 'events': queue.events, 'final': queue.snapshot()}
