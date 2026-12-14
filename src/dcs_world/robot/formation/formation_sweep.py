"""Decentralized formation sweep: the state machine each member runs.

There is no leader, and Mission Control is not involved once the task is
sent. Every member gets the same area and member list and decides on its own,
from the state messages its peers publish, where to fly next:

- Geometry (see sweep_plan): line-abreast, one member per intersection row.
  With n active members a strip is the next n rows, and the member of rank s
  sweeps row strip_start + s. Strips alternate direction (snake order). A
  last strip with fewer rows than members goes to the highest ranks.
- Gate: a member moves on to waypoint j of its row only once every active
  peer in the strip has reached waypoint j-1. Otherwise it holds at its
  current intersection. Waypoint 0 of the first strip has no gate, so members
  that deploy early fly to their start and wait there (assembly).
- Speed matching: while flying a row, a member ahead of the slowest active
  peer is slowed down (speed_scale).
- Strip barrier: a member starts the next strip only once every active peer
  has finished the current one and reports the same set of active members.
  Each member then computes the next strip from that set, so all members get
  the same split.
- Dropout: a member that publishes LEFT or DONE, that is silent for
  peer_timeout, or that is never heard within assembly_timeout is no longer
  active. Each state message carries the sender's active set, and a member
  missing from a peer's set is dropped too, so all members converge on the
  same set. Dropping is permanent. The remaining members recompute the split
  at the next strip; only the rest of the dropped member's row is missed. A
  member that finds itself dropped by a peer leaves the formation.

This class does no I/O. The drone feeds it peer messages and its pose, and
publishes state_message().
"""

from dataclasses import dataclass

from dcs_world.communication.messages import (
    FormationMemberState,
    FormationStateMessage,
)
from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry import Pose
from dcs_world.world.map import MapConfig

from .sweep_plan import (
    Area,
    area_columns,
    area_rows,
    row_waypoints,
    sort_members,
    strip_row,
)


@dataclass
class FormationConfig:
    """Formation sweep parameters (config/formation_config.yaml)."""

    # A peer not heard from for this long (s) is no longer waited for.
    peer_timeout: float = 5.0

    # A member never heard from at all is dropped this long (s) after the
    # task was accepted. Must cover the staggered deployment of all members.
    assembly_timeout: float = 180.0

    # Period (s) of the state messages.
    state_period: float = 0.2

    # Speed matching: speed scale = 1 - speed_gain * lead / spacing, at
    # least min_speed_scale.
    speed_gain: float = 1.0
    min_speed_scale: float = 0.4

    # Mission Control deploys the next member only once every member
    # already deployed is at least pad_clearance (m, horizontal) from the
    # deployment point, or after pad_clear_timeout (s).
    pad_clearance: float = 0.6
    pad_clear_timeout: float = 30.0

    # Mission Control's battery estimate: route length x consumption x
    # energy_margin + battery_reserve. Covers going around obstacles and hops.
    energy_margin: float = 1.3


class _Action:
    def __init__(self, name: str):
        self.name = name

    def __repr__(self) -> str:
        return self.name


HOLD = _Action("HOLD")
FINISHED = _Action("FINISHED")


@dataclass
class _Peer:
    strip: int = 0
    waypoint: int = -1
    progress: float = 0.0
    active: frozenset[str] = frozenset()
    last_heard: float = 0.0


class FormationSweep:
    """One member's view of a formation sweep."""

    def __init__(
        self,
        task_id: str,
        own_id: str,
        members: list[str],
        area: Area,
        altitude: float,
        now: float,
        map_config: MapConfig | None = None,
        config: FormationConfig | None = None,
    ):
        self.task_id = task_id
        self.own_id = own_id
        self.members = sort_members(members)

        if own_id not in self.members:
            raise ValueError(f"{own_id} is not a member of the formation.")

        self.area = tuple(area)
        self.altitude = altitude

        self.map_config = map_config or ConfigLoader.load(
            "map_config.yaml", MapConfig
        )
        self.config = config or ConfigLoader.load(
            "formation_config.yaml", FormationConfig
        )

        self.rows = area_rows(self.area, self.map_config)
        self.columns = area_columns(self.area, self.map_config)

        if not self.rows or not self.columns:
            raise ValueError("The area contains no road intersections.")

        self.start_time = now

        self.peers: dict[str, _Peer] = {}
        self.active: set[str] = set(self.members)

        self.state = FormationMemberState.ACTIVE
        self.excluded = False  # dropped by the peers (see on_peer_state)

        # Current strip.
        self.strip = 0
        self.strip_start = 0
        self.strip_size = 0   # members the current strip was split between
        self.rank: int | None = None
        self.waypoints: list[Pose] = []
        self.reached = -1

        self._assign_strip()

    # * ========================================================
    # * PEERS
    # * ========================================================

    def on_peer_state(self, msg: FormationStateMessage, now: float) -> None:
        """Take in a state message from another member."""

        if msg.task_id != self.task_id or msg.id == self.own_id:
            return

        if msg.id not in self.members:
            return

        if msg.state != FormationMemberState.ACTIVE:
            self.active.discard(msg.id)
            self.peers.pop(msg.id, None)
            return

        if msg.id not in self.active:
            return  # dropped for good

        peer_active = frozenset(msg.active)

        # Gossip: a member the peer has dropped is dropped here too.
        for member in list(self.active):
            if member != msg.id and member not in peer_active:
                if member == self.own_id:
                    self.excluded = True
                else:
                    self.active.discard(member)
                    self.peers.pop(member, None)

        self.peers[msg.id] = _Peer(
            strip=msg.strip,
            waypoint=msg.waypoint,
            progress=msg.progress,
            active=peer_active,
            last_heard=now,
        )

    def _expire_peers(self, now: float) -> None:
        for member in list(self.active):
            if member == self.own_id:
                continue

            peer = self.peers.get(member)

            if peer is None:
                silent = now - self.start_time > self.config.assembly_timeout
            else:
                silent = now - peer.last_heard > self.config.peer_timeout

            if silent:
                self.active.discard(member)
                self.peers.pop(member, None)

    @property
    def active_peers(self) -> list[str]:
        return [member for member in self.active if member != self.own_id]

    # * ========================================================
    # * STRIPS
    # * ========================================================

    def _assign_strip(self) -> None:
        """Work out this member's row in the current strip, if any."""

        order = sort_members(list(self.active))
        rank = order.index(self.own_id)
        self.strip_size = len(order)
        row_index = strip_row(self.strip_start, len(order), rank, len(self.rows))

        self.reached = -1

        if row_index is None:
            self.rank = None
            self.waypoints = []
            return

        self.rank = rank
        self.waypoints = row_waypoints(
            self.rows[row_index], self.columns, self.strip, self.altitude
        )

    @property
    def row_y(self) -> float | None:
        return self.waypoints[0].y if self.waypoints else None

    def _peer_finished_strip(self, peer: _Peer) -> bool:
        if peer.strip > self.strip:
            return True

        return (
            peer.strip == self.strip
            and peer.waypoint >= len(self.columns) - 1
        )

    def _barrier_open(self) -> bool:
        for member in self.active_peers:
            peer = self.peers.get(member)

            if peer is None or not self._peer_finished_strip(peer):
                return False

            # Peers still in this strip must agree on who is active, so that
            # everyone computes the same next strip. A peer already in the
            # next strip has passed the barrier.
            if peer.strip == self.strip and set(peer.active) != self.active:
                return False

        return True

    def _gate_open(self, index: int) -> bool:
        """Whether every active peer has reached waypoint index - 1."""

        for member in self.active_peers:
            peer = self.peers.get(member)

            if peer is None:
                return False

            if peer.strip > self.strip:
                continue

            if peer.strip < self.strip or peer.waypoint < index - 1:
                return False

        return True

    # * ========================================================
    # * STEPPING
    # * ========================================================

    def step(self, now: float) -> Pose | _Action:
        """Return the waypoint to fly to, HOLD or FINISHED."""

        self._expire_peers(now)

        if self.excluded and self.state == FormationMemberState.ACTIVE:
            self.state = FormationMemberState.LEFT

        if self.state != FormationMemberState.ACTIVE:
            return FINISHED

        for _ in range(2):
            if self.rank is None:
                self.state = FormationMemberState.DONE
                return FINISHED

            index = self.reached + 1

            if index < len(self.waypoints):
                if index == 0 or self._gate_open(index):
                    return self.waypoints[index]

                return HOLD

            # End of the row: wait for the others, then the next strip.
            if not self._barrier_open():
                return HOLD

            # Rows of a member that dropped out during the strip are not
            # handed out again: the split moves past all rows of the strip.
            self.strip_start += self.strip_size
            self.strip += 1
            self._assign_strip()

        return HOLD

    def mark_reached(self) -> None:
        """The waypoint returned by step() has been reached."""

        self.reached = min(self.reached + 1, len(self.waypoints) - 1)

    def leave(self) -> None:
        """Drop out of the formation (the next state message says LEFT)."""

        if self.state == FormationMemberState.ACTIVE:
            self.state = FormationMemberState.LEFT

    # * ========================================================
    # * FORMATION KEEPING
    # * ========================================================

    def progress(self, pose: Pose) -> float:
        """Distance along the current row, from its first waypoint."""

        if not self.waypoints or self.reached < 0:
            return 0.0

        start = self.waypoints[0].x
        length = abs(self.waypoints[-1].x - start)

        return max(0.0, min(length, abs(pose.x - start)))

    def speed_scale(self, pose: Pose) -> float:
        """Horizontal speed factor that keeps this member level with the rest."""

        if self.reached < 0:
            return 1.0  # assembling or changing strips: the gate does the work

        progresses = [
            peer.progress
            for member in self.active_peers
            if (peer := self.peers.get(member)) is not None
            and peer.strip == self.strip
        ]

        if not progresses:
            return 1.0

        lead = self.progress(pose) - min(progresses)

        if lead <= 0.0:
            return 1.0

        scale = 1.0 - self.config.speed_gain * lead / self.map_config.spacing

        return max(self.config.min_speed_scale, min(1.0, scale))

    def state_message(self, pose: Pose) -> FormationStateMessage:
        return FormationStateMessage(
            task_id=self.task_id,
            id=self.own_id,
            strip=self.strip,
            waypoint=self.reached,
            progress=self.progress(pose),
            state=self.state,
            active=sort_members(list(self.active)),
        )
