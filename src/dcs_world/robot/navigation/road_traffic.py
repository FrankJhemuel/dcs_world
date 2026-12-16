"""Right of way between ground robots, without a central coordinator.

A street is too narrow for two robots, so every road and intersection is
used by one robot at a time. A robot asks for what it needs next (want) and
gets it (held) once it has asked for SETTLE seconds and no other robot holds
it or, with a lower rank, asks for it too. SETTLE gives two robots asking at
the same moment time to hear of each other.

Who comes first can change at any moment, and the robots hear of it at
different times. So a robot waits for CONFIRM seconds before it uses what it
got: if another one got it too, both let go and ask again.

In a jam one robot goes first (urgent, first()). The others stay off its
route or clear it; the navigator does the driving.
"""

from dcs_world.communication.messages import GroundRobotStateMessage


def rank(robot_id: str) -> tuple[int, str]:
    """ground_robot_2 comes before ground_robot_10."""
    return (len(robot_id), robot_id)


class RoadTraffic:

    SETTLE = 0.6    # s; several state message periods
    CONFIRM = 0.45  # s; more than two state message periods
    SILENT = 3.0    # s without a message until a robot can't go first

    def __init__(self, robot_id: str):
        self.id = robot_id
        self.held: set[str] = set()
        self.want: set[str] = set()
        self._since = 0.0
        self.peers: dict[str, GroundRobotStateMessage] = {}
        self._heard: dict[str, float] = {}

        self.now = 0.0      # set by the navigator every step

        # Got, but not confirmed yet, and when it will be.
        self._granted: set[str] = set()
        self._confirm_at = 0.0

        # Shared with the others, see GroundRobotStateMessage.
        self.urgent = 0
        self.clearing = False
        self.push: list[str] = []

        self._last_class = 2

    def on_peer(self, msg: GroundRobotStateMessage) -> None:
        if msg.id != self.id:
            self.peers[msg.id] = msg
            self._heard[msg.id] = self.now

    # ------------------------------------------------------
    # WHO GOES FIRST
    # ------------------------------------------------------

    def _live_peers(self) -> list[GroundRobotStateMessage]:
        return [
            peer for peer in self.peers.values()
            if self.now - self._heard[peer.id] < self.SILENT
        ]

    def first(self) -> GroundRobotStateMessage | None:
        """The other robot that goes first. None if there is none, or if it
        is this one."""

        best = min(
            (peer for peer in self._live_peers() if peer.urgent),
            key=lambda peer: (-peer.urgent, rank(peer.id)),
            default=None,
        )

        if best is not None and self.urgent and (
            (-self.urgent, rank(self.id)) < (-best.urgent, rank(best.id))
        ):
            return None

        return best

    @property
    def is_first(self) -> bool:
        return self.urgent > 0 and self.first() is None

    def pushed_by(self, node: str) -> list[str]:
        """The way on which a robot at this intersection has to move up,
        [] if none. The lowest number counts if there are several."""

        pushers = [
            peer for peer in self._live_peers() if node in peer.push[1:-1]
        ]
        return min(pushers, key=lambda peer: rank(peer.id)).push if pushers else []

    def _order(self, first: GroundRobotStateMessage | None,
               peer: GroundRobotStateMessage | None = None) -> tuple:
        """Who gets what two robots ask for, lowest first: the robot that
        goes first, then those making room for it, then by number. For this
        robot if no peer is given."""

        if peer is None:
            goes_first = self.urgent > 0 and first is None
            clearing, robot_id = self.clearing, self.id
        else:
            goes_first = first is not None and first.id == peer.id
            clearing, robot_id = peer.clearing, peer.id

        return (0 if goes_first else 1 if clearing else 2, rank(robot_id))

    # ------------------------------------------------------
    # CLAIMS
    # ------------------------------------------------------

    def request(self, resources: set[str], now: float) -> bool:
        """Ask for resources; True once all are held and confirmed."""

        # The others have to hear of a change first.
        own_class = self._order(self.first())[0]

        if own_class != self._last_class:
            self._last_class = own_class
            self._since = now

        if self._granted:
            if any(
                self._granted.intersection(peer.held)
                for peer in self.peers.values()
            ):
                # Nobody has moved yet. Ask again at different times.
                self.held -= self._granted
                self._granted = set()
                self.want = resources - self.held
                self._since = now + self._stagger()
                return False

            if now < self._confirm_at:
                return False

            self._granted = set()

        missing = resources - self.held

        if missing != self.want:
            self.want = missing
            self._since = now

        if not missing:
            return True

        if now - self._since < self.SETTLE or missing & self.taken():
            return False

        self.held |= missing
        self.want = set()
        self._granted = missing
        self._confirm_at = now + self.CONFIRM
        return False

    def _stagger(self) -> float:
        """A delay (s) that differs per robot by more than a state message."""
        number = self.id.rsplit("_", 1)[-1]
        return 0.3 * (int(number) % 10) if number.isdigit() else 0.0

    def waiting(self, now: float) -> float:
        return now - self._since if self.want else 0.0

    def hold_only(self, resources: set[str]) -> None:
        """Occupy exactly these (the robot is there) and ask for nothing."""
        self.held = set(resources)
        self.want = set()
        self._granted = set()

    def taken(self) -> set[str]:
        """What this robot cannot get now."""

        taken: set[str] = set()
        first = self.first()
        own_order = self._order(first)

        # A robot making room may have to use the first one's route.
        if first is not None and not self.clearing:
            taken.update(first.route)

        for peer in self.peers.values():
            taken.update(peer.held)
            if self._order(first, peer) < own_order:
                taken.update(peer.want)

        return taken

    def occupied(self) -> set[str]:
        """What the other robots hold."""
        return {key for peer in self.peers.values() for key in peer.held}

    def blockers(self) -> list[GroundRobotStateMessage]:
        """The robots that hold what this one wants, or go first."""

        first = self.first()
        own_order = self._order(first)

        return [
            peer for peer in self.peers.values()
            if self.want.intersection(peer.held)
            or (
                self._order(first, peer) < own_order
                and self.want.intersection(peer.want)
            )
        ]

    def needed_by_peer(self, resource: str, peer_id: str | None = None) -> bool:
        """Whether a robot (any, or the given one) still has to pass here."""

        return any(
            resource in peer.route or resource in peer.want
            for peer in self.peers.values()
            if peer_id is None or peer.id == peer_id
        )

    def site_taken(self, site_id: str, at_site: bool) -> bool:
        """Whether another robot has this side of a building. A robot at it
        goes before one on its way; otherwise the lower rank does."""

        return any(
            peer.site == site_id
            and not at_site
            and (peer.at_site or rank(peer.id) < rank(self.id))
            for peer in self.peers.values()
        )
