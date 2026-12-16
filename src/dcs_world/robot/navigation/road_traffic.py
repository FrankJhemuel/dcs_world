"""Right of way between ground robots, without a central coordinator.

A street is too narrow for two robots, so every road and intersection is
used by one robot at a time. A robot asks for what it needs next (want) and
gets it (held) once it has asked for SETTLE seconds and no other robot holds
it or, with a lower rank, asks for it too. SETTLE gives two robots asking at
the same moment time to hear of each other.
"""

from dcs_world.communication.messages import GroundRobotStateMessage


def rank(robot_id: str) -> tuple[int, str]:
    """ground_robot_2 comes before ground_robot_10."""
    return (len(robot_id), robot_id)


class RoadTraffic:

    SETTLE = 0.6  # s; several state message periods

    def __init__(self, robot_id: str):
        self.id = robot_id
        self.held: set[str] = set()
        self.want: set[str] = set()
        self._since = 0.0
        self.peers: dict[str, GroundRobotStateMessage] = {}

    def on_peer(self, msg: GroundRobotStateMessage) -> None:
        if msg.id != self.id:
            self.peers[msg.id] = msg

    def request(self, resources: set[str], now: float) -> bool:
        """Ask for resources; True once all are held."""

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
        return True

    def waiting(self, now: float) -> float:
        return now - self._since if self.want else 0.0

    def hold_only(self, resources: set[str]) -> None:
        """Occupy exactly these (the robot is there) and ask for nothing."""
        self.held = set(resources)
        self.want = set()

    def taken(self) -> set[str]:
        """What this robot cannot get now."""

        taken: set[str] = set()

        for peer in self.peers.values():
            taken.update(peer.held)
            if rank(peer.id) < rank(self.id):
                taken.update(peer.want)

        return taken

    def blockers(self) -> list[GroundRobotStateMessage]:
        """The robots that hold what this one wants, or go first."""

        return [
            peer for peer in self.peers.values()
            if self.want.intersection(peer.held)
            or (
                rank(peer.id) < rank(self.id)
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
