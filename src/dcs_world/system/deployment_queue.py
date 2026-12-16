"""Non-blocking deployment of robots, one at a time, for any mission.

Mission Control adds a drone with the task message to send once it is
deployed. Every tick the queue:
- sends the task to queued drones that are deployed (already flying, or
  just deployed by the queue);
- deploys the next waiting drone once DEPLOYMENT_STAGGER has passed since
  the last deployment, the previous deployment is confirmed, and the pad is
  clear: no deployed drone within pad_clearance of the deployment point
  (whatever its task, including drones landing there). After
  pad_clear_timeout the next drone is deployed anyway, with a warning.

Ground robots have their own queue (the fleet argument) with their own
deployment point. Theirs never deploys onto an occupied point (wait_for_pad):
unlike a drone, a ground robot can't move over another one.

Pure: the deployment request, the send and the storage request are
callbacks, so the queue runs in tests without a broker.
"""

import math
from dataclasses import dataclass
from typing import Any, Callable

from dcs_world.robot.formation import FormationConfig
from dcs_world.robot.utils.deployment_state import DeploymentState


@dataclass
class _Entry:
    drone_id: str
    message: Any
    owner: str
    requested_at: float | None = None   # deployment requested (time)
    cancelled: bool = False             # store instead of sending the task


class DeploymentQueue:

    STAGGER = 5.0           # s between two deployments
    DEPLOY_TIMEOUT = 30.0   # s without DEPLOYED: the entry is dropped

    def __init__(
        self,
        mission_control,
        config: FormationConfig,
        deploy: Callable[[str], None],
        send: Callable[[str, Any], None],
        store: Callable[[str], None],
        notify: Callable[[str], None] = print,
        fleet: Callable[[], dict] | None = None,
        in_the_way: Callable[[Any], bool] = lambda robot: True,
        wait_for_pad: bool = False,
    ):
        """
        Args:
            fleet: Returns the robots this queue deploys, by ID. Defaults to
                Mission Control's drones.
            in_the_way: Whether a deployed robot near the pad blocks it (a
                ground robot inside a building does not).
            wait_for_pad: After pad_clear_timeout, warn once and keep waiting
                instead of deploying anyway.
        """

        self.mission_control = mission_control
        self.config = config
        self._deploy = deploy
        self._send = send
        self._store = store
        self._notify = notify
        self._fleet = fleet or (lambda: mission_control.drones)
        self._in_the_way = in_the_way
        self._wait_for_pad = wait_for_pad
        self._warned = False

        self.entries: list[_Entry] = []
        self._last_deploy: float = float("-inf")
        self._ready_since: float | None = None

    # ------------------------------------------------------

    def add(self, drone_id: str, message: Any, owner: str) -> None:
        """Queue a drone with its task. A drone already queued gets the new
        message and owner instead (e.g. a retargeted monitor)."""

        for entry in self.entries:
            if entry.drone_id == drone_id:
                entry.message = message
                entry.owner = owner
                entry.cancelled = False
                return

        self.entries.append(_Entry(drone_id, message, owner))

    def queued(self) -> set[str]:
        """Drones in the queue (reserved: not free for another mission)."""

        return {entry.drone_id for entry in self.entries}

    def cancel_drone(self, drone_id: str) -> bool:
        """Take a drone out of the queue. One already being deployed is
        stored once deployed instead of getting its task. True if it was
        queued."""

        for entry in list(self.entries):
            if entry.drone_id != drone_id:
                continue

            if entry.requested_at is None:
                self.entries.remove(entry)
            else:
                entry.cancelled = True

            return True

        return False

    def cancel(self, owner: str) -> list[str]:
        """Cancel every entry of an owner. Returns the drones cancelled."""

        cancelled = [e.drone_id for e in self.entries if e.owner == owner]

        for drone_id in cancelled:
            self.cancel_drone(drone_id)

        return cancelled

    # ------------------------------------------------------

    def _pad_clear(self, pad: tuple[float, float]) -> bool:
        return not any(
            drone.deployment_state == DeploymentState.DEPLOYED
            and math.hypot(drone.pose.x - pad[0], drone.pose.y - pad[1])
            < self.config.pad_clearance
            and self._in_the_way(drone)
            for drone in self._fleet().values()
        )

    def tick(self, now: float) -> None:
        fleet = self._fleet()

        # Deployed drones get their task (or are stored if cancelled).
        for entry in list(self.entries):
            drone = fleet.get(entry.drone_id)

            if drone is None:
                self.entries.remove(entry)
                continue

            if drone.deployment_state == DeploymentState.DEPLOYED:
                self.entries.remove(entry)

                if entry.cancelled:
                    self._store(entry.drone_id)
                else:
                    self._send(entry.drone_id, entry.message)

                continue

            if (
                entry.requested_at is not None
                and now - entry.requested_at >= self.DEPLOY_TIMEOUT
            ):
                self.entries.remove(entry)
                self._notify(
                    f"[MissionControl] Deployment timeout: {entry.drone_id}."
                )

        # One deployment at a time: wait for the confirmation.
        if any(entry.requested_at is not None for entry in self.entries):
            return

        waiting = [entry for entry in self.entries if not entry.cancelled]

        if not waiting or now - self._last_deploy < self.STAGGER:
            self._ready_since = None
            return

        entry = waiting[0]
        drone = fleet[entry.drone_id]
        home = drone.base_location

        if self._ready_since is None:
            self._ready_since = now

        if home is not None and not self._pad_clear((home.x, home.y)):
            if now - self._ready_since < self.config.pad_clear_timeout:
                return

            if self._wait_for_pad:
                if not self._warned:
                    self._warned = True
                    self._notify(
                        f"[MissionControl] {entry.drone_id} is waiting: the "
                        f"deployment point is occupied."
                    )
                return

            self._notify(
                f"[MissionControl] Warning: deployment point still occupied "
                f"after {self.config.pad_clear_timeout:.0f}s; deploying "
                f"{entry.drone_id} anyway."
            )

        entry.requested_at = now
        self._last_deploy = now
        self._ready_since = None
        self._warned = False
        self._deploy(entry.drone_id)
