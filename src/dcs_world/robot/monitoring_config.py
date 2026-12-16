from dataclasses import dataclass


@dataclass
class MonitoringConfig:
    """Persistent monitoring (config/monitoring_config.yaml).

    Shared by the drone (how it leaves and reaches a station) and Mission
    Control (when to relieve a monitor, and who is eligible).
    """

    # A drone is only sent to a station if its charge covers the round trip
    # plus at least this much hovering (s).
    min_monitor_time: float = 120.0

    # Relief: a replacement is sent once the occupant's hover time left is
    # at most relief_factor x the replacement's flight time + relief_margin.
    relief_factor: float = 1.5
    relief_margin: float = 30.0  # s

    # Added to a replacement's flight time for deployment and the pad wait.
    deploy_overhead: float = 15.0  # s

    # A drone leaving its station first moves this far (m) along the street
    # at station altitude, so it is no longer under its replacement. Also the
    # length of a sidestep when a climb or a descent is blocked too long.
    leave_offset: float = 1.0

    # A monitor waiting above its station for something below to leave
    # moves aside after this long (s), then comes back.
    station_wait_timeout: float = 30.0

    # After something was below it, a descending monitor waits until the
    # space below has been clear for this long (s).
    descend_clear_time: float = 3.0
