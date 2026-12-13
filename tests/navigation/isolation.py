"""Shared precondition for tests that publish into a local DDS domain."""

import os


def require_local_domain():
    if (
        os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0
        or any(os.getenv(k) for k in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER"))
    ):
        raise RuntimeError(
            "a dedicated nonzero localhost domain without peers is required"
        )
