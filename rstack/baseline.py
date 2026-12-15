"""The simulator's own pure-pursuit controller, wrapped for the harness."""
from typing import Any

from run_pure_pursuit import PurePursuitConfig, make_policy  # simulator's examples/


def pure_pursuit(env: Any, path: str | None = None, **overrides: float):
    """``overrides`` are PurePursuitConfig fields; defaults are the simulator's."""
    policy, route, _ = make_policy(env, PurePursuitConfig(**overrides), path)
    return (lambda state: policy(None, None, state)), route
