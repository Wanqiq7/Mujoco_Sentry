"""MuJoCo entry point for navigation command conversion."""

from sentry_sim_runtime.cmd_vel_adapter import SentrySimCmdAdapter, main

MujocoCmdAdapter = SentrySimCmdAdapter


if __name__ == "__main__":
    main()
