import torch


def failure(env, action_invalid):
    low, high = env.robot["protection_rad"]
    return (
        action_invalid
        | ~torch.isfinite(env.truth).all(dim=1)
        | (env.truth[:, 1] < low)
        | (env.truth[:, 1] > high)
        | (env.truth[:, 2].abs() > 4)
        | (env.truth[:, 3].abs() > 4)
    )
