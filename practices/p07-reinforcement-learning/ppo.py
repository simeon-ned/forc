"""PPO pieces for the Go2 locomotion practice. No simulator and no torch.

The batch rollout lives in locomotion.py. These functions are the checks that
do not need mjbatch: which episodes bootstrap, how an advantage is backed up,
and how the clipped surrogate treats a good action and a bad one.
"""
import numpy as np

# Order produced by Go2.obs in practices/legged/go2_joystick.py.
OBSERVATION = (
    ("trunk linear velocity", 3),
    ("gyroscope", 3),
    ("up vector in the trunk frame", 3),
    ("joint angle error from the stand", 12),
    ("joint velocity", 12),
    ("previous action", 12),
    ("joystick command", 3),
    ("gait phase, sine", 1),
    ("gait phase, cosine", 1),
)


def observation_names():
    names = []
    start = 0
    for name, width in OBSERVATION:
        names.append((name, start, start + width))
        start += width
    return names


def bootstrap_mask(done, fell):
    """True where the episode hit the time limit and the value should continue.

    A fall is a real ending: the next value is zero. A time limit is not.
    The robot was still walking, and cutting off the return biases the critic.
    """
    # TODO. Return a boolean mask. Bootstrap the time limit. Do not bootstrap a fall.
    return None


def bootstrap_ready():
    done = np.array([True, True, False])
    fell = np.array([True, False, False])
    mask = bootstrap_mask(done, fell)
    if mask is None:
        return False
    expected = np.array([False, True, False])
    return np.shape(mask) == expected.shape and np.array_equal(np.asarray(mask, bool), expected)


def gae(reward, value, last_value, alive, gamma=0.99, lam=0.95):
    """Generalized advantage along axis 0. `alive` is 1 when the next state continues."""
    reward = np.asarray(reward, np.float64)
    value = np.asarray(value, np.float64)
    alive = np.asarray(alive, np.float64)
    last = np.asarray(last_value, np.float64)
    advantage = np.zeros_like(reward)
    carry = np.zeros(reward.shape[1] if reward.ndim == 2 else (), np.float64)
    values = np.concatenate((value, last.reshape(1, *last.shape)), axis=0)
    for t in range(reward.shape[0] - 1, -1, -1):
        delta = reward[t] + gamma * alive[t] * values[t + 1] - values[t]
        carry = delta + gamma * lam * alive[t] * carry
        advantage[t] = carry
    return advantage, advantage + value


def clipped_surrogate(ratio, advantage, epsilon=0.2):
    """The smaller of the raw and clipped probability-ratio terms."""
    ratio = np.asarray(ratio, np.float64)
    advantage = np.asarray(advantage, np.float64)
    unclipped = ratio * advantage
    clipped = np.clip(ratio, 1.0 - epsilon, 1.0 + epsilon) * advantage
    return np.minimum(unclipped, clipped)
