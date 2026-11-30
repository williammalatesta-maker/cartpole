"""The mirror-symmetric actor for the balancing network (train_policy.py).

The cart-pole is left-right symmetric: if state s calls for acceleration a, the
mirrored state -s (cart, speed, lean, spin, previous action all flipped) calls
for -a. A tanh network with no bias terms obeys this exactly, because
tanh(-z) = -tanh(z) and nothing adds a constant: pi(-s) = -pi(s). So the
network cannot learn one side better than the other. Only the actor (the
network that goes on the ESP32) is built this way; the critic stays a normal
network, since a state and its mirror image are worth the same.
"""
import torch
from stable_baselines3.common.policies import ActorCriticPolicy


class MirrorPolicy(ActorCriticPolicy):
    def _build(self, lr_schedule):
        super()._build(lr_schedule)
        for layer in list(self.mlp_extractor.policy_net) + [self.action_net]:
            if isinstance(layer, torch.nn.Linear):
                torch.nn.init.zeros_(layer.bias)
                layer.bias.requires_grad_(False)       # stays 0: exported as zeros
