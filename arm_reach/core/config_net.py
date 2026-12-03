"""Goal-configuration predictor (2026-11-18): a feed-forward network from (arm q when the goal arrives, commanded TCP
pose in the torso frame, base posture) to an arm configuration for that pose. Trained offline on kinematics only
(tools/ik_net.py). Pure torch, one forward pass per new goal - no iterative inverse kinematics.
Input row: [q 7, goal position 3, goal rot6d 6 (first two columns of the rotation), lift total, waist pitch, waist yaw]."""
from __future__ import annotations

import torch


def features(x: torch.Tensor, lift_scale: float = 3.0) -> torch.Tensor:
    """Input scaling. lift_scale: about 1.26 / largest lift height (G1-D 0.42 m: 3.0; R1-D 0.84 m: 1.5)."""
    return torch.cat((x[:, :7] / 2.0, x[:, 7:10] * 3.0, x[:, 10:16], x[:, 16:17] * lift_scale, x[:, 17:19]), -1)


class ConfigNet(torch.nn.Module):
    def __init__(self, lo: torch.Tensor, hi: torch.Tensor, width: int = 1024, depth: int = 4, lift_scale: float = 3.0):
        super().__init__()
        self.lift_scale = float(lift_scale)
        layers, d = [], 19
        for _ in range(depth):
            layers += [torch.nn.Linear(d, width), torch.nn.ELU()]
            d = width
        self.body = torch.nn.Sequential(*layers, torch.nn.Linear(d, 7))
        self.register_buffer("lo", lo.clone())
        self.register_buffer("hi", hi.clone())

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.lo + (self.hi - self.lo) * torch.sigmoid(self.body(features(x, self.lift_scale)))


def load_config_net(path: str, device) -> ConfigNet:
    ck = torch.load(path, map_location=device)
    net = ConfigNet(ck["state"]["lo"], ck["state"]["hi"], ck["width"], ck["depth"], ck.get("lift_scale", 3.0)).to(device)
    net.load_state_dict(ck["state"])
    return net.eval()
