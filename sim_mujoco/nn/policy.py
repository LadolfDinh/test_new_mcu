# -*- coding: utf-8 -*-
"""
Chinh sach MLP 8 -> 32 (tanh) -> 32 (tanh) -> 1 (tuyen tinh) - dung chung cho BC, PPO, xuat C (Contract C2).
Khoa state_dict: l1.weight [32,8], l1.bias, l2.weight [32,32], l2.bias, out.weight [1,32], out.bias [1].
Nap mo hinh CHI bang torch.load(weights_only=True) (khong giai pickle tuy y - requirement 10.1).
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np
import torch
from torch import nn

N_IN, N_H1, N_H2 = 8, 32, 32
KEYS = ('l1.weight', 'l1.bias', 'l2.weight', 'l2.bias', 'out.weight', 'out.bias')


class PolicyMLP(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.l1 = nn.Linear(N_IN, N_H1)
        self.l2 = nn.Linear(N_H1, N_H2)
        self.out = nn.Linear(N_H2, 1)

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        """Dau ra THO (chua kep) - giong NN_Forward trong main.c."""
        return self.out(torch.tanh(self.l2(torch.tanh(self.l1(obs)))))

    @torch.no_grad()
    def act(self, obs: np.ndarray) -> np.ndarray:
        """Lenh da kep -1..1 (giong NN_Commit)."""
        x = torch.as_tensor(np.asarray(obs, np.float32))
        return torch.clamp(self.forward(x), -1.0, 1.0).numpy()


def state_sha256(sd: dict[str, torch.Tensor]) -> str:
    h = hashlib.sha256()
    for k in KEYS:
        h.update(k.encode())
        h.update(sd[k].detach().cpu().numpy().astype(np.float32).tobytes())
    return h.hexdigest()


def save_policy(model: PolicyMLP, path: str | Path, meta: dict[str, Any] | None = None) -> dict[str, Any]:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    sd = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
    torch.save(sd, path)
    m = dict(meta or {})
    m['state_sha256'] = state_sha256(sd)
    path.with_suffix('.json').write_text(json.dumps(m, ensure_ascii=False, indent=2), encoding='utf-8')
    return m


def load_policy(path: str | Path) -> PolicyMLP:
    sd = torch.load(Path(path), weights_only=True, map_location='cpu')
    if set(sd) != set(KEYS):
        raise ValueError('state_dict khong dung khoa PolicyMLP: %s' % sorted(sd))
    m = PolicyMLP()
    m.load_state_dict(sd)
    m.eval()
    return m


def from_sb3(ppo_model: Any) -> PolicyMLP:
    """Lay actor cua SB3 PPO (net_arch pi=[32, 32], tanh) -> PolicyMLP (mean deterministic)."""
    pol = ppo_model.policy
    pn = pol.mlp_extractor.policy_net
    lin = [m for m in pn if isinstance(m, nn.Linear)]
    if len(lin) != 2 or lin[0].in_features != N_IN or lin[0].out_features != N_H1 or lin[1].out_features != N_H2:
        raise ValueError('actor SB3 khong phai 8-32-32')
    m = PolicyMLP()
    with torch.no_grad():
        m.l1.weight.copy_(lin[0].weight)
        m.l1.bias.copy_(lin[0].bias)
        m.l2.weight.copy_(lin[1].weight)
        m.l2.bias.copy_(lin[1].bias)
        m.out.weight.copy_(pol.action_net.weight)
        m.out.bias.copy_(pol.action_net.bias)
    m.eval()
    return m


def to_sb3(model: PolicyMLP, ppo_model: Any) -> None:
    """Chep PolicyMLP (BC) vao actor cua SB3 PPO."""
    pol = ppo_model.policy
    lin = [m for m in pol.mlp_extractor.policy_net if isinstance(m, nn.Linear)]
    with torch.no_grad():
        lin[0].weight.copy_(model.l1.weight)
        lin[0].bias.copy_(model.l1.bias)
        lin[1].weight.copy_(model.l2.weight)
        lin[1].bias.copy_(model.l2.bias)
        pol.action_net.weight.copy_(model.out.weight)
        pol.action_net.bias.copy_(model.out.bias)
