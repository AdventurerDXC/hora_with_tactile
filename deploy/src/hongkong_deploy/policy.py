"""CPU-only Stage 2 inference with the training checkpoint's exact parameter names.

Architecture derived from hora/algo/models/models.py, Copyright (c) 2022 Haozhi Qi,
MIT license. The original teacher and critic keys are retained for strict loading.
"""

import hashlib
from io import BytesIO
from pathlib import Path

import torch
from torch import nn


class MLP(nn.Module):
    def __init__(self, width, units):
        super().__init__()
        layers = []
        for output in units:
            layers.extend((nn.Linear(width, output), nn.ELU()))
            width = output
        self.mlp = nn.Sequential(*layers)

    def forward(self, x):
        return self.mlp(x)


class TemporalAdapter(nn.Module):
    def __init__(self):
        super().__init__()
        self.channel_transform = nn.Sequential(nn.Linear(34, 32), nn.ReLU(), nn.Linear(32, 32), nn.ReLU())
        self.temporal_aggregation = nn.Sequential(
            nn.Conv1d(32, 32, 9, stride=2), nn.ReLU(),
            nn.Conv1d(32, 32, 5), nn.ReLU(), nn.Conv1d(32, 32, 5), nn.ReLU(),
        )
        self.low_dim_proj = nn.Linear(96, 8)

    def forward(self, history):
        frames = self.channel_transform(history).transpose(1, 2)
        return self.low_dim_proj(self.temporal_aggregation(frames).flatten(1))


class Stage2Model(nn.Module):
    def __init__(self, config):
        super().__init__()
        self.env_mlp = MLP(9, config["priv_mlp_units"])
        self.adapt_tconv = TemporalAdapter()
        self.actor_mlp = MLP(110, config["actor_units"])
        self.value = nn.Linear(128, 1)
        self.mu = nn.Linear(128, 17)
        self.sigma = nn.Parameter(torch.zeros(17))

    def forward(self, obs, history):
        latent = torch.tanh(self.adapt_tconv(history))
        return self.mu(self.actor_mlp(torch.cat((obs, latent), dim=-1)))


class Normalizer(nn.Module):
    def __init__(self, shape, state):
        super().__init__()
        self.register_buffer("running_mean", torch.zeros(shape, dtype=torch.float64))
        self.register_buffer("running_var", torch.ones(shape, dtype=torch.float64))
        self.register_buffer("count", torch.ones((), dtype=torch.float64))
        self.load_state_dict(state, strict=True)
        if not (self.running_var >= 0).all() or self.count.item() <= 0:
            raise ValueError("invalid normalization statistics")

    def forward(self, x):
        return ((x - self.running_mean.float()) / torch.sqrt(self.running_var.float() + 1e-5)).clamp(-5., 5.)


class Policy:
    def __init__(self, config, path):
        payload = Path(path).read_bytes()
        self.sha256 = hashlib.sha256(payload).hexdigest()
        if config.get("checkpoint_sha256") not in (None, self.sha256):
            raise ValueError("Stage 2 checkpoint digest mismatch")
        checkpoint = torch.load(BytesIO(payload), map_location="cpu", weights_only=True)
        for section in ("model", "running_mean_std", "sa_mean_std"):
            if section not in checkpoint:
                raise ValueError(f"Stage 2 checkpoint is missing {section}")
            if not all(isinstance(x, torch.Tensor) and torch.isfinite(x).all()
                       for x in checkpoint[section].values()):
                raise ValueError(f"invalid checkpoint tensors in {section}")
        self.model = Stage2Model(config).eval()
        self.model.load_state_dict(checkpoint["model"], strict=True)
        self.obs_norm = Normalizer((102,), checkpoint["running_mean_std"]).eval()
        self.history_norm = Normalizer((30, 34), checkpoint["sa_mean_std"]).eval()
        self.predict(torch.zeros(102), torch.zeros(30, 34))

    @torch.inference_mode()
    def predict(self, obs, history):
        obs = torch.as_tensor(obs, dtype=torch.float32, device="cpu")
        history = torch.as_tensor(history, dtype=torch.float32, device="cpu")
        if obs.shape != (102,) or history.shape != (30, 34):
            raise ValueError("expected obs (102,) and history (30, 34)")
        if not torch.isfinite(obs).all() or not torch.isfinite(history).all():
            raise ValueError("non-finite policy input")
        action = self.model(self.obs_norm(obs[None].clamp(-5., 5.)), self.history_norm(history[None]))
        if action.shape != (1, 17) or not torch.isfinite(action).all():
            raise ValueError("invalid policy output")
        return tuple(action[0].tolist())
