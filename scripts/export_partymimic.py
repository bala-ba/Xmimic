"""Rebuild an inference ONNX from one of the five released EMA checkpoints."""
import argparse
from pathlib import Path

import numpy as np
import torch
from torch import nn


class Normalizer(nn.Module):
    def __init__(self, width):
        super().__init__()
        self.register_buffer("mean", torch.zeros(width))
        self.register_buffer("var", torch.ones(width))
        self.register_buffer("count", torch.zeros(()))

    def forward(self, x):
        return (x-self.mean) / torch.sqrt(self.var + .01**2)


def mlp(weights, name):
    layers = []
    indices = sorted(int(k.split(".")[1]) for k in weights if k.startswith(name+".") and k.endswith(".weight"))
    for i in indices:
        nout, nin = weights[f"{name}.{i}.weight"].shape
        if layers:
            layers.append(nn.ELU())
        layers.append(nn.Linear(nin, nout))
    return nn.Sequential(*layers)


class Policy(nn.Module):
    def __init__(self, weights):
        super().__init__()
        self.enc = mlp(weights, "enc")
        self.dec = mlp(weights, "dec")
        self.obs_norm = Normalizer(99)
        self.goal_norm = Normalizer(730)
        self.register_buffer("ref_q0", torch.zeros(29))
        self.register_buffer("ref_alpha", torch.ones(29))
        self.load_state_dict(weights, strict=True)

    def forward(self, history, goal):
        command = torch.tanh(self.enc(self.goal_norm(goal)))
        residual = self.dec(torch.cat((command, self.obs_norm(history).flatten(1)), dim=1))
        return residual + (goal[:, 15:44]-self.ref_q0)/self.ref_alpha


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("checkpoint", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    ck = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    policy = Policy(ck["pi"]).eval()
    with torch.inference_mode(), np.load(args.checkpoint.with_name("validation.npz")) as v:
        h, g = torch.from_numpy(v["history"]), torch.from_numpy(v["goal"])
        np.testing.assert_allclose(policy(h, g).numpy(), v["action"], atol=4e-5, rtol=2e-5)
        torch.onnx.export(policy, (h[:1], g[:1]), str(args.output), dynamo=False,
                          opset_version=17, input_names=["history", "goal"], output_names=["action"])


if __name__ == "__main__":
    main()
