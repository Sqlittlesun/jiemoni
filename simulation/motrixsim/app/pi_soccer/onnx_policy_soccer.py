# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""ONNX policy inference for the PiPlus *soccer* sim2sim transfer.

The soccer policy is a plain MLP exported as a single ``actor.onnx`` (no depth
encoder, no MoE). It maps the flattened proprio+command observation directly
to joint-position actions. ``empirical_normalization=False`` at training time,
so the actor consumes the raw observation; no normalizer is applied here.

If a ``policy_normalizer.npz`` happens to be present in the model directory it
will be applied (forward-compatible safety), but for the current soccer runs it
is absent.
"""

import os

import numpy as np
import onnxruntime as ort


def _build_providers() -> list:
    available = set(ort.get_available_providers())
    providers = []
    if "CUDAExecutionProvider" in available:
        providers.append("CUDAExecutionProvider")
    if "CPUExecutionProvider" in available:
        providers.append("CPUExecutionProvider")
    return providers if providers else list(ort.get_available_providers())


class SoccerOnnxPolicy:
    """Single-stage ONNX policy: actor only."""

    def __init__(self, model_dir: str):
        providers = _build_providers()

        actor_path = os.path.join(model_dir, "actor.onnx")
        if not os.path.exists(actor_path):
            raise FileNotFoundError(f"Actor not found: {actor_path}")

        self.actor = ort.InferenceSession(actor_path, providers=providers)
        self.actor_input_name = self.actor.get_inputs()[0].name

        act_in = self.actor.get_inputs()[0]
        act_out = self.actor.get_outputs()[0]
        self.proprio_dim = int(act_in.shape[1])
        self.action_dim = int(act_out.shape[1])
        # Whether the ONNX graph accepts a dynamic batch dim (str/None/-1) on
        # axis 0. If it is a fixed integer (commonly 1) we must run one row at a
        # time when the caller batches multiple robots together.
        self._batch_is_dynamic = not isinstance(act_in.shape[0], int) or int(act_in.shape[0]) <= 0

        # Optional normalizer (absent for soccer runs).
        self._norm_mean = None
        self._norm_std = None
        self._norm_eps = 1e-2
        norm_path = os.path.join(model_dir, "policy_normalizer.npz")
        if os.path.exists(norm_path):
            with np.load(norm_path) as data:
                self._norm_mean = np.asarray(data["mean"], dtype=np.float32).reshape(1, -1)
                self._norm_std = np.asarray(data["std"], dtype=np.float32).reshape(1, -1)
                if "eps" in data.files:
                    self._norm_eps = float(data["eps"])
            print(f"Loaded policy normalizer from {norm_path}")

        print(f"Soccer actor: {act_in.shape} -> {act_out.shape} (batch_dynamic={self._batch_is_dynamic})")

    def _normalize(self, x: np.ndarray) -> np.ndarray:
        if self._norm_mean is not None:
            x = (x - self._norm_mean) / (self._norm_std + self._norm_eps)
        return x

    def infer(self, proprio: np.ndarray) -> np.ndarray:
        if proprio.shape[1] != self.proprio_dim:
            raise ValueError(f"Expected proprio dim {self.proprio_dim}, got {proprio.shape[1]}")
        x = self._normalize(proprio.astype(np.float32))
        action = self.actor.run(None, {self.actor_input_name: x})[0]
        return action

    def infer_batch(self, proprio: np.ndarray) -> np.ndarray:
        """Run inference over a stack of observations ``(N, proprio_dim)``.

        Returns ``(N, action_dim)``. If the ONNX graph has a fixed batch
        dimension, rows are evaluated one at a time and stacked; otherwise the
        whole batch is run in a single ``actor.run`` call.
        """
        proprio = np.asarray(proprio, dtype=np.float32)
        if proprio.ndim == 1:
            proprio = proprio[np.newaxis, :]
        if proprio.shape[1] != self.proprio_dim:
            raise ValueError(f"Expected proprio dim {self.proprio_dim}, got {proprio.shape[1]}")

        x = self._normalize(proprio)
        if self._batch_is_dynamic or x.shape[0] == 1:
            return self.actor.run(None, {self.actor_input_name: x})[0]

        rows = [self.actor.run(None, {self.actor_input_name: x[i : i + 1]})[0][0] for i in range(x.shape[0])]
        return np.stack(rows, axis=0).astype(np.float32)
