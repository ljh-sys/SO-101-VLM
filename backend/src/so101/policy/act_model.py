"""纯 PyTorch 轻量级 LeRobot ACT 推理引擎（零 lerobot 运行时依赖，动态读取配置，全通用泛化）。

兼容 LeRobot 0.4 ~ 0.6+ 导出的标准 `pretrained_model/`（config.json + model.safetensors +
policy_preprocessor*.json/safetensors + policy_postprocessor*.json/safetensors）。
"""
from __future__ import annotations

import io
import json
import math
import time
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
import torch
import torch.nn as nn
import torch.nn.functional as F
from safetensors.torch import load_file
import torchvision
from torchvision.models._utils import IntermediateLayerGetter
from torchvision.ops.misc import FrozenBatchNorm2d


def _get_activation_fn(name: str):
    if name == "relu":
        return F.relu
    if name == "gelu":
        return F.gelu
    if name == "glu":
        return F.glu
    raise ValueError(f"不支持的激活函数: {name}")


class ACTSinusoidalPositionEmbedding2d(nn.Module):
    """与 LeRobot / DETR 完全一致的 2D 正弦位置编码。"""

    def __init__(self, dimension: int) -> None:
        super().__init__()
        self.dimension = dimension
        self._two_pi = 2.0 * math.pi
        self._eps = 1e-6
        self._temperature = 10000

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        not_mask = torch.ones_like(x[0, :1])  # (1, H, W)
        y_range = not_mask.cumsum(1, dtype=torch.float32)
        x_range = not_mask.cumsum(2, dtype=torch.float32)

        y_range = y_range / (y_range[:, -1:, :] + self._eps) * self._two_pi
        x_range = x_range / (x_range[:, :, -1:] + self._eps) * self._two_pi

        inverse_frequency = self._temperature ** (
            2 * (torch.arange(self.dimension, dtype=torch.float32, device=x.device) // 2) / self.dimension
        )
        x_range = x_range.unsqueeze(-1) / inverse_frequency
        y_range = y_range.unsqueeze(-1) / inverse_frequency

        pos_embed_x = torch.stack((x_range[..., 0::2].sin(), x_range[..., 1::2].cos()), dim=-1).flatten(3)
        pos_embed_y = torch.stack((y_range[..., 0::2].sin(), y_range[..., 1::2].cos()), dim=-1).flatten(3)
        pos_embed = torch.cat((pos_embed_y, pos_embed_x), dim=3).permute(0, 3, 1, 2)
        return pos_embed


class ACTEncoderLayer(nn.Module):
    def __init__(
        self,
        dim_model: int,
        n_heads: int,
        dim_feedforward: int,
        dropout: float,
        feedforward_activation: str,
        pre_norm: bool,
    ) -> None:
        super().__init__()
        self.self_attn = nn.MultiheadAttention(dim_model, n_heads, dropout=dropout)
        self.linear1 = nn.Linear(dim_model, dim_feedforward)
        self.dropout = nn.Dropout(dropout)
        self.linear2 = nn.Linear(dim_feedforward, dim_model)
        self.norm1 = nn.LayerNorm(dim_model)
        self.norm2 = nn.LayerNorm(dim_model)
        self.dropout1 = nn.Dropout(dropout)
        self.dropout2 = nn.Dropout(dropout)
        self.activation = _get_activation_fn(feedforward_activation)
        self.pre_norm = pre_norm

    def forward(self, x: torch.Tensor, pos_embed: torch.Tensor | None = None) -> torch.Tensor:
        skip = x
        if self.pre_norm:
            x = self.norm1(x)
        q = k = x if pos_embed is None else x + pos_embed
        x = self.self_attn(q, k, value=x)[0]
        x = skip + self.dropout1(x)
        if self.pre_norm:
            skip = x
            x = self.norm2(x)
        else:
            x = self.norm1(x)
            skip = x
        x = self.linear2(self.dropout(self.activation(self.linear1(x))))
        x = skip + self.dropout2(x)
        if not self.pre_norm:
            x = self.norm2(x)
        return x


class ACTEncoder(nn.Module):
    def __init__(
        self,
        n_layers: int,
        dim_model: int,
        n_heads: int,
        dim_feedforward: int,
        dropout: float,
        feedforward_activation: str,
        pre_norm: bool,
    ) -> None:
        super().__init__()
        self.layers = nn.ModuleList(
            [
                ACTEncoderLayer(dim_model, n_heads, dim_feedforward, dropout, feedforward_activation, pre_norm)
                for _ in range(n_layers)
            ]
        )
        self.norm = nn.LayerNorm(dim_model) if pre_norm else nn.Identity()

    def forward(self, x: torch.Tensor, pos_embed: torch.Tensor | None = None) -> torch.Tensor:
        for layer in self.layers:
            x = layer(x, pos_embed=pos_embed)
        return self.norm(x)


class ACTDecoderLayer(nn.Module):
    def __init__(
        self,
        dim_model: int,
        n_heads: int,
        dim_feedforward: int,
        dropout: float,
        feedforward_activation: str,
        pre_norm: bool,
    ) -> None:
        super().__init__()
        self.self_attn = nn.MultiheadAttention(dim_model, n_heads, dropout=dropout)
        self.multihead_attn = nn.MultiheadAttention(dim_model, n_heads, dropout=dropout)
        self.linear1 = nn.Linear(dim_model, dim_feedforward)
        self.dropout = nn.Dropout(dropout)
        self.linear2 = nn.Linear(dim_feedforward, dim_model)
        self.norm1 = nn.LayerNorm(dim_model)
        self.norm2 = nn.LayerNorm(dim_model)
        self.norm3 = nn.LayerNorm(dim_model)
        self.dropout1 = nn.Dropout(dropout)
        self.dropout2 = nn.Dropout(dropout)
        self.dropout3 = nn.Dropout(dropout)
        self.activation = _get_activation_fn(feedforward_activation)
        self.pre_norm = pre_norm

    @staticmethod
    def _maybe_add(t: torch.Tensor, pos: torch.Tensor | None) -> torch.Tensor:
        return t if pos is None else t + pos

    def forward(
        self,
        x: torch.Tensor,
        encoder_out: torch.Tensor,
        decoder_pos_embed: torch.Tensor | None = None,
        encoder_pos_embed: torch.Tensor | None = None,
    ) -> torch.Tensor:
        skip = x
        if self.pre_norm:
            x = self.norm1(x)
        q = k = self._maybe_add(x, decoder_pos_embed)
        x = self.self_attn(q, k, value=x)[0]
        x = skip + self.dropout1(x)
        if self.pre_norm:
            skip = x
            x = self.norm2(x)
        else:
            x = self.norm1(x)
            skip = x
        x = self.multihead_attn(
            query=self._maybe_add(x, decoder_pos_embed),
            key=self._maybe_add(encoder_out, encoder_pos_embed),
            value=encoder_out,
        )[0]
        x = skip + self.dropout2(x)
        if self.pre_norm:
            skip = x
            x = self.norm3(x)
        else:
            x = self.norm2(x)
            skip = x
        x = self.linear2(self.dropout(self.activation(self.linear1(x))))
        x = skip + self.dropout3(x)
        if not self.pre_norm:
            x = self.norm3(x)
        return x


class ACTDecoder(nn.Module):
    def __init__(
        self,
        n_layers: int,
        dim_model: int,
        n_heads: int,
        dim_feedforward: int,
        dropout: float,
        feedforward_activation: str,
        pre_norm: bool,
    ) -> None:
        super().__init__()
        self.layers = nn.ModuleList(
            [
                ACTDecoderLayer(dim_model, n_heads, dim_feedforward, dropout, feedforward_activation, pre_norm)
                for _ in range(n_layers)
            ]
        )
        self.norm = nn.LayerNorm(dim_model)

    def forward(
        self,
        x: torch.Tensor,
        encoder_out: torch.Tensor,
        decoder_pos_embed: torch.Tensor | None = None,
        encoder_pos_embed: torch.Tensor | None = None,
    ) -> torch.Tensor:
        for layer in self.layers:
            x = layer(
                x,
                encoder_out,
                decoder_pos_embed=decoder_pos_embed,
                encoder_pos_embed=encoder_pos_embed,
            )
        return self.norm(x)


class _ACTInferenceCore(nn.Module):
    """严格对齐 LeRobot `ACT` 推理前向传播（忽略仅训练期使用的 vae_encoder）。"""

    def __init__(self, cfg: dict[str, Any]) -> None:
        super().__init__()
        self.cfg = cfg
        self.dim_model = int(cfg.get("dim_model", 512))
        self.n_heads = int(cfg.get("n_heads", 8))
        self.dim_feedforward = int(cfg.get("dim_feedforward", 3200))
        self.dropout = float(cfg.get("dropout", 0.1))
        self.activation = str(cfg.get("feedforward_activation", "relu"))
        self.pre_norm = bool(cfg.get("pre_norm", False))
        self.chunk_size = int(cfg.get("chunk_size", 50))
        self.latent_dim = int(cfg.get("latent_dim", 32))

        in_feats: dict[str, Any] = cfg.get("input_features") or {}
        out_feats: dict[str, Any] = cfg.get("output_features") or {}
        self.image_keys: list[str] = [k for k, v in in_feats.items() if v.get("type") == "VISUAL"]
        self.has_robot_state = "observation.state" in in_feats
        self.state_dim = int(in_feats["observation.state"]["shape"][0]) if self.has_robot_state else 0
        self.action_dim = int(out_feats["action"]["shape"][0])

        # 视觉主干（离线加载，weights=None，由 safetensors 恢复全部权重）
        backbone_name = str(cfg.get("vision_backbone", "resnet18"))
        replace_stride = [False, False, bool(cfg.get("replace_final_stride_with_dilation", False))]
        backbone_fn = getattr(torchvision.models, backbone_name)
        backbone_model = backbone_fn(
            replace_stride_with_dilation=replace_stride,
            weights=None,
            norm_layer=FrozenBatchNorm2d,
        )
        self.backbone = IntermediateLayerGetter(backbone_model, return_layers={"layer4": "feature_map"})
        backbone_out_ch = backbone_model.fc.in_features

        self.encoder = ACTEncoder(
            n_layers=int(cfg.get("n_encoder_layers", 4)),
            dim_model=self.dim_model,
            n_heads=self.n_heads,
            dim_feedforward=self.dim_feedforward,
            dropout=self.dropout,
            feedforward_activation=self.activation,
            pre_norm=self.pre_norm,
        )
        self.decoder = ACTDecoder(
            n_layers=int(cfg.get("n_decoder_layers", 1)),
            dim_model=self.dim_model,
            n_heads=self.n_heads,
            dim_feedforward=self.dim_feedforward,
            dropout=self.dropout,
            feedforward_activation=self.activation,
            pre_norm=self.pre_norm,
        )

        self.encoder_latent_input_proj = nn.Linear(self.latent_dim, self.dim_model)
        n_1d_tokens = 1
        if self.has_robot_state:
            self.encoder_robot_state_input_proj = nn.Linear(self.state_dim, self.dim_model)
            n_1d_tokens += 1
        self.encoder_1d_feature_pos_embed = nn.Embedding(n_1d_tokens, self.dim_model)

        self.encoder_img_feat_input_proj = nn.Conv2d(backbone_out_ch, self.dim_model, kernel_size=1)
        self.encoder_cam_feat_pos_embed = ACTSinusoidalPositionEmbedding2d(self.dim_model // 2)

        self.decoder_pos_embed = nn.Embedding(self.chunk_size, self.dim_model)
        self.action_head = nn.Linear(self.dim_model, self.action_dim)

    def forward(self, state: torch.Tensor, images: list[torch.Tensor]) -> torch.Tensor:
        batch_size = state.shape[0]
        latent_sample = torch.zeros((batch_size, self.latent_dim), dtype=torch.float32, device=state.device)

        encoder_in_tokens: list[torch.Tensor] = [self.encoder_latent_input_proj(latent_sample)]
        encoder_in_pos_embed: list[torch.Tensor] = list(
            self.encoder_1d_feature_pos_embed.weight.unsqueeze(1)
        )
        if self.has_robot_state:
            encoder_in_tokens.append(self.encoder_robot_state_input_proj(state))

        all_cam_features: list[torch.Tensor] = []
        all_cam_pos_embeds: list[torch.Tensor] = []
        for img in images:
            cam_features = self.backbone(img)["feature_map"]
            cam_pos_embed = self.encoder_cam_feat_pos_embed(cam_features).to(dtype=cam_features.dtype)
            cam_features = self.encoder_img_feat_input_proj(cam_features)
            # (B, C, H, W) -> (H*W, B, C)
            all_cam_features.append(cam_features.flatten(2).permute(2, 0, 1))
            all_cam_pos_embeds.append(cam_pos_embed.flatten(2).permute(2, 0, 1))

        encoder_in_tokens_t = torch.cat(
            [torch.stack(encoder_in_tokens, dim=0)] + all_cam_features,
            dim=0,
        )
        encoder_in_pos_embed_t = torch.cat(
            [torch.stack(encoder_in_pos_embed, dim=0)] + all_cam_pos_embeds,
            dim=0,
        )

        encoder_out = self.encoder(encoder_in_tokens_t, pos_embed=encoder_in_pos_embed_t)
        decoder_in = torch.zeros(
            (self.chunk_size, batch_size, self.dim_model),
            dtype=encoder_in_pos_embed_t.dtype,
            device=encoder_in_pos_embed_t.device,
        )
        decoder_out = self.decoder(
            decoder_in,
            encoder_out,
            encoder_pos_embed=encoder_in_pos_embed_t,
            decoder_pos_embed=self.decoder_pos_embed.weight.unsqueeze(1),
        )
        decoder_out = decoder_out.transpose(0, 1)  # (B, chunk_size, dim_model)
        return self.action_head(decoder_out)  # (B, chunk_size, action_dim)


class ACTPolicyRuntime:
    """加载本地 LeRobot ACT 检查点并执行单步/整块推理（CPU 友好，全配置驱动）。"""

    def __init__(self, pretrained_dir: Path, *, device: str = "cpu") -> None:
        self.pretrained_dir = Path(pretrained_dir)
        self.device = torch.device(device)
        cfg_path = self.pretrained_dir / "config.json"
        if not cfg_path.is_file():
            raise FileNotFoundError(f"缺少模型配置文件: {cfg_path}")
        self.config: dict[str, Any] = json.loads(cfg_path.read_text(encoding="utf-8"))
        if str(self.config.get("type", "")).lower() != "act":
            raise ValueError(f"当前推理引擎仅支持 ACT 策略，收到 type={self.config.get('type')!r}")

        self.chunk_size = int(self.config.get("chunk_size", 50))
        self.n_action_steps = int(self.config.get("n_action_steps", self.chunk_size))

        # 解析预处理（图像缩放尺寸、归一化模式与 eps）
        self.resize_hw: tuple[int, int] | None = None
        self.norm_eps = 1e-8
        self.norm_map: dict[str, str] = dict(self.config.get("normalization_mapping") or {})
        pre_stats_file: Path | None = None
        post_stats_file: Path | None = None

        pre_cfg_path = self.pretrained_dir / "policy_preprocessor.json"
        if pre_cfg_path.is_file():
            pre_cfg = json.loads(pre_cfg_path.read_text(encoding="utf-8"))
            for step in pre_cfg.get("steps") or []:
                rname = step.get("registry_name", "")
                scfg = step.get("config") or {}
                if rname == "image_crop_resize_processor" and scfg.get("resize_size"):
                    rs = scfg["resize_size"]
                    self.resize_hw = (int(rs[0]), int(rs[1]))
                elif rname == "normalizer_processor":
                    self.norm_eps = float(scfg.get("eps", 1e-8))
                    if scfg.get("norm_map"):
                        self.norm_map.update(scfg["norm_map"])
                    if step.get("state_file"):
                        pre_stats_file = self.pretrained_dir / str(step["state_file"])

        post_cfg_path = self.pretrained_dir / "policy_postprocessor.json"
        if post_cfg_path.is_file():
            post_cfg = json.loads(post_cfg_path.read_text(encoding="utf-8"))
            for step in post_cfg.get("steps") or []:
                if step.get("registry_name") == "unnormalizer_processor" and step.get("state_file"):
                    post_stats_file = self.pretrained_dir / str(step["state_file"])

        self.model = _ACTInferenceCore(self.config)
        self.image_keys = list(self.model.image_keys)
        if not self.image_keys:
            raise ValueError("ACT 模型配置未定义任何视觉输入特征")

        # 确定目标视觉尺寸（优先预处理器 resize_size，回退 config.input_features）
        if self.resize_hw is None:
            shp = self.config["input_features"][self.image_keys[0]]["shape"]
            self.resize_hw = (int(shp[1]), int(shp[2]))

        # 加载主模型权重（去除 `model.` 前缀，忽略仅训练期使用的 `vae_encoder*` 权重）
        raw_weights = load_file(str(self.pretrained_dir / "model.safetensors"), device="cpu")
        inference_state: dict[str, torch.Tensor] = {}
        for k, v in raw_weights.items():
            clean_k = k[6:] if k.startswith("model.") else k
            if clean_k.startswith("vae_encoder"):
                continue
            inference_state[clean_k] = v
        missing, unexpected = self.model.load_state_dict(inference_state, strict=True)
        if missing or unexpected:
            raise RuntimeError(f"ACT 权重键不匹配: missing={missing}, unexpected={unexpected}")
        self.model.to(self.device)
        self.model.eval()

        # 加载归一化与反归一化统计张量
        self._pre_stats: dict[str, torch.Tensor] = {}
        if pre_stats_file and pre_stats_file.is_file():
            self._pre_stats = {k: v.to(self.device, dtype=torch.float32) for k, v in load_file(str(pre_stats_file), device="cpu").items()}
        self._post_stats: dict[str, torch.Tensor] = {}
        if post_stats_file and post_stats_file.is_file():
            self._post_stats = {k: v.to(self.device, dtype=torch.float32) for k, v in load_file(str(post_stats_file), device="cpu").items()}
        elif self._pre_stats:
            self._post_stats = self._pre_stats

    def state_stats(self) -> tuple[list[float], list[float]] | None:
        """返回模型训练期 observation.state 的 (mean, std) 统计向量（6 维），用于启动姿态分布对齐。"""
        mean = self._pre_stats.get("observation.state.mean")
        std = self._pre_stats.get("observation.state.std")
        if mean is None or std is None or mean.numel() < 6 or std.numel() < 6:
            return None
        return (
            [float(x) for x in mean.detach().cpu().tolist()[:6]],
            [float(x) for x in std.detach().cpu().tolist()[:6]],
        )

    def _normalize(self, key: str, ftype: str, tensor: torch.Tensor) -> torch.Tensor:
        mode = str(self.norm_map.get(ftype, "MEAN_STD")).upper()
        if mode == "IDENTITY":
            return tensor
        if mode == "MEAN_STD":
            mean = self._pre_stats.get(f"{key}.mean")
            std = self._pre_stats.get(f"{key}.std")
            if mean is not None and std is not None:
                return (tensor - mean) / (std + self.norm_eps)
        elif mode == "MIN_MAX":
            mn = self._pre_stats.get(f"{key}.min")
            mx = self._pre_stats.get(f"{key}.max")
            if mn is not None and mx is not None:
                return 2.0 * (tensor - mn) / (mx - mn + self.norm_eps) - 1.0
        return tensor

    def _unnormalize_action(self, action: torch.Tensor) -> torch.Tensor:
        mode = str(self.norm_map.get("ACTION", "MEAN_STD")).upper()
        if mode == "IDENTITY":
            return action
        if mode == "MEAN_STD":
            mean = self._post_stats.get("action.mean")
            std = self._post_stats.get("action.std")
            if mean is not None and std is not None:
                return action * (std + self.norm_eps) + mean
        elif mode == "MIN_MAX":
            mn = self._post_stats.get("action.min")
            mx = self._post_stats.get("action.max")
            if mn is not None and mx is not None:
                return (action + 1.0) * 0.5 * (mx - mn + self.norm_eps) + mn
        return action

    def _prepare_image_tensor(self, image_rgb_or_jpeg: bytes | np.ndarray | Image.Image) -> torch.Tensor:
        if isinstance(image_rgb_or_jpeg, (bytes, bytearray)):
            with Image.open(io.BytesIO(image_rgb_or_jpeg)) as im:
                arr = np.asarray(im.convert("RGB"), dtype=np.uint8)
        elif isinstance(image_rgb_or_jpeg, Image.Image):
            arr = np.asarray(image_rgb_or_jpeg.convert("RGB"), dtype=np.uint8)
        else:
            arr = np.asarray(image_rgb_or_jpeg, dtype=np.uint8)
        # (H, W, 3) -> (1, 3, H, W) float32 [0, 1]
        t = torch.from_numpy(arr.copy()).permute(2, 0, 1).unsqueeze(0).to(device=self.device, dtype=torch.float32) / 255.0
        if self.resize_hw is not None and (t.shape[2], t.shape[3]) != self.resize_hw:
            # 对齐 torchvision v2 Resize(antialias=True, bilinear)
            t = F.interpolate(t, size=self.resize_hw, mode="bilinear", align_corners=False, antialias=True)
        return t

    @torch.inference_mode()
    def predict_chunk(
        self,
        state_vec: list[float] | np.ndarray,
        image_input: bytes | np.ndarray | Image.Image,
    ) -> tuple[np.ndarray, float]:
        """输入当前 6 维实测状态与腕部 RGB 图像，输出反归一化后的 (chunk_size, 6) 动作块及推理耗时(ms)。"""
        t0 = time.monotonic()
        st = torch.tensor(state_vec, dtype=torch.float32, device=self.device).unsqueeze(0)
        st_norm = self._normalize("observation.state", "STATE", st)

        img_t = self._prepare_image_tensor(image_input)
        imgs_norm = [self._normalize(cam_key, "VISUAL", img_t) for cam_key in self.image_keys]

        act_norm = self.model(st_norm, imgs_norm)  # (1, chunk_size, 6)
        act = self._unnormalize_action(act_norm)[0].detach().cpu().numpy()
        infer_ms = round((time.monotonic() - t0) * 1000.0, 1)
        return act, infer_ms
