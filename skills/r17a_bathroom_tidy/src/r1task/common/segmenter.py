"""SAM3 text-prompted instance masks for the wrist camera.

Needs the ``sam3`` package and its weights (``sam3.pt`` + ``bpe_simple_vocab_16e6.txt.gz``) in R1_SAM3_DIR
(default ~/.cache/r1task/sam3). Only settings.segment = "sam3" and the stage-one memory-map scan load it.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

SAM3_DIR = Path(os.environ.get("R1_SAM3_DIR") or Path.home() / ".cache" / "r1task" / "sam3")
MIN_SCORE = 0.6
MAX_AREA = 0.25


class ArmSegmenter:
    """SAM3 text-prompted masks."""

    def __init__(self, device: str = "cuda"):
        import torch
        from sam3.model.sam3_image_processor import Sam3Processor
        from sam3.model_builder import build_sam3_image_model

        for f in ("sam3.pt", "bpe_simple_vocab_16e6.txt.gz"):
            if not (SAM3_DIR / f).is_file():
                raise SystemExit(f"缺 {SAM3_DIR / f}：sam3.pt 从 ModelScope facebook/sam3 下载，词表取自 open_clip 包；"
                                 "或设 R1_SAM3_DIR")
        self.torch = torch
        dev = device if torch.cuda.is_available() else "cpu"
        model = build_sam3_image_model(bpe_path=str(SAM3_DIR / "bpe_simple_vocab_16e6.txt.gz"),
                                       checkpoint_path=str(SAM3_DIR / "sam3.pt"), load_from_HF=False, device=dev)
        self.proc = Sam3Processor(model, device=dev, confidence_threshold=0.3)   # filtered per call

    def instances(self, image: np.ndarray, prompt: str, min_score: float = MIN_SCORE,
                  max_area: float = MAX_AREA) -> list[tuple[np.ndarray, float]]:
        """[(mask, score)] of the ``prompt`` instances in an RGB image, best first."""
        from PIL import Image

        with self.torch.autocast("cuda", dtype=self.torch.bfloat16, enabled=self.torch.cuda.is_available()):
            state = self.proc.set_image(Image.fromarray(image))
            self.proc.reset_all_prompts(state)
            out = self.proc.set_text_prompt(prompt, state)
        masks = out["masks"].squeeze(1).cpu().numpy() if len(out["masks"]) else np.zeros((0,) + image.shape[:2], bool)
        scores = out["scores"].float().cpu().numpy()
        found = [(m, float(s)) for m, s in zip(masks, scores) if s >= min_score and m.mean() <= max_area]
        return sorted(found, key=lambda x: -x[1])
