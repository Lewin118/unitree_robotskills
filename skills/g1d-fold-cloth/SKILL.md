---
name: g1d-fold-cloth
description: Fold a flat short-sleeved shirt on a Unitree G1-D with Dex1 grippers using current head and wrist images. Use for shirt folding, checking the setup and inspecting folding progress.
license: Apache-2.0
---
# Fold a flat shirt

[中文](SKILL.zh.md)

Read [the task](references/TASK_FOLD_CLOTH.md) and [operator requirements](safety.md). From the skill directory, run `bash g1d check-env`. The operator prepares the shirt and starts the calibrated service. Call `bash g1d fold observe` and open the returned images. Choose grasp and landing cues in the normalized left head image. Follow the stage and fold phase reported by `bash g1d fold state`.

Submit one action at a time. Keep its request ID and poll the receipt to completion. Use the wrist and head views to check cloth capture before moving a held layer. If the result image is unavailable after completion, obtain a fresh observation. On a failed or uncertain motion, query the receipt and have the operator inspect the current pose. See [API](references/API.md).
