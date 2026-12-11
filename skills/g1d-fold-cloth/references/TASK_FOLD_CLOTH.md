# Folding sequence

[中文](TASK_FOLD_CLOTH.zh.md)

Lay the shirt flat with the collar facing the robot and both sleeves extended. For each grasp, approach above the feature, refine its position from fresh images, close the pads and inspect the short lift. For a supported landing the hands stay closed through the transfer, then open and retreat. Obtain new images after each action. Minor wrinkles are acceptable when the fold covers the intended layer.

| Stage | Visual decision and completion |
|---|---|
| Right sleeve | Choose the outer cuff tip. Land just across the sleeve crease onto the torso. Confirm that the released cuff rests across the crease. |
| Left sleeve | Locate the free left cuff after the right landing. Preserve the completed fold and repeat the cuff transfer. |
| Collar fold | Choose both shoulder edges where the folded sleeves overlap the body. Hold both layers, lift them together and align the landing with the far hem corners. |
| Rotate stack | Mark a directed edge, stack centre and a layered right-hand contact patch. After each open-finger sweep, mark that same edge again. Continue to a quarter-turn clockwise. |
| Stack fold | Grasp the current near corners with both hands. Lift from the measured grips and align the near layer with the far corners. |
| Relocate | Select the centre of the folded stack and a clear destination to the right. Execute one open-gripper push; the arms then return to the measured ready posture. |
| Verify | Inspect the released stack in the final image, then confirm completion. |

The public defaults are in assets/config/fold_parameters.json. The control tick is 50 Hz, TCP speed cap 0.240 m/s, sleeve lift 0.020 m, sleeve transfer crest 0.030 m and right inward travel limit 0.185 m. The first and second body folds use crest offsets of 0.200 m and 0.160 m above the calibrated contact height. The opening rotation stroke is 60 degrees, subsequent corrections are bounded by 65 degrees and visual acceptance is within 3 degrees of 90. Final push travel is bounded at 0.400 m. Positions and offsets are expressed in the fixed base frame.
