# Folding API

[中文](API.zh.md)

Use `bash g1d fold state` for the stage and phase. `observe` writes the three JPEGs and returns their paths. The frame for all annotations is the left head image: u increases rightward and v downward, each normalized to [0, 1]. Use wrist views to judge capture. A site homography converts head coordinates to base-frame XY, in metres.

```bash
bash g1d fold act right_sleeve '{"phase":"approach","right":{"grasp":[0.32,0.52]}}' --request-id sleeve-right-approach
bash g1d fold status sleeve-right-approach
```

The numbers above illustrate the payload. Use the current image. Omit the optional ID for a generated one; the CLI prints it before transmission. Reuse the same ID and payload to recover a receipt after a transport interruption. A completed receipt gives the next stage. After action completion call `observe` for fresh images.

| Action | Input |
|---|---|
| right_sleeve, left_sleeve | Send approach with the active side's grasp point. Inspect the hover, then send grasp with the refined point. After verifying capture, send land with that side's landing point. |
| collar_fold, stack_fold | Same three phases, with both left and right objects. In the land phase both targets refer to the far cloth edge. |
| rotate_stack | edge_start, edge_end, pivot and contact, each a UV pair. Track the same directed physical edge through successive observations. Each action measures rotation; when aligned it advances without another stroke. |
| relocate_stack | center and destination, each a UV pair. The right open gripper contacts the stack, pushes and retreats. |
| verify_stack | folded set to true after visual inspection. |

For land, replace the side object's grasp field with land. If hover or capture verification fails, send `approach` again to reopen and re-align before `grasp`. On a failed action, inspect the receipt error and use the operator procedure in safety.md. Request state is retained for the life of the service. The local HTTP resources are GET /state, GET /observe, POST /act and GET /status/<request_id>.
