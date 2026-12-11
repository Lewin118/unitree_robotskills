# 叠衣动作接口

[English](API.md)

用 `bash g1d fold state` 查看阶段与子阶段。`observe` 写入三张 JPEG 并返回路径。标注采用头部左幅图像，u 向右增大，v 向下增大，范围均为 [0, 1]。腕部图像用于确认抓取。现场单应矩阵将图像点映射到基座系 XY，单位为米。

```bash
bash g1d fold act right_sleeve '{"phase":"approach","right":{"grasp":[0.32,0.52]}}' --request-id sleeve-right-approach
bash g1d fold status sleeve-right-approach
```

示例坐标只用于说明格式，执行时从当前图像取点。省略标识时，CLI 在发送前输出生成的请求标识。通信中断后，可用相同标识和内容查回回执。完成回执含下一阶段；调用 `observe` 获取最新图像。

| 动作 | 输入 |
|---|---|
| right_sleeve、left_sleeve | approach 填当前一侧的 grasp 点；观察悬停位置后，grasp 填修正后的抓取点。确认夹持后，在 land 子阶段填写该侧 land 点。 |
| collar_fold、stack_fold | 同样经过三个子阶段，提供 left 和 right 两个对象。双侧 land 点对应布料远侧边缘。 |
| rotate_stack | 提供 edge_start、edge_end、pivot 和 contact 四个 UV 点。各次观测跟踪同一条有向布边。对齐后自动推进。 |
| relocate_stack | 提供 center 和 destination 两个 UV 点。右侧张开夹爪接触衣叠，推移后撤离。 |
| verify_stack | 目视确认后传入 folded 为 true。 |

悬停或夹持核验未通过时，可重新发送 `approach` 张开夹爪并重新对准后再执行 `grasp`。动作失败时查看原回执，按现场操作说明处置。请求状态在当前服务进程内保存。HTTP 接口为 GET /state、GET /observe、POST /act、GET /status/<request_id>。
