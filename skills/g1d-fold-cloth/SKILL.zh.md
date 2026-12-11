---
name: g1d-fold-cloth
description: 使用 G1-D 双臂、Dex1 夹爪和当前头腕图像折叠平铺短袖上衣，支持检查环境并查询执行进度。
license: Apache-2.0
---
# 折叠平铺上衣

[English](SKILL.md)

阅读[任务流程](references/TASK_FOLD_CLOTH.zh.md)和[现场操作要求](safety.zh.md)。在技能目录运行 `bash g1d check-env`，由现场操作者准备上衣并启动已标定的服务。执行 `bash g1d fold observe`，打开返回的图像，在头部左幅图像中选取抓取点和落点。按 `bash g1d fold state` 报告的阶段及子阶段发起动作。

每次提交一个动作，保存请求标识并查询回执。用腕部和头部图像确认布料已经夹住，再移动夹持点。已完成的动作若缺少图像，重新观察即可。执行结果不确定时查询原请求；运动故障由现场操作者检查当前姿态。详见[动作接口](references/API.zh.md)。
