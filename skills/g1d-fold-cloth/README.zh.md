# G1-D 双臂叠衣

[English](README.md) · [Agent 指令](SKILL.zh.md)

将短袖上衣平铺在桌面，领口朝向机器人。视觉 Agent 在头部图像上标记布料特征，用腕部图像检查接触。服务根据现场标定计算目标，预检双臂轨迹并执行。

## 安装

使用 Linux 和 Python 3.10 或更高版本，按宇树 SDK 的要求安装 Cyclone DDS。在技能目录执行以下命令。

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
mkdir -p local
cp assets/config/scene.example.json local/scene.json
cp .env.example .env
```

从[宇树官方模型目录](https://github.com/unitreerobotics/unitree_ros/tree/9f64f72886f224f1b9fb040aac9fa80c68864c99/robots/g1_d_description)取得与当前 G1-D 和 Dex1 相符的模型及网格。将 `model.urdf` 指向 `g1_d_with_dex1_1.urdf`，保留网格的相对位置。配置文件中的模型路径相对该配置文件解析。

## 现场标定

1. 固定底座与升降高度，在模型配置中填写非手臂关节的现场参考值。连续轮轴使用弧度。测量两级升降轴和腰部位置，选择覆盖工作开度的手指几何。核对 DDS 网卡及内置 Dex1 的控制话题。
2. 以两指内侧夹持中心为 TCP，测量两侧腕部到 TCP 的刚体变换。将适于该桌面的实测抓取姿态填入 `grasp_rpy_rad`，使用基座系 XYZ 欧拉角和弧度。按左、右顺序记录张开和夹持布料时的电机位置，根据实测响应设置容差。
3. 固定头部，在水平桌面选取至少四个分散标记，测量基座系 XY 米制坐标。在头部双目图像的**左半幅**读取归一化 UV，使用 `cv2.findHomography(uv, xy)` 拟合映射，以第五个点检查结果。填写桌面高度、可用矩形范围和布料接触时的 TCP 高度，并实测张开夹爪的桌面间隙。
4. 填写相机服务地址，核对头部和两腕图像对应关系。启动前让双手在准备位张开，并确认回程空间畅通。移放结束后服务将回到启动时记录的姿态。

## 运行

```bash
bash g1d check-env
bash g1d serve --real
```

现场操作者输入 `START` 后，在另一个终端执行 `bash g1d fold observe`。按[叠衣流程](references/TASK_FOLD_CLOTH.zh.md)和[动作接口](references/API.zh.md)执行，操作前阅读[停止与接管说明](safety.zh.md)。服务仅监听回环地址，观测图像写入本地 `runs/`。

离线测试命令为 `python3 -m unittest discover -s tests`。演示视频来自既有实机试验。独立服务根据当前场景计算目标，需要在部署现场验证。
