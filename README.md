# Doole_ur7e

**简体中文** · [English](README.en.md)

**UC Berkeley · EECS 106A 期末项目 · Introduction to Robotics**

Doole_ur7e 是一个从数字图像到纸面笔迹的机械臂绘画系统。UR7e 夹持画笔，腕部 Intel RealSense D435i 识别纸张上的四个 ArUco 标记，ROS 2 Humble 与 MoveIt 将图像转换成机械臂可以执行的绘画动作。

**[项目网站](https://baymax-draws-berkeley.xiaharrold2004.chatgpt.site/)**

## 真机绘制《蒙娜丽莎》

UR7e 用 73 笔绘出肖像。35 秒影片保留了成员的原速请求，随后以 21.1 倍速展示完整绘画过程。

[![播放蒙娜丽莎真机演示](docs/assets/mona-lisa-cover.jpg)](https://baymax-draws-berkeley.xiaharrold2004.chatgpt.site/media/portrait-chapter.mp4)

[播放蒙娜丽莎真机演示](https://baymax-draws-berkeley.xiaharrold2004.chatgpt.site/media/portrait-chapter.mp4) · [仓库内的 MP4](docs/assets/mona-lisa.mp4)

## 从图像到纸面

1. **准备图像。** 选择本地图像，或通过可选的 Baymax 交互生成并确认图像。系统从图像提取轮廓，转换为有抬笔和落笔动作的笔画序列。
2. **定位绘图区。** 腕部相机读取 A4 纸上的四个 ArUco 标记。系统把相机估计的纸面位姿转换到机械臂底座坐标系，并将笔画映射到中央 120 × 120 mm 绘图区。
3. **规划并绘画。** 将每条笔画转换为笔尖目标，加入悬空移动和抬笔动作。MoveIt 计算并检查完整轨迹，UR 轨迹控制器执行绘画。

## 从固定起点绘画

每次绘画先返回保存的六关节起点，再由腕部相机采集 12 帧四码观测，更新纸面位置与朝向。程序将笔画包围盒的中心对齐四码中心。高对比线稿可沿连续轮廓描边，绘画轨迹采用五次插值平滑启停。

2026 年 12 月 3 日，UR7e 完整执行了《蒙娜丽莎》的 73 笔线稿。控制器报告 499 个轨迹点、路径完成率 100%，规划时长约 9 分 7 秒。本次四角最大高度偏差为 2.06 mm，低于 3 mm 容差。纸面配准、该次试画的 4 mm 落笔修正和记录方法见[真机运行指南](START.md)。
