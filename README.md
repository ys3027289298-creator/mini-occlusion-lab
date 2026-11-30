# mini-occlusion-lab

遮挡剔除基础模块，C 实现，每目录独立构建可自测。

| 目录 | 内容 |
|---|---|
| `hzb/` | 层级深度缓冲构建、保守可见性测试 |
| `frustum/` | 平面测试、AABB 与视锥相交 |
| `lod/` | 投影尺寸、层级选择、滞回 |
| `stale/` | 隔帧重建：纹素阈值、fresh/stale 判决 oracle、全局污染估计 |
