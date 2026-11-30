# mini-occlusion-lab

遮挡剔除基础模块，C 实现，每目录独立构建可自测。

| 目录 | 内容 |
|---|---|
| `hzb/` | 层级深度缓冲构建、保守可见性测试 |
| `frustum/` | 平面测试、AABB 与视锥相交 |
| `lod/` | 投影尺寸、层级选择、滞回 |
| `bench/` | 确定性回放台架：同步 vs 异步排序缓存的交叉预算 B\*、容差 K |

结论：分界帧预算 **B\* ≈ 3.6 ms**，可接受差异 **K = 2 物体/帧**（推导与原始数据见
`bench/README.md` 和 `artifacts/bench/decision.json`）。
