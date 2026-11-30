# stale

隔帧重建深度图的安全性分析。`make test` 跑自检，全部输出为确定性结果。

## 三个问题对应三组输出

1. **逐物体纹素阈值与超标比例**
   - 一纹素世界尺寸 `g(z) = z / f`（针孔相机，`f = H / (2 tan(FOV_Y/2))`，单位像素）。
     深度方向用 `Δz = g(z) / (∂z_n/∂z)`，非线性深度下近平面附近要单独算。
   - 每个物体投影帧间位移（纹素），统计 `over_one_texel_pct`。
2. **fresh/stale 判决 oracle**：同一帧位置分别对上一帧缓冲（stale）和本帧缓冲
   （fresh）做同一个 box 可见性查询，统计 `decision_flip_pct`、`false_cull`
   （危险：被错误剔除）与 `false_visible`（保守：多画）。自身写过的纹素做 mask，
   隔离出"别人的旧深度"对本查询的影响。
3. **全局污染**
   - ground truth：`owner[t]` 逐纹素变化的纹素占比（`contam_texel_pct_*`）。
   - 运行时粗筛查：所有运动物体的屏幕扫掠矩形并集，按 HZB 粗层查询 footprint
     膨胀。`swept_screen_recall` 恒为 1（断言保证），精度低——它是"哪些查询
     不能信旧缓冲"的保守集合，不是污染规模估计。
   - 精确计数：两缓冲逐纹素 diff（真机上的旧 owner map / 运动矢量通路）。
   - `bystander_flips`：自身位移为 0、仅因邻居污染而翻转的判决。对抗场景中
     两个静态旁观者分别触发 false cull 和 false visible，证明逐物体阈值无法
     单独保证安全。

## 场景

- `adversarial`：手工构造，快速小遮挡体一帧移动 26 纹素横穿两个静态物体，
  机制级断言。
- `static_control` / `slow_scene` / `mixed_scene`：140 个确定性合成物体，
  给比例统计用；换成真实场景时把速度/包围盒/相机参数接到同一套公式即可。
