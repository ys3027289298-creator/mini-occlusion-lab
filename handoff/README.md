# handoff

`make test` 跑自检。

剔除结果与渲染队列之间的交接层。输出不是布尔值，而是：

- `visible[]` / `margin_reject[]` —— 剔除结果（边距拒绝单独成集，队列直接丢弃）
- `forced[]` —— 强制绘制列表，分 `HO_SRC_HERO`、`HO_SRC_SHADOW` 两类

强制列表按 `cap = budget * cull_rate / cost` 截断，主角优先保留。结果带 `frame`
时间戳，队列侧用 `ho_align()` 判断能否使用。实测数字见测试输出。
