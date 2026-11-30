# fpdet

证明 PC / 手机可见集差异是否来自浮点求值。同一份 `box_vs_plane`，三条求值路径
（严格 binary32、FMA 融合、double 累加）跑逐位相同的输入，找出判定开始分歧的
临界区间，并与误差界 `2·γ_6·S` 对照。

`make test` 跑自检。`band_*` 与 `theoretical_*` 两行可直接比较。
