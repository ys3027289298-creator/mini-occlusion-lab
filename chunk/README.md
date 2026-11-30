# chunk

地形切块：按 `D(s)*C_chunk(s) + C_seam(s)` 求块大小的极小值，
再用坡度上限 `s <= h/tan(theta)` 卡住。`make test` 跑自检。
