# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Trần Duy Mạnh
- MSSV: 2A202603998
- Repo: https://github.com/TDM414/K5-L3-Track4-DAY25-TranDuyManh-2A202603998-ROBOT

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | `O v_ref 0.6 m/s trong phong 10x10 m, minh doan A* + lam muot hoac RRT* + lam muot o l_d = 0.6 m se dat ti le toi dich cao nhat va thoi gian TB nho nhat, vi lam muot giam goc gat 45-90 do con l_d = 1.0 m de cat goc va cham va l_d = 0.3 m de dao dong.` | Ở `v_ref = 0,6 m/s` trên 5 seed tuning, cặp thắng theo metric (tỉ lệ tới đích, rồi thời gian TB) là `A* + làm mượt` với `l_d = 0,3 m` (`5/5`, thời gian TB `13,98 s`). `A*` (`l_d = 0,6 m` va chạm `3/5`, `l_d = 1,0 m` va chạm `4/5`), `A* + làm mượt` (`l_d = 0,6 m` va chạm `1/5`, `l_d = 1,0 m` va chạm `3/5`), `RRT*` (`l_d = 1,0 m` va chạm `1/5`) và `RRT* + làm mượt` (`l_d = 1,0 m` va chạm `2/5`) là các cặp bị va chạm. | Đúng một phần (đúng planner thắng và cơ chế cắt góc ở `l_d = 1,0 m`, sai ở `l_d` tối ưu) | Làm mượt A* thực sự giảm góc gắt và rút thời gian TB (`13,98 s` so với `14,38 s` của A* thô ở `l_d = 0,3 m`, `v_ref = 0,6 m/s`), nhưng ở `l_d = 0,6 m` đường bám sát biên phồng `0,25 m` của A* chỉ còn lề an toàn `0,05 m` nên một cú cắt góc nhỏ cũng khiến robot chạm vật cản (`1/5` va chạm trên `A* + làm mượt`, `3/5` trên `A*`). Ngược lại, ở `l_d = 0,3 m`, path đã được lấy mẫu lại `0,05 m` nên robot bám rất sát (`CTE rms` trung vị `0,026 m`), không dao động mà tránh va chạm `5/5`. |
| B | `Tren hanh lang zig-zag o v_ref 0.6 m/s, minh doan ranh gioi toi dich va va cham nam quanh l_d ty le thuan voi be rong W (khoang l_d <= W/2), vi pure pursuit bam day cung toi diem cach l_d nen khi l_d lon o goc cua gat, quy dao cat sat tuong trong va cham.` | Trên 5 seed tuning ở `v_ref = 0,6 m/s`, ranh giới giữa vùng `5/5` tới đích và vùng va chạm tăng tuyến tính theo `W`: tại `W = 0,6; 0,8; 1,0; 1,2; 1,4 m`, `l_d` lớn nhất còn đạt `5/5` lần lượt là `0,4; 0,6; 0,8; 1,0; 1,2 m` (tức xấp xỉ `l_d <= W - 0,2 m`), và tới `W = 1,6 m` vẫn đạt `5/5` ở `l_d = 1,4 m`. | Đúng xu hướng tuyến tính và cơ chế cắt góc, sai hệ số (`W - 0,2` thay vì `W/2`) | Chênh lệch hệ số vì bán kính robot `R = 0,2 m` đóng vai trò hằng số trừ ở biên (`W/2 - 0,2`) và khoảng cắt góc của cung pure pursuit quanh đỉnh cua xấp xỉ một nửa khoảng `l_d` (hệ số hình học `~0,41` ở góc cua `110°` cộng động học giới hạn gia tốc góc `A_W`), nên ranh giới thực dịch lên gần `l_d ≈ W - 0,2 m` thay vì `W/2`. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: `117/200` điểm với tới được, sai số FK lớn nhất `3.78e-16` m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (`0,1 m ≤ r ≤ 0,7 m` với `l1 = 0,4 m`, `l2 = 0,3 m`): `117`.
- Điểm `(0,5; 0,2)`: có **2 nghiệm IK** vì `r = √(0,5² + 0,2²) = √0,29 ≈ 0,5385 m` nằm chặt trong `(0,1; 0,7) m`, cho `cos(q2) = (0,29 - 0,16 - 0,09) / (2 · 0,4 · 0,3) = 1/6 ∈ (-1, 1)` nên `q2 = ±arccos(1/6) ≈ ±1,4033 rad`:
  - `elbow_up` (`q2 <= 0`): `(q1, q2) ≈ (0,9620; -1,4033) rad`
  - `elbow_down` (`q2 >= 0`): `(q1, q2) ≈ (-0,2010; +1,4033) rad`
- Một vật cản điểm sau khi làm phồng `0,25 m` (`ROBOT_RADIUS + 0,05 = 0,2 + 0,05`) trên lưới `0,05 m` chiếm **81 ô**. Phép tính: điều kiện tâm ô nằm trong đĩa bán kính `0,25 m` là `(di · 0,05)² + (dj · 0,05)² ≤ 0,25² ⇔ di² + dj² ≤ 25` với `di, dj ∈ [-5, 5]`; liệt kê theo `|di|` từ `0` đến `5` cho số giá trị `dj` thỏa mãn lần lượt là `11 + 2·(9 + 9 + 9 + 7 + 1) = 81` ô.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref = 0,6 m/s`. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 (0 va chạm), 14,38 s | 2/5 (3 va chạm), 16,85 s | 1/5 (4 va chạm), 16,95 s | 14,74 ms | 14,573 |
| A* + làm mượt | 5/5 (0 va chạm), 13,98 s | 4/5 (1 va chạm), 15,33 s | 2/5 (3 va chạm), 15,60 s | 25,91 ms | 10,508 |
| RRT* | 5/5 (0 va chạm), 15,25 s | 5/5 (0 va chạm), 15,69 s | 4/5 (1 va chạm), 16,35 s | 302,63 ms | 6,553 |
| RRT* + làm mượt | 5/5 (0 va chạm), 15,22 s | 5/5 (0 va chạm), 15,63 s | 3/5 (2 va chạm), 16,82 s | 274,56 ms | 9,866 |

- Cặp được chọn trên seed tuning (theo metric tỉ lệ tới đích rồi thời gian TB ở `v_ref = 0,6 m/s`): `astar_smooth`, `l_d = 0,3 m`. Trên 5 seed eval ở `v_ref = 0,6 m/s`: tới đích `5/5`, thời gian TB `12.55` s, CTE rms trung vị `0.027` m, khoảng hở nhỏ nhất `0.056` m.
- Thời gian lập kế hoạch (trên 5 seed tuning): `A*` có trung vị `14,74 ms` (với `n_expanded` từ `825` đến `3874` ô, trung vị `2272` ô) và `A* + làm mượt` là `25,91 ms`; trong khi `RRT*` tốn `302,63 ms` và `RRT* + làm mượt` tốn `274,56 ms` (đều mở rộng `n_nodes` trong khoảng `889–959` nút qua `1500` vòng lặp có kiểm tra va chạm đoạn thẳng và nối lại hàng xóm). Như vậy `A*` nhanh hơn `RRT*` khoảng `10–20×` theo thời gian lập kế hoạch trung vị trong bản đồ 10 × 10 m phân giải `0,05 m`.
- Cơ chế của các lượt va chạm: A* (và shortcut) bám sát biên lưới đã làm phồng `inflate = 0,25 m`, nên khoảng hở thực từ mép robot tới vật cản dọc đoạn thẳng gần góc chỉ vào khoảng `0,25 - 0,20 = 0,05 m`. Khi `l_d` tăng từ `0,3 m` lên `0,6 m` và `1,0 m` ở `v_ref = 0,6 m/s`, `CTE rms` trung vị trên `A* + làm mượt` tăng vọt từ `0,026 m` lên `0,064 m` và `0,148 m`, kéo `min_clearance` tối thiểu tụt từ `+0,045 m` xuống `-0,001 m` và `-0,020 m`. Với `RRT*` ở `l_d = 0,6 m`, các nút lấy mẫu ngẫu nhiên giữ đường đi xa góc vật cản hơn (`min_clearance` nhỏ nhất `0,039 m > 0`), nhưng tới `l_d = 1,0 m` sai số bám dây cung `CTE rms = 0,138 m` vẫn lớn hơn biên lề `0,05 m` nên vẫn có `1/5` lượt va chạm (`min_clearance = -0,008 m`). Tính gần đúng cho góc rẽ `90°` trên đường `A*`: với dây cung `l_d = 0,6 m`, độ võng vào trong góc khoảng `l_d / (2√2) ≈ 0,212 m` vượt xa lề dự phòng `0,05 m` nếu robot chưa kịp quay xong quanh góc vật cản.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref = 0,6 m/s`. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn (m) | Eval (tới đích, TB s) |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 (18,46 s) |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 (18,28 s) |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 | 5/5 (18,15 s) |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 | 5/5 (18,05 s) |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 (18,06 s) |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 (18,06 s) |

- Quan hệ gần đúng của ranh giới: trên lưới TN B ở `v_ref = 0,6 m/s`, vùng đạt `5/5` tới đích thỏa mãn xấp xỉ **`l_d ≲ W - 0,2` m** (với `W = 0,6 → l_d ≤ 0,4 m`; `W = 0,8 → 0,6 m`; `W = 1,0 → 0,8 m`; `W = 1,2 → 1,0 m`; `W = 1,4 → 1,2 m`; và tại `W = 1,2 m, l_d = 1,2 m` rớt còn `1/5`, `W = 1,4 m, l_d = 1,4 m` còn `4/5`).
- Giải thích hình học: khi bám tâm hành lang, khoảng cách từ tâm đường tới mép tường là `W/2`, nên khoảng hở từ mép robot (bán kính `R = 0,2 m`) tới tường chỉ còn `W/2 - 0,2 m`. Tại một góc cua gấp góc `θ` (trong 5 seed tuning `corridor_world`, góc cua đạt tới `θ ≈ 109,6°`), dây cung nối thẳng hai điểm cách đều đỉnh cua với độ dài `l_d` có trung điểm lấn vào phía tường trong so với tâm hành lang một đoạn `d_cắt = (l_d / 2) · sin(θ/2)`. Với `θ = 110°`, `d_cắt ≈ 0,410 · l_d` (với `θ = 90°`, `d_cắt = l_d / (2√2) ≈ 0,354 · l_d`). Do robot quay theo cung tròn liên tục có giới hạn gia tốc góc `A_W = 6 rad/s²` thay vì nhảy tức thời lên trung điểm dây cung, độ lấn thực tế hơi nhỏ hơn `d_cắt` tĩnh; chẳng hạn ở `W = 0,6 m` (`W/2 - 0,2 = 0,10 m`) và `l_d = 0,4 m`, `min_clearance` đo được trên eval chỉ còn `0,0085 m`, còn tăng lên `l_d = 0,6 m` làm độ lấn vượt `0,10 m` khiến cả `5/5` lượt va chạm tường trong.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: quan hệ `l_d ≲ W - 0,2` m có thể sai khi (1) **đổi đường tham chiếu sang đường A\*** vốn ôm sát biên phồng `0,25 m` của tường trong thay vì đi ở tâm hành lang `W/2`, hoặc (2) **tăng `v_ref` lên `0,8 m/s`** khiến bán kính quay tối thiểu tại `ω_max = 2 rad/s` hoặc độ trễ động học lớn hơn làm robot văng/cắt sâu hơn ở cùng `l_d`. Cách kiểm: chạy `phase` với cờ `--astar` ở `v_ref = 0,6 m/s` (đã kiểm ở mục 5) hoặc lặp lại lưới `phase_map` với `v_ref = 0,8 m/s` để quan sát sự dịch chuyển của đường biên `5/5`.
- `l_d` chọn tăng hay giảm theo `W`, vì sao quy tắc `choose` cho kết quả đó: `l_d` được `choose` chọn **tăng dần theo `W`** (`0,4 → 0,6 → 0,8 → 1,0 → 1,2 m` cho `W = 0,6 → 1,4 m`, và giữ `1,2 m` ở `W = 1,6 m`). Lý do là ở `v_ref = 0,6 m/s`, với mọi `l_d` còn đạt `5/5` tới đích, `choose` ưu tiên thời gian TB nhỏ nhất: `l_d` càng lớn (tới `1,2 m`) thì robot cắt cua sớm và ít phải giảm tốc hay quay tại chỗ ở đỉnh góc (`time_mean_ok` trên tuning giảm đều từ `20,80 s` ở `l_d = 0,2 m` xuống `19,22; 18,94; 18,73; 18,48; 18,35 s` lần lượt tại `l_d = 0,4; 0,6; 0,8; 1,0; 1,2 m`), trước khi tăng nhẹ lại thành `18,48 s` ở `l_d = 1,4 m` (`W = 1,6 m`) do đi đường vòng rộng hơn khi cắt quá sớm.

![Bản đồ pha TN B so sánh centerline và A*](../../src/robot/figures/phase_heatmap.png)

## 4. Giới hạn

1. **Chỉ là mô phỏng numpy 2D lý tưởng**: bản đồ phẳng, pose robot biết chính xác (`x, y, yaw` không nhiễu định vị), vật cản tĩnh và mô hình động học chỉ có giới hạn `v ≤ 0,8 m/s`, `ω ≤ 2 rad/s`, `A_V = 1,5 m/s²`, `A_W = 6 rad/s²` nên không thể suy thẳng sang robot thật có trượt bánh hay trễ cảm biến.
2. **Chỉ đo ở một tốc độ tham chiếu `v_ref = 0,6 m/s` và bán kính robot cố định `0,2 m`**: mọi ngưỡng an toàn ở TN A (`l_d = 0,3 m` thắng) và ranh giới TN B (`l_d ≲ W - 0,2 m`) phụ thuộc trực tiếp vào tỷ số giữa tốc độ tiến, `ω_max` và độ lớn khoảng nhìn trước `l_d`.
3. **Kích thước mẫu nhỏ (5 seed tuning, 5 seed eval) và lưới rời rạc**: bước lưới `Δl_d = 0,2 m`, `ΔW = 0,2 m` chỉ xác định đường biên theo độ phân giải `0,2 m`, và trên `RRT*` số lần thử chỉ đại diện cho một cấu hình `n_iter = 1500, step = 0,5 m, radius = 1,0 m`.

Thảo luận diffusion planner: Kết quả TN A và TN B **có thể thay đổi ở một phần nhưng bản chất giới hạn controller vẫn giữ nguyên**: một diffusion planner vẫn xuất ra chuỗi waypoint để pure pursuit bám theo, nên ngay cả khi đường sinh ra mượt hơn `A*` (ít góc gắt 45°–90°, giống `A* + làm mượt`), khi bám bằng pure pursuit với `l_d` quá lớn ở khúc cua hẹp robot vẫn cắt dây cung vào tường (hiện tượng TN B không biến mất nếu planner không giữ đường đi gần tâm hành lang hoặc không sinh trực tiếp lệnh điều khiển an toàn). Tuy vậy, vì diffusion planner học phân bố quỹ đạo từ dữ liệu thực tế vốn thường tránh đi sát mép vật cản như `A*` trên lưới phồng tối thiểu, tỉ lệ va chạm ở `l_d = 0,6 m` trong TN A có thể giảm đáng kể; ngược lại, trước khi gửi quỹ đạo sinh từ diffusion cho controller, vẫn cần bộ kiểm tra ràng buộc tường minh (kiểm tra va chạm trên lưới phồng `grid_segment_free` và giới hạn độ cong khả thi `path_curvature`).

## 5. Bonus

![Kết quả TN A và thí nghiệm nhiễu LiDAR](../../src/robot/figures/matrix_and_noise.png)

- Bản đồ tự dựng + lập lại kế hoạch (`navigate_replan` ở `l_d = 0,6 m`, `v_ref = 0,6 m/s`, 5 seed tuning): tỉ lệ tới đích theo độ lệch chuẩn nhiễu LiDAR là **`2/5`** (`σ = 0,00 m`, `t = 16,65 s`), **`4/5`** (`σ = 0,02 m`, `t = 15,59 s`), **`3/5`** (`σ = 0,05 m`, `t = 16,07 s`) và **`4/5`** (`σ = 0,10 m`, `t = 15,69 s`). So với `A*` trên bản đồ biết trước ở cùng điều kiện (`l_d = 0,6 m`, `v_ref = 0,6 m/s`) trong TN A chỉ đạt **`2/5`** (`3` va chạm, `t = 16,85 s`), ở mức `σ = 0,00 m` tỉ lệ thành công bằng nhau (`2/5`) vì đường `A*` vẫn bám sát biên phồng `0,25 m` khiến `l_d = 0,6 m` cắt góc vật cản; khi có nhiễu nhẹ (`0,02–0,10 m`), một số tia LiDAR rơi ra phía ngoài vật cản làm biên phồng dày thêm khoảng 1 ô (`0,05 m`) một cách ngẫu nhiên, vô tình đẩy đường `A*` ra xa góc cản hơn nên giảm va chạm lên `4/5`.
- Phân tích một lượt hỏng: tại `seed = 8342070779618991814`, `noise_std = 0,00 m` (`l_d = 0,6 m`, `v_ref = 0,6 m/s`), lượt chạy kết thúc với `status = "collision"` ở `t = 4,10 s`, `min_clearance = -0,0094 m`, `n_replans = 5` (`map_hits = 233`). Nguyên nhân: ở `l_d = 0,6 m`, `A*` vạch đường đi sát ranh giới phồng `0,25 m` quanh cạnh một vật cản đầu tiên robot gặp (khi chưa có bản đồ đầy đủ, robot chỉ vừa quét thấy mặt trước của vật cản); khi pure pursuit chuyển hướng vòng qua góc vật cản bằng dây cung `0,6 m`, phần thân robot quét vào góc vật cản ngay trước kỳ lập lại kế hoạch kế tiếp (`1,0 s/lần`).
- Ranh giới với đường A* (`phase --astar` ở `v_ref = 0,6 m/s`, 5 seed tuning): thay vì tăng tuyến tính theo bề rộng như mục 3 (`l_d ≲ W - 0,2 m`), khi bám đường `A*` vùng `5/5` sụp xuống chỉ còn **`l_d = 0,2 m`** cho mọi bề rộng `W ∈ [0,6; 1,6] m` (ở `l_d = 0,4 m` chỉ còn `1/5, 2/5, 3/5, 3/5, 2/5, 3/5`, còn từ `l_d ≥ 0,6 m` là `0/5` ngoại trừ `1/5` ở `W = 1,6 m, l_d = 0,6 m`). Lý do: đường ngắn nhất của `A*` luôn ép sát mép tường trong đã làm phồng (`0,25 m`, cách tường đúng `0,05 m` lề an toàn) bất kể hành lang rộng bao nhiêu, nên khoảng hở hiệu dụng quanh góc cua không tăng theo `W` như đường tâm hành lang.

## Ghi nhận hỗ trợ

Sử dụng trợ lý AI lập trình (c4 / Gemini) để hỗ trợ cài đặt các hàm TODO 1–7 và bonus trong `src/robot/robot_lab/solution.py`, viết script vẽ biểu đồ `src/robot/figures/plot.py`, chạy kiểm chứng và tổng hợp bảng số liệu từ `results.json` và `results/*.csv`; cài đặt các hàm TODO 1–7 của nhánh phụ AV trong `src/av/av_lab/solution.py` và tổng hợp số liệu từ `src/av/results.json` và `src/av/results/*.csv`.

---

# Nhánh phụ: AV

Lấy số đo từ `src/av/results.json` và `src/av/results/*.csv`. Mọi kết quả là mô phỏng trong AI20K-AV-SIM. Khi so sánh hay xếp hạng, ghi rõ **metric** (`completed`, CTE rms, `jerk_max_settled`) và **điều kiện** (tốc độ m/s, trễ s).

## 0. Dự đoán so với kết quả (AV)

| TN | Dự đoán (chép từ `src/av/results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | `O 1.5 m/s tren 3 bai do voi fillet R=3 m (kappa<=0.333 1/m), minh doan 3/3 bai tim duoc duong hop le va toi dich vi A* ne vat can co margin va pure pursuit lam muot goc cua du R_min=4.57 m lon hon R=3 m.` | `3/3` bãi đỗ hợp lệ, tới đích, không va chạm (`κ_max = 0,365; 0,321; 0,334 1/m` ở `v = 1,5 m/s`). | Đúng | Làm phồng lưới kèm tỉa điểm giữ lề an toàn `0,3 m` và cung fillet bán kính `3 m` giữ `κ_max ≤ 0,365 ≤ 0,40 1/m`; tại `1,5 m/s` bộ bám pure pursuit cắt nhẹ qua góc cua mà vẫn đủ khoảng hở để không va chạm. |
| A | `Tren duong trong o 15-30 m/s va tre 0-0.3 s, minh doan Stanley hong truoc pure pursuit o toc do cao (30 m/s) va tre 0.2-0.3 s theo metric completed va CTE rms, vi Stanley do sai so tai truc truoc con pure pursuit nhin truoc l_d=0.5*v giam chan pha.` | Theo `completed` và CTE rms trên đường trống, **Stanley hỏng trước** (`off_road`) ngay tại `τ = 0,2 s` ở `23 m/s` (`CTE rms = 0,326 m`) và `30 m/s` (`0,360 m`), trong khi `pure_pursuit` vẫn hoàn thành ở `τ = 0,2 s` tại cả `15, 23, 30 m/s` (`CTE rms = 0,015; 0,023; 0,027 m`) và chỉ hỏng ở `τ = 0,3 s`. | Đúng | Ở `23 m/s` và `τ = 0,2 s`, xe trôi `v·τ = 4,6 m` trong thời gian trễ; Stanley đo sai số tức thời ngay trục trước nên phản ứng trễ gây dao động tự kích, còn `pure_pursuit` nhìn trước `l_d = 11,5 m` (ở `23 m/s`) nên triệt tiêu lệch pha tốt hơn cho tới tận `τ = 0,2 s`. |
| B | `Tham so chon o tre 0.1 s (k_lat cao de giam CTE rms) se dat chuan o tre 0-0.1 s nhung CTE rms va jerk tang manh hoac hong o tre 0.2-0.3 s, vi do loi lon cong tre v*tau tao lech pha gay dao dong.` | Chọn `k_lat = 2,5; k_soft = 1,0` ở `τ = 0,1 s`. Trên 4 seed eval, hoàn thành `4/4` ở `τ = 0 s` (`CTE rms = 0,243 m`) và `τ = 0,1 s` (`0,242 m`), nhưng sụp xuống `0/4` (`off_road`) ở `τ = 0,2 s` (`CTE rms = 1,043 m`, `jerk_max_settled = 478,0 m/s³`) và `τ = 0,3 s` (`1,003 m`, `504,5 m/s³`). | Đúng | Độ lợi `k_lat = 2,5` nhỏ sai số nhất khi trễ còn nhỏ (`0–0,1 s`), nhưng ở `τ ≥ 0,2 s` quãng trễ `v·τ ≥ 4,6 m` kết hợp độ lợi cao đẩy pha vòng kín vượt biên ổn định, làm xe văng khỏi đường chỉ sau ~`5,7–7,8%` quãng đường. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở `L = 2,8 m`: `R_min = L / tan(δ_max) = 2,8 / tan(0,55) ≈ 4,567 m`, tức độ cong lớn nhất của xe `κ_xe = 1 / R_min ≈ 0,219 1/m`.
- So với bán kính fillet `3 m` của `plan_parking` (`κ_fillet = 1/3 ≈ 0,333 1/m`) và giới hạn độ cong `0,40 1/m` của bãi đỗ: độ cong hình học của đường (`~0,32–0,36 1/m`) lớn hơn khả năng bẻ lái tối đa `0,219 1/m` của xe, nhưng nằm dưới ngưỡng `0,40 1/m` và đủ mượt để bộ bám pure pursuit ở `1,5 m/s` tự bo cung rộng hơn một chút trong khoảng lề an toàn `0,3 m` mà không chạm vật cản.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 15219777881095664403 | True | 0,365 | 31,4 | True (`max_cte = 0,344 m`, `t = 21,00 s`) |
| 10509706418335838250 | True | 0,321 | 30,7 | True (`max_cte = 0,297 m`, `t = 20,65 s`) |
| 11420019930218948031 | True | 0,334 | 40,7 | True (`max_cte = 0,342 m`, `t = 27,05 s`) |

Nhận xét: `3/3` bãi đỗ tìm được đường hợp lệ, không va chạm và tới đích (`ok = True`). Cả 3 seed đều đạt độ cong lớn nhất `0,321–0,365 1/m < 0,40 1/m`, sai số bám đường lớn nhất `max_cte` chỉ `0,297–0,344 m` ở tốc độ `1,5 m/s`.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m) / `jerk_max_settled` (m/s³), đường trống, seed tuning đầu tiên (`8342070779618991814`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 / 0,9 | ok / 0,015 / 1,1 | ok / 0,015 / 1,3 | off_road / 0,378 / 169,7 |
| pure pursuit | 23 | ok / 0,023 / 1,1 | ok / 0,023 / 1,2 | ok / 0,023 / 1,3 | off_road / 0,443 / 302,7 |
| pure pursuit | 30 | ok / 0,029 / 8,1 | ok / 0,027 / 8,7 | ok / 0,027 / 8,0 | off_road / 0,518 / 420,7 |
| Stanley | 15 | ok / 0,056 / 0,9 | ok / 0,056 / 1,1 | ok / 0,056 / 4,4 | off_road / 0,387 / 171,0 |
| Stanley | 23 | ok / 0,080 / 1,2 | ok / 0,080 / 1,3 | off_road / 0,326 / 449,6 | off_road / 0,325 / 361,5 |
| Stanley | 30 | ok / 0,095 / 8,1 | ok / 0,095 / 8,7 | off_road / 0,360 / 501,1 | off_road / 0,350 / 611,3 |

- Luật hỏng trước: theo metric `completed` và `CTE rms` trên đường trống, **Stanley hỏng trước** ở tốc độ `23 m/s` và `30 m/s` ngay từ mức trễ `τ = 0,2 s` (`off_road`, `CTE rms = 0,326 m` và `0,360 m`), trong khi `pure_pursuit` ở cùng điều kiện `23–30 m/s, τ = 0,2 s` vẫn hoàn thành mượt (`CTE rms = 0,023–0,027 m`).
- Cơ chế: quãng xe đi trong thời gian trễ ở `v = 23 m/s, τ = 0,2 s` là `v·τ = 23 · 0,2 = 4,6 m` (và ở `v = 30 m/s, τ = 0,2 s` là `6,0 m`). Khoảng nhìn trước của pure pursuit là `l_d = max(4, 0,5·v) = 11,5 m` tại `23 m/s` (`15,0 m` tại `30 m/s`), lớn hơn hẳn quãng trễ `v·τ` nên góc lái dự báo trước đủ bù trễ pha cho tới `τ = 0,2 s`. Ngược lại, Stanley đo sai số ngang và sai số hướng ngay tại trục trước (quãng nhìn trước hiệu dụng `0 m`), nên khi `v·τ` lớn lệnh lái cũ phản ứng ngược pha với trạng thái mới, tạo dao động tự kích ngày càng tăng dẫn tới `off_road`.
- Độ êm: phải so bằng `jerk_max_settled` (bỏ `1 s` đầu) chứ không dùng `jerk_max` toàn lượt, vì khi có trễ `τ > 0` hàng đợi FIFO rỗng trong `n = round(τ / 0,05)` bước đầu khiến lệnh lái nhảy bậc từ `0` lên giá trị đầu tiên, đẩy `jerk_max` lên ~`36–40 m/s³` ở mọi luật bất kể độ êm thật phía sau.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên seed tuning ở trễ `0,1 s`: `k_lat = 2,5`, `k_soft = 1,0`. Lý do (theo `tune.csv`): cả 9 ô `(k_lat, k_soft)` đều hoàn thành `4/4` ở `τ = 0,1 s`, và cặp `(2,5; 1,0)` đạt trung vị `CTE rms` nhỏ nhất (`0,251 m`, so với `0,256 m` ở `k_lat = 1,5` và `0,271 m` ở `k_lat = 0,8`).
- Seed eval ở trễ `0 s` (trung vị 4 seed, `v_set = 23,0 m/s`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0.243 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6.13 | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1.06 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 51.7 | | |

- Ở trễ `0,1 / 0,2 / 0,3 s` trên 4 seed eval với `(k_lat = 2,5; k_soft = 1,0)`: tại `τ = 0,1 s` vẫn hoàn thành `4/4` (tiến độ `1,000`, `CTE rms = 0,242 m`, `jerk_max_settled = 6,15 m/s³`), nhưng tại `τ = 0,2 s` và `τ = 0,3 s` đều rớt xuống `0/4` (`off_road`, tiến độ trung bình chỉ còn `0,078` và `0,057`, `CTE rms` vọt lên `1,043 m` và `1,003 m`). Nguyên nhân: như cơ chế ở mục 2, `Controller` dùng Stanley đo sai số tại trục trước kết hợp độ lợi cao `k_lat = 2,5` và tốc độ `20–23 m/s`, nên khi `v·τ` đạt `4–7 m` ở `τ ≥ 0,2 s`, vòng phản hồi bị lệch pha quá biên ổn định và văng khỏi đường ngay những đoạn đầu.

## 4. Giới hạn (AV)

1. **Chỉ là mô phỏng trong AI20K-AV-SIM**: dùng mô hình xe đạp động học (`step_bicycle`), không có trượt lốp, độ nghiêng mặt đường hay động lực học hệ treo, nên các ngưỡng `CTE rms` và `τ` không suy thẳng ra xe thật.
2. **TN A chỉ chạy trên một hình dạng đường trống (`seed = 0`) với luật `LaneKeeper` cố định**: kết luận về ranh giới mất ổn định ở `τ = 0,2–0,3 s` phụ thuộc vào độ cong của cung đường mẫu và hệ số nhìn trước `l_d = max(4, 0,5·v)` / độ lợi Stanley `k = 1,2`.
3. **Lưới quét `tune` chỉ tìm trên 4 seed ở duy nhất `τ = 0,1 s` với `9` cặp `(k_lat, k_soft)`**: bộ chọn không tối ưu cho khả năng chống trễ ở `τ ≥ 0,2 s` và không thử giảm `k_lat < 0,8` để đổi `CTE rms` lấy biên độ dự trữ pha.

Thảo luận diffusion planner (AV): Kết quả TN A **không thay đổi về bản chất mất ổn định khi có trễ actuator**, vì dù diffusion planner học và sinh ra quỹ đạo tốt đến đâu thì ở phía dưới vẫn cần một controller (Stanley hoặc pure pursuit) bám theo quỹ đạo đó nên quãng trễ `v·τ` vẫn tạo lệch pha y hệt khi chạy vòng kín. Tuy nhiên, nếu diffusion planner xuất quỹ đạo mượt với độ cong thay đổi chậm hơn hoặc kết hợp dự đoán đa bước có hướng dẫn (guidance) tránh chuyển hướng gắt, biên độ dao động ở ngưỡng tới hạn (`τ = 0,1–0,2 s`) có thể giảm. Trước khi gửi quỹ đạo sinh từ diffusion cho xe, bắt buộc phải kiểm tra tính khả thi động học (độ cong `|κ| ≤ κ_max`, gia tốc ngang `v²|κ| ≤ a_lat_max`, jerk ngang) và kiểm tra va chạm dọc ống an toàn với các xe xung quanh.

# So sánh hai nhánh (Robot vs AV)

Ở cả hai nhánh mô phỏng, **sai số bám đường (`CTE rms`) phản ánh trực tiếp sự đánh đổi giữa bám sát quỹ đạo tham chiếu và độ ổn định/an toàn khi điều kiện chạy thay đổi**, nhưng theo hai hướng ngược nhau giữa `l_d` (hình học không gian) và `τ` (trễ thời gian):
- **Nhánh Robot (đổi theo khoảng nhìn trước `l_d` và bề rộng `W` ở `v_ref = 0,6 m/s`)**: `CTE rms` tăng đơn điệu khi tăng `l_d` vì pure pursuit cắt dây cung qua góc cua — ở TN A trên `astar_smooth`, `CTE rms` trung vị tăng từ `0,026 m` (`l_d = 0,3 m`, `5/5` tới đích) lên `0,064 m` (`l_d = 0,6 m`, `4/5`) và `0,148 m` (`l_d = 1,0 m`, `2/5`); ở TN B trên 5 seed eval, khi mở rộng hành lang `W` từ `0,6 m` lên `1,4 m` (cho phép chọn `l_d` lớn hơn từ `0,4 m` lên `1,2 m` để chạy nhanh hơn từ `18,46 s` xuống `18,06 s`), `CTE rms` trung vị tăng tương ứng từ `0,027 m` lên `0,150 m` nhưng vẫn an toàn miễn là giữ `l_d ≲ W - 0,2 m`.
- **Nhánh AV (đổi theo trễ actuator `τ` và tốc độ `v` trên đường cao tốc)**: khi `τ ≤ 0,1 s`, `CTE rms` gần như bất biến (`0,243 m` ở `τ = 0 s` và `0,242 m` ở `τ = 0,1 s` với `Controller` `k_lat = 2,5; k_soft = 1,0`, `v_set = 23 m/s` trên 4 seed eval; hay trên đường trống TN A `0,080 m` với Stanley ở `23 m/s`), nhưng vừa vượt ngưỡng trễ tới hạn (`τ = 0,2 s`, tức `v·τ = 4,6 m`), phản hồi đo tại trục trước bị trễ pha làm `CTE rms` tăng nhảy vọt do mất ổn định (`0,326 m` với Stanley ở TN A `23 m/s`; `1,043 m` với `Controller` ở TN B eval `τ = 0,2 s` dẫn đến `0/4` hoàn thành), trong khi cơ chế nhìn trước `l_d = 0,5·v` của pure pursuit vẫn giữ `CTE rms = 0,023–0,027 m` qua mức `τ = 0,2 s` ở `23–30 m/s`.
