# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Lại Trọng Đức
- MSSV: 2A202604019
- Repo: https://github.com/laitrongduc/K5-L3-Track4-DAY25-LaiTrongDuc-2A202604019-ROBOT

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Mọi kết quả là mô phỏng numpy 2D của lab.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Ở v_ref = 0.6 m/s trong phòng 10x10 m có 10 vật cản, mình đoán cặp astar_smooth với l_d = 0.6 m đạt tỉ lệ tới đích cao nhất và thời gian TB thấp nhất trong nhóm an toàn (theo metric tỉ lệ tới đích rồi thời gian TB), còn l_d = 1.0 m dễ va chạm hơn do pure pursuit cắt góc qua biên phồng 0.05 m quanh vật cản, trong khi đường A*/RRT* thô có nhiều khúc gấp làm robot giảm tốc và đi lâu hơn. | Ở `v_ref` 0.6 m/s trên 5 seed tuning, cặp thắng là `astar_smooth` với `l_d` = 0.3 m (5/5 tới đích, thời gian TB 13.03 s); nhóm `l_d` = 1.0 m va chạm nhiều nhất (`astar` và `astar_smooth` va chạm 4/5, `rrtstar` và `rrtstar_smooth` va chạm 2/5), còn `astar` và `astar_smooth` ở `l_d` = 0.6 m đều va chạm 1/5. | Đúng một phần | Đúng ở ý `astar_smooth` nhanh nhất, đường thô chậm hơn đường mượt và `l_d` = 1.0 m va chạm do cắt góc; sai ở `l_d` = 0.6 m vì chỉ với biên phồng 0.05 m, pure pursuit ở `l_d` = 0.6 m vẫn cắt góc đủ sâu để chạm vật cản trên 1 seed tuning (`3664399033452421233`). |
| B | Ở v_ref = 0.6 m/s trên hành lang zig-zag bám tâm rộng W (0.6-1.6 m), mình đoán ranh giới giữa tới đích và va chạm có dạng l_d tăng gần tuyến tính theo W (khoảng l_d <= 0.5*W đến 0.7*W, với W = 0.6 m chỉ chịu được l_d <= 0.4 m), vì khi l_d lớn pure pursuit nhắm xuyên qua đỉnh góc khiến quỹ đạo cắt vào tường trong khi khoảng hở biên từ tâm chỉ là W/2 - 0.2 m, còn l_d quá nhỏ (0.2 m) có thể gây dao động ở tốc độ 0.6 m/s. | Ở `v_ref` 0.6 m/s trên 5 seed tuning, ranh giới tới đích nằm quanh `l_d` <= `W - 0.2` m: `W` = 0.6 m đạt 5/5 tới `l_d` = 0.4 m, `W` = 0.8 m tới 0.6 m, `W` = 1.0 m tới 0.8 m, `W` = 1.2 m tới 1.0 m, `W` = 1.4 m tới 1.2 m, `W` = 1.6 m đạt 5/5 ở cả 1.4 m; tại `l_d` = 0.2 m mọi bề rộng đều đạt 5/5. | Đúng một phần | Đúng ở dạng ranh giới tuyến tính theo `W` (với `W` = 0.6 m đúng là `l_d` <= 0.4 m) và cơ chế cắt góc; nhưng hệ số góc thực tế xấp xỉ 1 (`l_d <= W - 0.2` m) thay vì 0.5–0.7 `W`, và `l_d` = 0.2 m vẫn ổn định 5/5 không va chạm. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3.78e-16 m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (với `l1 = 0.4` m, `l2 = 0.3` m, tức `0.1 <= r <= 0.7` m): 117.
- Điểm `(0.5, 0.2)`: có 2 nghiệm IK (vì `r = sqrt(0.5^2 + 0.2^2) = 0.5385` m nằm nghiêm ngặt bên trong vành khuyên `(0.1, 0.7)` m). Dùng luật cos `cos(q2) = (x^2 + y^2 - l1^2 - l2^2) / (2 * l1 * l2) = (0.29 - 0.16 - 0.09) / 0.24 = 1/6`:
  - `elbow_up=True` (`q2 <= 0`): `(q1, q2) = (0.9620, -1.4033)` rad (tức `(55.12°, -80.41°)`).
  - `elbow_up=False` (`q2 >= 0`): `(q1, q2) = (-0.2010, 1.4033)` rad (tức `(-11.52°, 80.41°)`).
- Một vật cản điểm sau khi làm phồng 0.25 m trên lưới 0.05 m chiếm 81 ô: bán kính theo ô là `R = 0.25 / 0.05 = 5` ô, đếm mọi độ dời nguyên `(di, dj)` thoả `di^2 + dj^2 <= 25` (`11 + 2*(9 + 9 + 9 + 7 + 1) = 81` ô). Làm phồng lưới theo bán kính robot (cộng biên an toàn) đưa hình học thân robot tròn bán kính 0.2 m vào không gian cấu hình (C-space), nhờ đó planner chỉ cần kiểm tra tâm robot như một điểm không va chạm với lưới đã làm phồng.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0.6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0.3 m | `l_d` = 0.6 m | `l_d` = 1.0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 · vc 0 · 13.27 s | 4/5 · vc 1 · 14.00 s | 1/5 · vc 4 · 13.60 s | 11.51 | 15.253 |
| A* + làm mượt | 5/5 · vc 0 · 13.03 s | 4/5 · vc 1 · 13.88 s | 1/5 · vc 4 · 13.50 s | 23.62 | 6.016 |
| RRT* | 5/5 · vc 0 · 13.78 s | 5/5 · vc 0 · 14.14 s | 3/5 · vc 2 · 15.03 s | 373.68 | 14.002 |
| RRT* + làm mượt | 5/5 · vc 0 · 13.68 s | 5/5 · vc 0 · 14.08 s | 3/5 · vc 2 · 15.03 s | 378.53 | 11.233 |

- Cặp được chọn trên seed tuning (theo metric tỉ lệ tới đích rồi thời gian TB ở `v_ref` = 0.6 m/s): `astar_smooth` với `l_d` = 0.3 m. Trên 5 seed eval ở `v_ref` = 0.6 m/s và `l_d` = 0.3 m: tới đích 5/5 (0 va chạm), thời gian TB 12.64 s, CTE rms trung vị 0.033 m, khoảng hở nhỏ nhất 0.052 m.
- Thời gian lập kế hoạch: trên 5 phòng tuning, theo metric thời gian lập kế hoạch trung vị, `astar` (11.51 ms, trung vị `n_expanded` = 2187 ô) và `astar_smooth` (23.62 ms) nhanh hơn khoảng 16–32 lần so với `rrtstar` (373.68 ms, trung vị `n_nodes` = 963 nút) và `rrtstar_smooth` (378.53 ms). Lý do là A* chạy trên lưới rời rạc 200 × 200 với heuristic octile chấp nhận được, còn RRT* phải thực hiện 1500 vòng lấy mẫu, tìm hàng xóm trong bán kính 1.0 m và kiểm tra va chạm đoạn thẳng liên tục.
- So sánh trong nhóm an toàn ở `v_ref` = 0.6 m/s, `l_d` = 0.3 m: theo metric thời gian TB của các lượt tới đích, `astar_smooth` (13.03 s) nhanh hơn `astar` (13.27 s), `rrtstar_smooth` (13.68 s) và `rrtstar` (13.78 s) do làm mượt giảm độ cong lớn nhất trung vị từ 15.253 xuống 6.016 1/m nên robot ít phải giảm tốc khi rẽ.
- Cơ chế của các lượt va chạm: mọi lượt va chạm đều xảy ra khi `l_d` >= 0.6 m (2 lượt ở `l_d` = 0.6 m với `astar` và `astar_smooth`, và 12 lượt ở `l_d` = 1.0 m trên cả 4 planner). Ở `l_d` = 0.3 m (tuning, `v_ref` = 0.6 m/s), khoảng hở nhỏ nhất luôn dương (0.043–0.049 m), gần đúng bằng biên phồng 0.05 m. Khi tăng `l_d` lên 0.6 m và 1.0 m, pure pursuit nhắm dây cung cắt qua góc đường đi nên CTE tăng vọt (CTE rms trung vị tăng từ 0.029 m lên 0.065 m ở `l_d` = 0.6 m và 0.168 m ở `l_d` = 1.0 m với `astar_smooth`). Chẳng hạn trên đường đi gấp góc 90° có độ lệch dây cung gần đúng `d ≈ (l_d / 2) * sin(45°)`: với `l_d` = 0.6 m thì `d ≈ 0.212 m` và với `l_d` = 1.0 m thì `d ≈ 0.354 m`, đều vượt quá biên dự phòng 0.05 m của lưới làm phồng (vì đường A* hay `shortcut` thường bám sát mép lưới phồng), dẫn đến `min_clearance` âm (từ -0.0004 m đến -0.0121 m) và va chạm.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0.6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0.2 | 0.4 | 0.6 | 0.8 | 1.0 | 1.2 | 1.4 | `l_d` chọn (m) | Eval (`v_ref` 0.6 m/s) |
|---|---|---|---|---|---|---|---|---|---|
| 0.6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0.4 | 5/5 · 19.49 s · min_clear 0.009 m |
| 0.8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0.6 | 5/5 · 19.34 s · min_clear 0.046 m |
| 1.0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0.8 | 5/5 · 19.25 s · min_clear 0.054 m |
| 1.2 | 5 | 5 | 5 | 5 | 5 | 2 | 0 | 1.0 | 5/5 · 19.15 s · min_clear 0.059 m |
| 1.4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1.2 | 5/5 · 19.17 s · min_clear 0.057 m |
| 1.6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1.2 | 5/5 · 19.17 s · min_clear 0.157 m |

- Quan hệ gần đúng của ranh giới: ở `v_ref` = 0.6 m/s với đường tham chiếu là tâm hành lang, ranh giới giữa vùng đạt 5/5 tới đích và vùng bắt đầu va chạm tuân theo xấp xỉ tuyến tính `l_d ≲ W - 0.2` m (cụ thể các ô đạt 5/5 tận cùng là `(W=0.6, l_d=0.4)`, `(0.8, 0.6)`, `(1.0, 0.8)`, `(1.2, 1.0)`, `(1.4, 1.2)`, trước khi tụt xuống `0/5`, `0/5`, `0/5`, `2/5`, `4/5` ở cột `l_d` kế tiếp).
- Giải thích hình học: khi robot tiếp cận góc rẽ góc `phi` (hành lang tạo góc ngẫu nhiên `60°–110°`), tâm robot ở khoảng cách `l_d / 2` trước đỉnh góc bắt đầu nhắm sang điểm cách đỉnh góc `l_d / 2` trên nhánh kế tiếp. Đường nối thẳng (dây cung) đi cách đỉnh tâm hành lang một khoảng `d_cut = (l_d / 2) * sin(phi / 2)` (và cung tròn thực tế của pure pursuit lấn vào phía trong gần tương đương, cộng thêm trễ phản ứng giới hạn gia tốc). Trong hành lang rộng `W`, khoảng hở từ đường tâm tới tường sau khi trừ bán kính robot `r = 0.2` m là `c_max = W / 2 - 0.2` m. Điều kiện không va chạm xấp xỉ `d_cut <= c_max`:
  - Ví dụ với `W = 0.6` m và góc rẽ `phi = 90°`: `c_max = 0.6 / 2 - 0.2 = 0.10` m. Ở `l_d = 0.4` m, `d_cut = 0.2 * sin(45°) = 0.141` m (nhưng robot đang bắt đầu cua sớm và đường cong đi ngoài đỉnh dây cung một chút nên vẫn lọt khe với `min_clearance = 0.0087` m trên eval); lên `l_d = 0.6` m thì `d_cut = 0.3 * 0.707 = 0.212` m > 0.10 m rất nhiều nên va chạm 5/5.
  - Với `W = 1.2` m và `phi = 90°`: `c_max = 0.40` m. Tại `l_d = 1.0` m, `d_cut = 0.354 < 0.40` m (an toàn 5/5); tại `l_d = 1.2` m, `d_cut = 0.424 > 0.40` m nên các seed có góc gắt (gần 110°) bị va chạm (chỉ còn 2/5). Điều này khớp trực tiếp với phương trình biên `l_d ≈ (W - 0.4) / sin(phi / 2)` cộng thêm khoảng lùi tự nhiên của cung quay thuần tuý.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: quan hệ `l_d ≲ W - 0.2` m có thể sai khi (1) góc rẽ gắt hơn (ví dụ `turn_deg = (120°, 150°)` làm `sin(phi / 2)` tiến gần 1 và `d_cut` lớn hơn nhiều), hoặc (2) tốc độ `v_ref` tăng lên (ví dụ `0.8` m/s) kết hợp giới hạn gia tốc quay `A_W = 6.0 rad/s^2` khiến robot vào cua chậm hơn, hoặc (3) đổi đường tham chiếu từ tâm hành lang sang đường A* (đã kiểm thêm ở phần Bonus). Để kiểm, có thể viết script riêng gọi `corridor_world(s, W, turn_deg=(120.0, 150.0))` hoặc `phase_map(seeds, v_ref=0.8)` rồi đo lại bảng `W × l_d` ở cùng tiêu chí `success / 5`.
- `l_d` chọn tăng hay giảm theo `W`, và vì sao quy tắc `choose` cho kết quả đó: theo bảng trên (metric tỉ lệ tới đích rồi thời gian TB ở `v_ref` = 0.6 m/s), `l_d` chọn **tăng đơn điệu** theo `W` từ 0.4 m (`W = 0.6` m) lên 1.2 m (`W = 1.4` và `1.6` m). Lý do là ở `l_d` lớn (nhưng vẫn dưới ngưỡng va chạm để đạt 5/5), pure pursuit cắt góc rộng hơn nên tổng quãng đường chạy thực tế ngắn hơn và robot ít phải hãm tốc độ tuyến tính do `|w| > w_max`, giúp thời gian TB giảm từ 19.49 s (`W = 0.6, l_d = 0.4` m) xuống 19.15–19.17 s (`W = 1.2–1.6, l_d = 1.0–1.2` m). Khi `W = 1.6` m, `l_d = 1.2` m và `1.4` m đều đạt 5/5 nhưng `l_d = 1.2` m có thời gian TB thấp hơn một chút nên được chọn.

## 4. Giới hạn

1. Mô phỏng chỉ là hình học 2D đơn giản (`world.py`), dùng mô hình unicycle 20 Hz với giới hạn vận tốc/gia tốc (`V_MAX = 0.8` m/s, `W_MAX = 2.0` rad/s) nhưng không có động lực học khối lượng, trượt bánh hay trễ truyền động thật; do đó kết quả chỉ phản ánh mô phỏng, không suy trực tiếp cho robot thật.
2. Cả TN A và TN B chỉ chạy ở một tốc độ tham chiếu duy nhất `v_ref = 0.6` m/s, chưa khảo sát vùng tốc độ cao gần `V_MAX` hay khi tăng/giảm gia tốc quay.
3. Mỗi thí nghiệm chỉ đánh giá trên 5 seed tuning và 5 seed eval trong môi trường tĩnh có kích thước nhỏ (phòng 10 × 10 m, 10 vật cản; hành lang 4 góc rẽ), nên chưa đại diện cho môi trường có vật cản động hay hành lang hẹp hơn `0.6` m.

Thảo luận diffusion planner: Khi thay planner viết tay bằng diffusion planner học từ dữ liệu, quỹ đạo đầu ra vẫn phải đi qua cùng một controller (như pure pursuit) để bám đường, nên các đánh đổi hình học giữa `l_d`, bề rộng hành lang và cắt góc trong TN A và TN B về bản chất vẫn giữ nguyên (thậm chí rõ hơn nếu quỹ đạo sinh ra đi gần vật cản). Tuy nhiên thứ hạng cụ thể có thể thay đổi vì diffusion planner thường sinh quỹ đạo trơn hơn đường lưới A* thô nhưng không có đảm bảo cứng về độ cong tối đa hay khoảng hở an toàn. Vì vậy, trước khi gửi quỹ đạo của diffusion cho controller chạy, cần một bộ kiểm tra an toàn (sanity check) gồm: kiểm tra va chạm dọc quỹ đạo trên lưới đã làm phồng (`grid_segment_free`) và kiểm tra giới hạn độ cong lớn nhất (`path_curvature`) để loại hoặc sửa các đoạn vượt quá khả năng quay của robot.

## 5. Bonus

- Bản đồ tự dựng + lập lại kế hoạch (`noise` sweep ở `l_d = 0.6` m, `v_ref = 0.6` m/s trên 5 seed tuning):
  - Nhiễu `0.00` m: 2/5 tới đích (3 va chạm), thời gian TB lượt tới đích 11.53 s (`min_clearance_min = -0.020` m).
  - Nhiễu `0.02` m: 2/5 tới đích (3 va chạm), thời gian TB 11.53 s (`min_clearance_min = -0.008` m).
  - Nhiễu `0.05` m: 1/5 tới đích (4 va chạm), thời gian TB 12.25 s (`min_clearance_min = -0.009` m).
  - Nhiễu `0.10` m: 5/5 tới đích (0 va chạm), thời gian TB 14.90 s (`min_clearance_min = 0.012` m).
  - So với TN A ở cùng `l_d = 0.6` m, `v_ref = 0.6` m/s trên 5 seed tuning (`astar` biết trước bản đồ đạt 4/5 tới đích, 1 va chạm, thời gian TB 14.00 s): khi không biết bản đồ ở nhiễu thấp (0.00–0.05 m), tỉ lệ tới đích giảm mạnh xuống 1/5–2/5 do robot vừa chạy vừa quét và lập kế hoạch mỗi 1.0 s; bất ngờ là ở nhiễu 0.10 m lại đạt 5/5 (cao hơn cả khi biết bản đồ), đổi lại thời gian TB tăng lên 14.90 s.
- Phân tích một lượt hỏng: ở seed `10057975025475669340` với `noise_std = 0.0` m (`l_d = 0.6` m, `v_ref = 0.6` m/s), robot kết thúc với `status = "collision"` lúc 6.05 s, `min_clearance = -0.0201` m, `n_replans = 7`, `map_hits = 332` ô. Nguyên nhân giả thuyết là khi chưa có bản đồ, ở nhiễu 0.00 m lưới tích luỹ khá thưa (332 ô, so với 1901 ô ở nhiễu 0.10 m) và chu kỳ lập lại kế hoạch là 1.0 s (tức 20 bước 0.05 s chạy theo đường cũ); khi robot tiến qua cạnh vật cản mới lộ ra giữa hai lần replan, pure pursuit với `l_d = 0.6` m kéo đường đi cắt sát góc nên robot va chạm trước khi lần replan tiếp theo kịp né. Ngược lại, ở nhiễu `0.10` m cùng seed đó (`hits = 1901` ô, `n_replans = 22`, thời gian 21.80 s), nhiễu Gaussian làm rải điểm đánh trúng quanh vật cản thành lớp dày hơn, gián tiếp đẩy đường A* ra xa vật cản hơn và giúp robot đi vòng an toàn (`min_clearance = 0.0306` m).
- Ranh giới với đường A* (`phase --astar`, đường tham chiếu là A* trên lưới làm phồng `0.25` m, `v_ref = 0.6` m/s, 5 seed tuning): số lượt tới đích theo `W \ l_d` (`0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4` m) lần lượt là:
  - `W = 0.6` m: `[5, 0, 0, 0, 0, 0, 0]`
  - `W = 0.8` m: `[5, 0, 0, 0, 0, 0, 0]`
  - `W = 1.0` m: `[5, 4, 0, 0, 0, 0, 0]`
  - `W = 1.2` m: `[5, 3, 0, 0, 0, 0, 0]`
  - `W = 1.4` m: `[5, 3, 0, 0, 0, 0, 0]`
  - `W = 1.6` m: `[5, 4, 2, 0, 0, 0, 0]`
  - So với bám tâm hành lang ở cùng `v_ref = 0.6` m/s (ranh giới `l_d ≲ W - 0.2` m), đường A* kéo ranh giới tụt xuống rất mạnh và gần như không còn mở rộng tuyến tính theo `W`: ngay cả khi `W = 1.4` m, `l_d = 0.4` m đã hỏng 2/5 và `l_d >= 0.6` m hỏng 5/5. Nguyên nhân là A* tối ưu độ dài đường đi trên lưới đã làm phồng `0.25` m nên đường đi luôn ôm sát góc trong của tường hành lang với khoảng hở danh định chỉ `0.05` m, không còn tận dụng khoảng trống `W / 2 - 0.2` m của tâm hành lang khi `W` tăng.

## Ghi nhận hỗ trợ

Có sử dụng trợ lý AI để hỗ trợ viết mã các hàm TODO 1–7 và Bonus trong `src/robot/robot_lab/solution.py`, chạy kiểm thử/thí nghiệm và tổng hợp số liệu vào báo cáo; sinh viên đã kiểm tra toàn bộ kết quả thực nghiệm và nắm rõ từng khối code để giải trình khi bảo vệ.
