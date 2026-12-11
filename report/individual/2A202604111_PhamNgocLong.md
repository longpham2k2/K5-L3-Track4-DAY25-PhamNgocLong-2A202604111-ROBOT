# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Phạm Ngọc Long
- MSSV: 2A202604111
- Repo: https://github.com/longpham2k2/K5-L3-Track4-DAY25-PhamNgocLong-2A202604111-ROBOT.git

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | A* và làm mượt ở `l_d` 0,6 m thắng vì shortcut giảm độ cong và chiều dài đường, trong khi `l_d`=0,3 m dễ giật hoặc chậm khi cua gấp và `l_d`=1,0 m dễ cắt góc va tường | Trên `tuning`, `astar_smooth` × `l_d` = 0,3 m thắng (5/5 tới đích, 12,93 s); `l_d` = 0,6 m có 1/5 va chạm ở mọi planner và `l_d` = 1,0 m va chạm 2–4/5 | Đúng một phần | Đúng ở chỗ `astar_smooth` thắng và `l_d` = 1,0 m hay cắt góc va tường, nhưng sai ở mức `l_d` tối ưu: `0,3 m` giữ `cte_rms_med` ≈ 0,033 m nên không va chạm, còn `0,6 m` đã có `cte_rms_med` ≈ 0,076 m vượt biên an toàn ~0,05 m gây va chạm |
| B | Ranh giới thành công là đường chéo tăng dần theo `W`: hành lang càng hẹp thì khoảng hở `W/2 − 0,2` càng nhỏ nên `l_d` lớn sẽ cắt góc và va tường trong, hành lang rộng hơn chịu được `l_d` lớn hơn | Đường chéo tuyến tính rõ rệt: `l_d` tối đa đạt 5/5 tăng đều theo `W` (`0,4 → 0,6 → 0,8 → 1,0 → 1,2 → 1,4 m` tương ứng `W = 0,6 → 1,6 m`) | Đúng | Khoảng hở từ mép robot đến tường trong là `W/2 − 0,2`, nên phần cắt góc tỉ lệ với `l_d` chỉ qua được khi `l_d ≲ W − 0,2` |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất `4,97e-16` m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2`: 117.
- Điểm `(0,5; 0,2)`: với `l1 = 0,4 m`, `l2 = 0,3 m`:
  - `r^2 = 0,5^2 + 0,2^2 = 0,29`
  - `c = cos(q2) = (0,29 - 0,4^2 - 0,3^2) / (2 * 0,4 * 0,3) = 0,04 / 0,24 = 1/6`
  - `|q2| = arccos(1/6) ≈ 1,4033 rad` (`80,41°`), `atan2(0,2, 0,5) ≈ 0,3805 rad`
  - `q1 = atan2(0,2, 0,5) - atan2(0,3 * sin(q2), 0,4 + 0,3 * cos(q2))`
  - Hai cặp nghiệm `(q1, q2)`:
    - Khuỷu lên (`elbow_up=True`, `q2 <= 0`): `(0,9620; -1,4033)` rad (tức `55,12°; -80,41°`)
    - Khuỷu xuống (`elbow_up=False`, `q2 >= 0`): `(-0,2010; 1,4033)` rad (tức `-11,52°; 80,41°`)
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m chiếm **81 ô**: bán kính theo ô `r = 0,25 / 0,05 = 5` ô, đếm các cặp `(di, dj)` thỏa `di^2 + dj^2 <= 25` theo từng hàng `di`: `11` (`di = 0`) + `2 × 9` (`|di| = 1`) + `2 × 9` (`|di| = 2`) + `2 × 9` (`|di| = 3`) + `2 × 7` (`|di| = 4`) + `2 × 1` (`|di| = 5`) = **81 ô**.

## 2. Planner × controller (TN A)

Ghi ít nhất hai chỉ số eval trong số thời gian tới đích trung bình, CTE rms trung vị và khoảng hở nhỏ nhất từ `matrix.summary_eval`. Chép số gốc hoặc làm tròn đến 2 hay 3 chữ số thập phân. Nếu có ít hơn hai chỉ số, ghi tất cả số đo hiện có và số lượt tới đích dạng `X/5`. Điền “không có số đo” cùng lý do ở các mục không đo được, chẳng hạn `0/5` lượt tới đích vì cả 5 lượt đều `no_path`.

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5 / 0, 13,28 s | 4 / 1, 12,78 s | 2 / 3, 12,93 s | 8,11 | 15,26 |
| A* + làm mượt | 5 / 0, 12,93 s | 4 / 1, 12,56 s | 1 / 4, 12,90 s | 9,15 | 10,22 |
| RRT* | 5 / 0, 13,04 s | 4 / 1, 12,66 s | 3 / 2, 13,93 s | 113,61 | 12,23 |
| RRT* + làm mượt | 5 / 0, 12,97 s | 4 / 1, 12,60 s | 3 / 2, 13,92 s | 113,20 | 13,16 |

- Cặp được chọn trên seed tuning: `astar_smooth`, `l_d` = 0,3 m (theo tiêu chí tỉ lệ tới đích 5/5 rồi thời gian TB nhỏ nhất 12,93 s). Trên 5 seed eval: tới đích 5/5, thời gian TB 11,76 s, CTE rms trung vị 0,031 m, khoảng hở nhỏ nhất 0,034 m.
- Thời gian lập kế hoạch: `A*` (trung vị 8,11 ms, `n_expanded` trung vị 2879 ô) nhanh hơn khoảng 14× so với `RRT*` (trung vị 113,61 ms, `n_nodes` trung vị 1113 nút), vì `RRT*` phải lấy mẫu ngẫu nhiên 1500 vòng và kiểm tra va chạm đoạn thẳng cho láng giềng trong bán kính nối lại.
- Cơ chế của các lượt va chạm: Đường quy hoạch đi sát mép C-space (làm phồng 0,25 m cho robot bán kính 0,20 m, tức biên an toàn chỉ ~0,05 m; ở `l_d` = 0,3 m khoảng hở nhỏ nhất đo được là 0,035–0,087 m). Khi tăng `l_d` lên 0,6 m và 1,0 m, pure pursuit cắt góc mạnh hơn nên `cte_rms_med` tăng từ 0,033 m (`l_d` = 0,3 m) lên 0,074–0,077 m (`l_d` = 0,6 m) và 0,165–0,172 m (`l_d` = 1,0 m), vượt quá biên an toàn 0,05 m và đẩy khoảng hở nhỏ nhất xuống âm (-0,001 m đến -0,011 m), gây va chạm ở khúc cua.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 0 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 2 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

- Quan hệ gần đúng của ranh giới: `l_d ≲ W − 0,2` m (với `v_ref` = 0,6 m/s). Dẫn chứng từ bảng `tuning`: `W = 0,6 m` đạt 5/5 tới `l_d = 0,4 m` (`0,6 m` tụt còn 0/5); `W = 0,8 m` tới `0,6 m`; `W = 1,0 m` tới `0,8 m`; `W = 1,2 m` tới `1,0 m`; `W = 1,4 m` tới `1,2 m` (`1,4 m` chỉ còn 2/5).
- Giải thích hình học: Đường tâm cách tường trong `W / 2`, nên khoảng hở từ mép robot (bán kính `R = 0,2 m`) tới tường trong là `W / 2 − 0,2` m. Khi tới gần góc cua 90°, pure pursuit nhắm tới điểm đã rẽ cách `l_d`, đường thẳng từ robot tới điểm đó cắt chéo qua góc trong một đoạn tỉ lệ với `l_d` (cỡ `~0,35·l_d` đến `0,5·l_d`). Ví dụ tại `W = 0,6 m`, khoảng hở chỉ là `0,6 / 2 − 0,2 = 0,10 m`: ở `l_d = 0,4 m` robot lọt qua với `min_clearance = 0,010 m`, nhưng lên `l_d = 0,6 m` phần cắt góc vượt `0,10 m` làm `min_clearance = −0,014 m` (va tường trong).
- Khi nào quan hệ này có thể sai, và kiểm thế nào: Khi đổi tốc độ `v_ref` lên cao hơn (ví dụ `1,0 m/s`), giới hạn gia tốc góc và bán kính quay tối thiểu do `w_max` làm robot văng/trượt cua nhiều hơn nên ranh giới sẽ dịch xuống dưới (`l_d` tối đa giảm); hoặc khi góc cua nhọn hơn 90°, đoạn cắt góc lớn hơn. Có thể kiểm bằng cách chạy lại lưới `phase` ở `v_ref = 1,0 m/s` hoặc trên hành lang có góc 120° và so đường biên 5/5.
- `l_d` chọn tăng hay giảm theo `W`, vì sao quy tắc `choose` (tới đích trước, rồi nhanh) cho kết quả đó: `l_d` chọn tăng đều theo `W` (`0,4 → 0,6 → 0,8 → 1,0 → 1,2 m`). Vì ở cùng `v_ref = 0,6 m/s`, `l_d` lớn hơn giúp robot cắt góc hợp lệ sớm hơn, rút ngắn quãng đường và giảm thời gian tới đích (ví dụ ở `W = 0,8 m`, thời gian TB giảm từ `20,50 s` tại `l_d = 0,2 m` xuống `18,44 s` tại `l_d = 0,6 m`), nên `choose` luôn chọn mức `l_d` lớn nhất còn đạt 5/5.

## 4. Giới hạn

1. **Mô hình động học và ma sát lý tưởng**: Mô phỏng unicycle 2D giả sử không trượt ngang, bỏ qua động lực học quán tính khối lượng và độ trễ cơ cấu chấp hành, nên không phản ánh hiện tượng trượt bánh ở tốc độ cao.
2. **Cảm biến và bản đồ tĩnh**: Trong TN A và TN B, planner dùng bản đồ tĩnh biết trước và không có nhiễu định vị; còn trong bài toán thực tế, sai số odometry và vật cản động làm giảm độ tin cậy của quỹ đạo bám sát biên C-space.
3. **Khoảng tìm đường và làm mượt cục bộ**: `A*` bị giới hạn trên lưới rời rạc `0,05 m` (phải chọn `l_d` nhỏ để tránh va góc), còn `shortcut` chỉ cắt thẳng không kiểm soát độ cong cực đại ở các đỉnh nối.

Thảo luận diffusion planner: Dù thay `A*`/`RRT*` bằng một **diffusion planner** học từ dữ liệu để sinh đường tham chiếu, kết quả TN A và TN B vẫn giữ xu hướng tương tự nếu controller phía sau vẫn là pure pursuit: `l_d` quá lớn vẫn gây cắt góc ở khúc cua hẹp, còn `l_d` quá nhỏ vẫn bám sát dao động; chỉ có ranh giới cụ thể dịch chuyển đôi chút nếu diffusion planner học được thói quen đi vào vùng giữa hành lang (tăng khoảng hở) thay vì bám sát mép C-space như `A*`.

## 5. Bonus

- Bản đồ tự dựng + lập lại kế hoạch: Ở `l_d = 0,6 m`, `v_ref = 0,6 m/s`, tỉ lệ tới đích theo 4 mức nhiễu LiDAR là: `0/5` (nhiễu `0,00 m`), `1/5` (nhiễu `0,02 m`, thời gian TB `11,4 s`), `1/5` (nhiễu `0,05 m`, `11,4 s`) và `3/5` (nhiễu `0,10 m`, `12,93 s`) — thấp hơn rõ rệt so với TN A biết trước bản đồ (`4/5` với `astar` cùng `l_d = 0,6 m`). Nguyên nhân là khi chưa có bản đồ trước, vùng khuất bị coi là trống nên `A*` lập đường sát mép vật cản mới quét; nghịch lý là nhiễu lớn (`0,10 m`) làm điểm trúng LiDAR loang rộng ra, vô tình đẩy đường `A*` ra xa tường hơn nên tỉ lệ qua tăng lên `3/5`.
- Phân tích một lượt hỏng: Seed `4311702645985196135`, mức nhiễu `0,00 m`, `status = collision` tại `t = 10,75 s`, `min_clearance = −0,004 m`, `n_replans = 11` (`map_hits = 482`). Giả thuyết nguyên nhân: không có nhiễu nên tường chỉ dày 1 lớp ô, `A*` ôm sát biên phồng `0,25 m` (biên an toàn chỉ `0,05 m`); khi vào khúc cua với `l_d = 0,6 m` (cộng thêm góc khuất mới lộ sau mỗi chu kỳ `replan_every = 1,0 s`), phần cắt góc của pure pursuit vượt quá `0,05 m` gây va chạm.
- Ranh giới với đường A*: Khi bám đường `A*` (`phase --astar`, cùng `v_ref = 0,6 m/s`), vùng an toàn `5/5` thu hẹp hẳn về `l_d = 0,2 m` trên mọi bề rộng `W = 0,6–1,6 m`; từ `l_d = 0,4 m` tỉ lệ tới đích rớt xuống `0/5` (`W = 0,6 m`) và `3–4/5` (`W ≥ 0,8 m`), và từ `l_d ≥ 0,6 m` gần như va chạm toàn bộ (`0/5`, chỉ `W = 1,6 m` được `2/5` ở `0,6 m` và `1/5` ở `0,8 m`). Lý do là `A*` tự động ôm sát góc trong (chỉ cách tường đúng biên phồng `0,25 m`, tức khoảng hở `0,05 m`) thay vì giữ đường tâm `W / 2`, nên mở rộng `W` không còn giúp tăng khoảng hở ở khúc cua.

## Ghi nhận hỗ trợ

Antigravity: hướng dẫn code và hỗ trợ tôi debug code cho checkpoint 1.
Tài liệu công thức lấy từ video bài giảng, để code checkpoint 1.
Antigravity: Giúp tôi điền báo cáo phần 1, tôi đã tự tính tay IK trên điểm (0.5, 0.2), chỉ nhờ Antigravity trình bày.
Antigravity: code giúp tôi checkpoint 2, checkpoint 3 (TODO 6–7), phần Bonus (`navigate_replan`), gợi ý dự đoán TN A/B và tổng hợp số liệu từ `results.json` vào báo cáo. Toàn bộ mã nguồn và số liệu đã được kiểm tra lại bằng `pytest` và `verify.py --rerun` với MSSV `2A202604111`.