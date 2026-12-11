# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Phạm Ngọc Long
- MSSV: 2A202604111
- Repo: https://github.com/longpham2k2/K5-L3-Track4-DAY25-PhamNgocLong-2A202604111-ROBOT.git

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | A* và làm mượt ở `l_d` 0,6 m thắng vì shortcut giảm độ cong và chiều dài đường, trong khi `l_d`=0,3 m dễ giật hoặc chậm khi cua gấp và `l_d`=1,0 m dễ cắt góc va tường | Trên `tuning`, `astar_smooth` × `l_d` = 0,3 m thắng (5/5 tới đích, 12,93 s); `l_d` = 0,6 m có 1/5 va chạm ở mọi planner và `l_d` = 1,0 m va chạm 2–4/5 | Đúng một phần | Đúng ở chỗ `astar_smooth` thắng và `l_d` = 1,0 m hay cắt góc va tường, nhưng sai ở mức `l_d` tối ưu: `0,3 m` giữ `cte_rms_med` ≈ 0,033 m nên không va chạm, còn `0,6 m` đã có `cte_rms_med` ≈ 0,076 m vượt biên an toàn ~0,05 m gây va chạm |
| B | <điền dự đoán B> | <điền hình dạng ranh giới theo `W × l_d`> | <điền> | <điền> |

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
| 0,6 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 0,8 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,0 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,2 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,4 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,6 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |

- Quan hệ gần đúng của ranh giới: <điền, ví dụ dạng `l_d ≲ f(W)`, dẫn ô cụ thể trong bảng>.
- Giải thích hình học: <điền: pure pursuit nhắm tới điểm cách `l_d`, ở góc hành lang đường thẳng tới điểm đó đi cách tường bao xa? Có ít nhất một phép tính với bán kính robot 0,2 m>.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: <điền một trường hợp và một thí nghiệm thêm>.
- `l_d` chọn tăng hay giảm theo `W`, vì sao quy tắc `choose` (tới đích trước, rồi nhanh) cho kết quả đó: <điền>.

## 4. Giới hạn

1. <điền giới hạn 1, cụ thể, có số nếu được>
2. <điền giới hạn 2>
3. <điền giới hạn 3>

Thảo luận diffusion planner: <điền 2–4 câu: planner học từ dữ liệu vẫn đưa đường cho controller bám, vậy kết quả TN A và TN B có thay đổi không?>

## 5. Bonus

Chỉ giữ và điền các dòng bonus bạn đã làm. Xóa cả mục này nếu bỏ qua bonus.

- Bản đồ tự dựng + lập lại kế hoạch: <điền tỉ lệ tới đích ở nhiễu 0 / 0,02 / 0,05 / 0,1 m, so với TN A ở cùng `l_d` 0,6 m và `v_ref` 0,6 m/s>.
- Phân tích một lượt hỏng: <điền seed, mức nhiễu, `status`, khoảng hở nhỏ nhất, `n_replans`, và giả thuyết nguyên nhân>.
- Ranh giới với đường A*: <điền so với mục 3 ở cùng `v_ref`>.

## Ghi nhận hỗ trợ

Antigravity: hướng dẫn code và hỗ trợ tôi debug code cho checkpoint 1.
Tài liệu công thức lấy từ video bài giảng, để code checkpoint 1.
Antigravity: Giúp tôi điền báo cáo phần 1, tôi đã tự tính tay IK trên điểm (0.5, 0.2), chỉ nhờ Antigravity trình bày.
Antigravity: code giúp tôi checkpoint 2, checkpoint 3 (TODO 6–7), gợi ý dự đoán TN A và tổng hợp số liệu từ `results.json` vào báo cáo phần 2.