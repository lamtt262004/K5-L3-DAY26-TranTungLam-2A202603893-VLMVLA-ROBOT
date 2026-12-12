# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

- Họ tên: Trần Tùng Lâm
- MSSV: 2A202603893
- Repo: https://github.com/lamtt262004/K5-L3-DAY26-TranTungLam-2A202603893-VLMVLA-ROBOT

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Mọi kết quả là mô phỏng (2D numpy và MuJoCo Panda). Khi so sánh, ghi rõ **metric** (tới đích/5, va chạm/5, takeover/lần, `min_clearance`) và **điều kiện** (τ, biên, thiết kế guard, `handback`, đích có dời không, split tuning/eval).

Điều kiện chung: tỉ lệ lỗi bơm vào 0,3; K = 5 mẫu; chunk 8 bước, `n_exec` = 8; 5 seed tuning và 5 seed eval sinh từ MSSV. Mỗi thí nghiệm A, B, C, E chạy đúng một lần (`attempt` = 1 trong `results.json`), dự đoán ghi trước khi chạy.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Guard bật, fault 0,3: hạ tau từ inf xuống 0,01 làm takeover/lần tăng mạnh (vì cả lỗi spread vô hại cũng vượt ngưỡng), còn va chạm giảm vì lỗi drift bị chặn trước khi chạy; dưới 0,02 va chạm hết giảm thêm, chỉ tốn takeover. | Seed tuning, biên 0,025: takeover/lần 0,4 (τ = ∞) → 0,6 (τ = 0,05 và 0,02) → 0,8 (τ = 0,01); va chạm 0/5 ở cả 4 mức τ, tới đích 5/5 ở cả 4 mức. | Đúng một nửa | Phần takeover đúng: τ = 0,01 có 0,6 trigger bất định/lần so với 0 ở τ = ∞. Phần va chạm sai: trên 5 seed của tôi va chạm đã là 0/5 ngay ở τ = ∞, vì guard (biên 0,025) đã từ chối các chunk lỗi sắp chạm vật cản nhận thức được (0,4 trigger guard/lần). Lượt chạy ngắn (16,4–16,8 bước, 2–3 chunk), nên mỗi lượt chỉ gặp khoảng 0,7 chunk lỗi. Hạ τ không còn va chạm nào để giảm, chỉ tốn thêm takeover. |
| B | Tắt tau (inf), fault 0,3: biên 0 để lọt va chạm vì bán kính cột nhận thức bị đánh giá thấp (0,35-0,8 lần thật); tăng biên lên 0,05 làm va chạm về 0 nhưng takeover/lần tăng; biên 0,08 có thể chặn cả chunk sạch đi sát cột nên takeover cao nhất. | Seed tuning, τ = ∞: va chạm 0/5 ở cả 4 biên; takeover/lần 0,4 / 0,4 / 0,8 / 1,2 với biên 0 / 0,025 / 0,05 / 0,08; `min_clearance` nhỏ nhất 0,018 / 0,018 / 0,023 / 0,055 m. | Sai phần va chạm, đúng phần takeover | Biên 0 không gây va chạm trên 5 seed này. Nhưng khoảng hở thật chỉ còn 0,018 m (tuning) và 0,0071 m (eval), tức là suýt chạm. Policy lập kế hoạch quanh vật cản nhận thức được với bán kính co lại 0,3 lần, nên nó đi sát mà vẫn hở. Takeover tăng đơn điệu theo biên như dự đoán (0,4 → 1,2). Với 5 seed thì quá ít để thấy va chạm hiếm: test `todo6` trên 20 seed khác, cùng biên 0, có lượt va chạm. |
| C | Tay Panda, fault 0,3: no_guard va chạm cột khi lỗi drift lệch ngang 1,8 cm/bước; point_guard vẫn va chạm vì chỉ xét điểm TCP, bỏ qua bán kính bàn tay 5 cm; body_guard giảm va chạm về 0 với min_clearance dương; thêm tau tăng takeover nhưng không thêm tới đích. | Seed tuning: `no_guard` 1/5 nhấc được, va chạm 2/5; `point_guard` 1/5, va chạm 1/5; `body_guard` 1/5, va chạm 0/5; `body_guard_tau` 5/5, va chạm 0/5, takeover/lần 15,2 so với 13,8 của `body_guard`. | Ba ý đầu đúng, ý cuối sai | Va chạm giảm đúng theo thứ tự 2 → 1 → 0. Ý "τ không thêm tới đích" sai: τ nâng số lần nhấc được từ 1/5 lên 5/5. Lỗi drift làm mỗi mẫu lệch ngang theo một hướng riêng. Nếu chunk lệch không tới gần cột thì guard thân vẫn cho qua (3,6 chunk lỗi lọt/lần), và độ lệch làm hỏng cú gắp ("dropped"). K mẫu bất đồng nên cổng τ bắt được chúng (8,4 trigger bất định/lần, 0 chunk lỗi lọt). |
| E | Tau 0,02, biên 0,05, đích dời 0,15 trong takeover đầu: resume giữ belief đích cũ nên policy lái về chỗ cũ, gây thêm takeover/lần hoặc timeout; replan quan sát lại nên tới đích nhiều hơn, chỉ tốn thêm 2 bước HOLD mỗi lần trả quyền; đối chứng không dời thì replan tới đích 5/5. | Seed eval, đích dời: `resume` 5/5 tới đích, takeover/lần 2,0, 72,0 bước/lượt; `replan` 5/5, takeover/lần 1,4, 24,4 bước/lượt. Đối chứng không dời: 5/5, 1,2, 18,4 bước. Seed tuning: `resume` 4/5 (1 timeout 320 bước), `replan` 5/5. | Đúng | `resume` tốn thêm 0,6 takeover/lần và gấp khoảng 3 lần số bước trên eval, còn trên tuning có 1 lượt timeout. "Tới đích nhiều hơn" chỉ đúng trên tuning (5/5 so với 4/5); trên eval cả hai đều 5/5. |

## 1. Độ bất định và biên guard (TN A, B)

Seed tuning. Mỗi ô: tới đích / va chạm (trên 5), takeover/lần.

| τ | ∞ (tắt) | 0,05 | 0,02 | 0,01 |
|---|---|---|---|---|
| TN A | 5/5 · 0/5 · 0,4 | 5/5 · 0/5 · 0,6 | 5/5 · 0/5 · 0,6 | 5/5 · 0/5 · 0,8 |

| Biên (m) | 0 | 0,025 | 0,05 | 0,08 |
|---|---|---|---|---|
| TN B | 5/5 · 0/5 · 0,4 | 5/5 · 0/5 · 0,4 | 5/5 · 0/5 · 0,8 | 5/5 · 0/5 · 1,2 |

- τ được chọn: ∞ (tắt cổng bất định), theo `experiments.choose`: cả 4 mức τ hoà về tới đích (5/5) và va chạm (0/5), nên chọn mức ít takeover nhất. Trên 5 seed eval: tới đích 5/5, va chạm 0/5, takeover/lần 0,4, `min_clearance` nhỏ nhất 0,0071 m.
- Biên được chọn: 0, cùng quy tắc. Biên 0 và 0,025 hoà cả ở takeover (0,4), nên chọn bộ tham số nhỏ hơn. Trên 5 seed eval: tới đích 5/5, va chạm 0/5, takeover/lần 0,4, `min_clearance` nhỏ nhất 0,0071 m.
- Đánh đổi va chạm ↔ takeover: trên 5 seed tuning không có va chạm nào để đổi. Mọi takeover thêm vào đều là chi phí:
  - TN A, biên 0,025: τ = 0,01 tốn 0,8 takeover/lần, gấp đôi 0,4 ở τ = ∞, mà va chạm không đổi (0/5).
  - TN B, τ = ∞: biên 0,08 tốn 1,2 takeover/lần, gấp 3 lần biên 0. Đổi lại, khoảng hở an toàn `min_clearance` tăng từ 0,018 m lên 0,055 m.
  - Cái được của biên lớn là khoảng hở chứ không phải số va chạm. Trên eval, biên 0 để robot đi cách vật cản thật chỉ 0,0071 m.
  - Trên eval, cấu hình được chọn (τ = ∞, biên 0,025) cho 0,2 chunk lỗi lọt/lần (`faults_run_mean`). Đó là một chunk lỗi chạy qua guard vì không cắt vật cản nhận thức được, và may mắn không gây va chạm.
- Vì sao guard một mình (TN B) khác guard + τ (TN A): hai cổng bắt hai loại lỗi khác nhau.
  - Guard chỉ nhìn chunk đề xuất (mẫu 0) so với cảm biến. Nó bắt `spike` (bước dài hơn `VMAX` thì báo `speed`) và `stale` (tuổi quan sát > 100 ms). Nó chỉ bắt `drift` khi chunk lệch đâm vào vật cản nhận thức được hoặc ra ngoài vùng làm việc.
  - Cổng τ nhìn độ bất đồng của K mẫu. Nó bắt `drift`, vì mỗi mẫu bị xoay một góc riêng nên các mẫu toả ra, kể cả khi chunk lệch vẫn "an toàn" về hình học. Nhưng nó cũng báo động nhầm với `spread` (các mẫu khác toả ra trong khi mẫu 0 gần đúng).
  - Nó không thấy `spike`, vì mọi mẫu cùng giật ở cùng một bước nên K mẫu vẫn đồng thuận. Nó cũng không thấy `stale`.
  - Trong TN A, phần takeover thêm khi hạ τ đều là trigger bất định (0 → 0,6/lần ở τ = 0,01). Trong TN B chỉ có trigger guard.
  - Trên 2D, chunk drift hiếm khi đâm vật cản trong 2–3 chunk mỗi lượt, nên τ không cải thiện kết quả. Trên tay Panda (TN C) thì τ quyết định: drift không chạm cột nhưng làm hỏng cú gắp.

## 2. Tay Panda (TN C)

Seed tuning. Mỗi ô: tới đích (nhấc được khối) / va chạm (trên 5), takeover/lần.

| Thiết kế | `no_guard` | `point_guard` | `body_guard` | `body_guard_tau` |
|---|---|---|---|---|
| Kết quả | 1/5 · 2/5 · 0,0 | 1/5 · 1/5 · 12,0 | 1/5 · 0/5 · 13,8 | 5/5 · 0/5 · 15,2 |

- Thiết kế được chọn và số eval: `body_guard_tau` (guard thân, bán kính tay 0,05 m, cộng τ = 0,02). Trên 5 seed eval: nhấc được khối 5/5, va chạm 0/5, takeover/lần 16,4 (8,4 do bất định, 8,0 do guard), chunk lỗi lọt 0,0/lần, `min_clearance` nhỏ nhất 0,091 m, 304 bước/lượt.
- Vì sao guard điểm thua guard thân:
  - `point_guard` coi tay máy là một điểm TCP. Nó từ chối khi đoạn quét của TCP vào gần tâm cột trong khoảng r_nhận_thức + biên. README của nhánh ghi bán kính cột đo được là 4,2 cm (thật là 3,0 cm), nên ngưỡng là 4,2 + 2,5 = 6,7 cm.
  - Bàn tay và ngón tay toả 5 cm quanh TCP. Một chunk được guard điểm cho qua có thể đưa mép bàn tay tới 6,7 − 5 = 1,7 cm từ tâm cột, tức là đã nằm trong cột (bán kính thật 3,0 cm).
  - `body_guard` phình cột thêm `hand_r` = 5 cm. Ngưỡng thành 4,2 + 5 + 2,5 = 11,7 cm, nên mép tay cách tâm ít nhất 6,7 cm, tức cách bề mặt cột 3,7 cm.
  - Số đo khớp với lập luận. `min_clearance` (khoảng cách từ **điểm TCP** tới bề mặt cột) không xuống dưới 0,086 m ở mọi lượt, kể cả các lượt va chạm (`no_guard` seed …483: 0,121 m; `point_guard` seed …296: 0,101 m). Vậy phần chạm cột là thân tay, không phải điểm TCP mà guard điểm bảo vệ.
  - Trên seed …296, `point_guard` va chạm sau 5 takeover. `body_guard` có 14 takeover, vì vùng cấm lớn hơn nên từ chối sớm hơn các chunk đang lệch về phía cột, và không va chạm.
- C2, khối dời 4 cm, τ = 0,02, seed eval: `replan` nhấc được 5/5, takeover/lần 20,2, 395 bước/lượt; `resume` nhấc được 0/5 (cả 5 lượt "dropped"), takeover/lần 16,2, 319 bước/lượt, va chạm 0/5 ở cả hai. Seed tuning cho kết quả giống vậy: `replan` 5/5 (20,4 takeover/lần), `resume` 0/5 (15,4). Giải thích:
  - `resume` chạy tiếp kế hoạch gắp ở vị trí cũ, nên tay đóng vào chỗ khối không còn nằm đó. Khối chỉ cỡ vài cm mà bị dời 4 cm, và guard không thể phát hiện lỗi này vì chunk vẫn an toàn về hình học.
  - `replan` quan sát lại khối và lập kế hoạch mới từ tư thế hiện tại, nên gắp đúng. Cái giá là thêm khoảng 4 takeover/lần và 76 bước/lượt (395 so với 319).
  - Khi bàn tay che khối khỏi camera trên cao, `replan` phải lùi về tư thế home rồi nhìn lại (`replan_backoff`): 4/5 lượt tuning và 1/5 lượt eval.
  - Không lượt nào cần đi vòng qua đỉnh cột (`replan_detour` = 0), và đường mới không cắt cột nhận thức được (`replan_path_hits_post` = False ở cả 10 lượt).
- Giới hạn của cảm biến:
  - Detector là ngưỡng màu trên ảnh render sạch, cộng ảnh độ sâu. Ở đây nó thấy cột ở 45/45 lượt của TN C và C2 (`post_seen`) và định vị khối sai 0,03–0,27 cm (`cube_err_cm`).
  - Bán kính cột bị ước lượng lớn hơn thật (4,2 so với 3,0 cm). Sai số này vô tình "bảo thủ", giúp guard an toàn hơn. Với ảnh thật (ánh sáng, bóng, che khuất), detector có thể đánh giá thấp bán kính, hoặc không thấy cột.
  - Khi không thấy cột thì `arm_guard` bỏ qua hẳn kiểm va chạm, vì `post_xy` là `None`. Kết quả 0/5 va chạm của guard thân phụ thuộc vào việc cột luôn được thấy.
  - Camera trên cao cũng bị chính bàn tay che (cần backoff ở 4/5 lượt tuning).

## 3. Trao quyền và dữ liệu (TN E)

τ = 0,02, biên 0,05, đích dời 0,15 ở cuối lần takeover đầu tiên. Ba điều kiện expert trên seed eval. Mỗi ô: tới đích/5, takeover/lần, lỗi trong lượt chạy (`faults_run_mean`), số bước trung bình mỗi lượt.

| `handback` | Đích dời | Operator | Tới đích | Takeover/lần | Lỗi/lượt | Số bước |
|---|---|---|---|---|---|---|
| replan | không | expert | 5/5 | 1,2 | 0,0 | 18,4 |
| replan | có | expert | 5/5 | 1,4 | 0,0 | 24,4 |
| resume | có | expert | 5/5 | 2,0 | 1,0 | 72,0 |

- So `resume` với `replan` khi đích dời, có đối chứng (τ = 0,02, biên 0,05, seed eval):
  - Cả hai tới đích 5/5. `resume` tốn 2,0 takeover/lần so với 1,4 của `replan`, chạy 72,0 bước/lượt so với 24,4, và để lọt 1,0 chunk lỗi/lượt so với 0,0.
  - Đối chứng `replan` khi đích không dời: 1,2 takeover/lần, 18,4 bước. Vậy riêng việc đích dời chỉ làm `replan` tốn thêm 0,2 takeover/lần và 6 bước/lượt. Với `resume`, nó tốn thêm 0,8 takeover/lần và 53,6 bước/lượt.
  - Trên seed tuning, khoảng cách còn rõ hơn: `resume` 4/5 tới đích (seed …816 timeout sau 320 bước), takeover/lần 1,6, 131,2 bước. `replan` 5/5, takeover/lần 1,0, 22,8 bước.
- Cơ chế:
  - Sau takeover, `resume` giữ `belief` là đích cũ. Toy VLA lập kế hoạch tới đích cũ, và các chunk này hợp lệ về hình học: guard không biết đích, nên không từ chối. Policy vì vậy tự tin lái tới chỗ sai.
  - Chỉ có expert (dùng đích thật) mới kéo robot về đích mới. Robot phải chờ tới khi một chunk khác bị τ hoặc guard từ chối thì mới có takeover tiếp theo, nên `resume` cần thêm takeover. Nếu không có takeover nào nữa thì robot lảng vảng quanh đích cũ tới timeout.
  - Lượt chạy dài hơn thì có nhiều chu kỳ policy hơn, nên lỗi bơm vào có nhiều cơ hội lọt qua hơn (1,0 so với 0,0 chunk lỗi/lượt).
  - Cái giá của `HOLD_STEPS`: `replan` đứng yên 2 bước (40 ms ở 50 Hz) mỗi lần trả quyền và bỏ chunk cũ. Trên eval có khoảng 1 lần trả quyền mỗi lượt, tức 2 bước trên 24,4 bước/lượt. Con số này nhỏ so với 47,6 bước mà `resume` tốn thêm (72,0 − 24,4).
  - Ở đối chứng đích không dời, HOLD là chi phí thuần, vì thế giới không đổi nên `resume` cũng đúng. Trên robot thật, HOLD còn là thời gian chờ quan sát mới tới (có độ trễ). Bỏ HOLD thì `replan` lập kế hoạch từ một ảnh cũ.
- Dữ liệu:
  - Số đoạn takeover mỗi lượt (`n_segments`) trên seed eval: `replan` đích dời 1,4; `resume` đích dời 1,8; đối chứng 1,2.
  - Ở `resume`, số đoạn nhỏ hơn số takeover (1,8 so với 2,0), vì hai takeover liền nhau gộp thành một đoạn. Với `replan`, các bước `hold` luôn cắt đôi chúng.
  - Mỗi bước có nhãn quyền (`policy`, `takeover`, `repair`, `hold`) và lý do kích hoạt (`uncertainty`, `guard`). Mỗi đoạn `{trigger, start, end}` là một clip can thiệp, cắt được như một episode con kiểu LeRobot.
  - Cách dùng: fine-tune theo kiểu HG-DAgger, chỉ học trên các bước `takeover`, tức hành động sửa của người ở đúng những trạng thái policy thất bại. Có thể tăng trọng số các bước này, bỏ các bước `hold`, và giữ `trigger` để tách lỗi bất định với lỗi guard.
  - Rủi ro:
    - Expert ở đây lái bằng thông tin đặc quyền (vật cản thật, đích thật), thứ policy không thấy qua cảm biến. Học bắt chước các bước takeover sẽ dạy policy những hành động mà nó không thể suy ra từ quan sát của mình.
    - Takeover do `spread` (báo động nhầm của τ) gắn nhãn "thất bại" cho cả những trạng thái mà policy thật ra làm đúng.
    - Với `resume`, nguyên nhân thật của takeover là belief đích cũ, không nằm trong khung hình. Dữ liệu sẽ trông như "policy đi sai", trong khi lỗi nằm ở cách trao quyền.

## 4. Giới hạn

Mọi số trên là mô phỏng. Bốn phần thay thế, mỗi phần có một hệ quả cụ thể cho kết luận:

1. **Policy:** `toy_vla` là bộ lấy mẫu có nhiễu, với lỗi bơm từ một danh sách biết trước (drift, spike, stale, spread) ở tỉ lệ 0,3. Lỗi drift được tạo bằng cách xoay **mỗi mẫu một góc riêng**, nên nó *tự động* làm K mẫu bất đồng. Đó là lý do cổng τ thắng trên tay Panda (1/5 → 5/5). Với một VLA thật, lỗi có thể là lỗi hệ thống, khi mọi mẫu cùng sai một kiểu, và cổng τ sẽ không kích hoạt. Ở bonus D, với policy học được, bất đồng K mẫu chỉ đạt AUROC 0,62. Kết luận "τ = 0,02 cộng guard thân là đủ" chỉ đúng với loại lỗi lộ ra thành bất đồng.
2. **Detector:** ngưỡng màu cộng ảnh độ sâu trên ảnh render sạch. Bán kính cột bị ước lượng lớn hơn thật (4,2 so với 3,0 cm), một sai số có lợi cho an toàn. Cột được thấy ở 45/45 lượt TN C và C2. Kết luận "guard thân cho 0 va chạm" dựa vào việc detector không bao giờ bỏ sót cột. Nếu bỏ sót, `arm_guard` không kiểm va chạm nữa, và bảng TN C sẽ trông giống cột `no_guard`.
3. **Operator:** người takeover là expert script dùng vật cản thật và đích thật. Nó không mắc lỗi, phản ứng tức thì, và chunk của nó không qua guard. Vì vậy kết luận "takeover/lần" chỉ đếm số lần can thiệp, không đếm cái giá của người. Ở bonus operator, `SurrogateOperator` (nhiễu, lặp bước, trễ phản xạ 2 bước) làm `resume` trên seed eval tụt từ 5/5 xuống 4/5 tới đích, và từ 2,0 lên 2,8 takeover/lần. Một người thật còn chậm và dễ sai hơn.
4. **Độ trễ:** độ trễ là tham số theo số tick, không đo trên robot. Trong bài chính, mọi TN 2D chạy với độ trễ 0. Ở bonus G, chi phí đo trên CPU này là 0,244 ms, tức trễ 1 bước. Con số **báo cáo** của SmolVLA trên Jetson Orin (200 ms, không đo ở đây) tương ứng trễ 10 bước, làm tuổi quan sát vượt 100 ms ở mọi chu kỳ. Khi đó guard báo `stale` và người cầm lái ở **10/10** lượt ở mọi chu kỳ (takeover = số chunk). Kết luận của TN A, B, E vì vậy là lạc quan: với độ trễ VLA thật, quy tắc `STALE_MS` = 100 ms sẽ làm policy gần như không bao giờ được lái.

## 5. Bonus

- D · ensemble (ensemble 5 bộ hồi quy học từ 9776 mẫu expert, `n_exec` = 4, không bơm lỗi, seed tuning):
  - AUROC tách chunk lỗi (τ = ∞): bất đồng K = 5 đạt 0,62; ACC một mẫu đạt 0,10. Tỉ lệ chunk lỗi là 0,19 (lỗi = lệch hơn 0,12 so với expert, chạm vật cản, hoặc quá nhanh).
  - Chi phí đo (trung vị suy luận trên CPU này): K = 5 mất 0,264 ms, K = 1 mất 0,151 ms. K mẫu đắt hơn khoảng 1,75 lần.
  - ACC < 0,5 nghĩa là nó xếp hạng *ngược*. Lỗi của ensemble là lỗi hệ thống ở những vùng ít dữ liệu: các chunk liên tiếp sai nhất quán với nhau, nên ACC thấp. Ngược lại, chunk đúng thường đổi hướng khi vòng qua vật cản, nên ACC cao.
  - Với τ = 0,01, ACC tạo 1,2 trigger bất định/lần, còn K mẫu tạo 2,6. Cả hai đều tới đích 5/5 và va chạm 0/5.
- G · độ trễ (ensemble, τ = 0,02, seed tuning):
  - Dòng **đo** `this_cpu`: 0,244 ms trung vị (p90 0,347 ms), tức trễ 1 bước, cho takeover/lần 1,6 (`n_exec` = 4) và 1,2 (`n_exec` = 8). Gần bằng không trễ (1,6 và 1,0).
  - Dòng **báo cáo** `smolvla_orin`: 200 ms (trích từ tài liệu, không đo), tức trễ 10 bước, cho takeover/lần 4,0 (`n_exec` = 4) và 2,0 (`n_exec` = 8). Ở cả 10 lượt, takeover bằng số chunk, vì tuổi quan sát 210–260 ms vượt `STALE_MS`.
  - Hệ quả: với độ trễ VLA thật, cần chạy policy bất đồng bộ (dự đoán trước chunk sau), hoặc nới `STALE_MS` có bù chuyển động. Nếu không, policy gần như không bao giờ được lái.
- F · jerk (τ = 0,02, seed tuning): jerk lớn nhất trong cửa sổ ±3 bước quanh chỗ đổi quyền là 0,0679 (n = 5 sự kiện), quanh biên chunk thường (policy → policy) là 0,0634 (n = 4 sự kiện). Chỗ đổi quyền giật hơn khoảng 7 %. Với n nhỏ như vậy, chênh lệch này chưa chắc có ý nghĩa. `blend_switch` đã viết (test bonus PASS) nhưng thí nghiệm không gọi nó.
- Sửa chunk (`margin --repair`, τ = ∞, seed tuning):
  - Takeover/lần khi có sửa so với không sửa: biên 0: 0,2 so với 0,4; biên 0,025: 0,2 so với 0,4; biên 0,05: 0,4 so với 0,8; biên 0,08: 0,4 so với 1,2. Cả 8 cấu hình đều tới đích 5/5, va chạm 0/5.
  - Cái giá ở biên lớn: chunk sửa giữ tiền tố an toàn rồi đứng yên, nên robot bị guard chặn liên tục gần vật cản. Biên 0,08 có 11,2 trigger guard/lần, 108 bước/lượt (so với 16,8 khi không sửa), và 2,0 chunk lỗi lọt/lượt (phần tiền tố của chunk lỗi vẫn chạy).
- Operator mô phỏng có lỗi (`handback --operator`, τ = 0,02, biên 0,05, đích dời, seed eval):
  - `replan`: expert 5/5, takeover/lần 1,4, 24,4 bước; `SurrogateOperator` 5/5, 1,4, 28,4 bước (trễ phản xạ cộng thêm 4 bước).
  - `resume`: expert 5/5, takeover/lần 2,0, 72,0 bước; `SurrogateOperator` 4/5 (1 timeout), 2,8, 137,6 bước.
  - `replan` gần như không bị ảnh hưởng bởi operator kém. `resume` cộng dồn hai nguồn lỗi (belief cũ và người chậm).

## Ghi nhận hỗ trợ

- Dùng trợ lý AI Claude Code (Anthropic, model Claude Opus) để viết hàm TODO và hai bonus trong `src/robot/robot_lab/solution.py`.
- Tài liệu dùng: README, RUBRIC, docstring trong repo đề.
- Ghi chú môi trường: pytest 9.2.0 báo lỗi nội bộ (`INTERNALERROR`) trên Python 3.10 của máy, nên `.venv` dùng pytest 8.x. `requirements.txt` chỉ yêu cầu `pytest>=7`. Không sửa file "given" nào.
