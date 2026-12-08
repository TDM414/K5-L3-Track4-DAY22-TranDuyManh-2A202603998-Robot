# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Trần Duy Mạnh  ·  MSSV: 2A202603998  ·  Ngày: 08/12/2026

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503 m, `xyz_p95_m` = 0.6909 m (predictor `noisy`).

- Với 95 % số điểm, robot sai tối đa khoảng **0.6909 m** trong không gian 3D (trung vị là 0.1503 m).
- Phải nhân `median` scaling khi đánh giá theo giao thức KITTI/monodepth2 vì các mô hình depth đơn ảnh thường bị lệch hoặc không xác định được hệ số tỉ lệ toàn cục (ví dụ `noisy` bị nhân 0.8 nên không căn sẽ sai 20 %, `scale ≈ 1.2671 ≈ 1/0.8` khôi phục lại tỉ lệ để đo đúng chất lượng hình học tương đối của bản đồ depth).
- Số đo sau median scaling **không phản ánh độ chính xác khi chạy thật**, vì khi vận hành ngoài thực tế robot không có bản đồ ground-truth dày để tính `median(gt) / median(pred)`. Nếu mô hình tự thân bị lệch thang đo tuyệt đối, phép chiếu 3D khi chạy thật vẫn sai đúng theo độ lệch thang đo đó (như hàng `none` có AbsRel 0.2000 và δ1 chỉ 0.4993).

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

- `lsq_disparity` tốt hơn hẳn (AbsRel giảm từ 0.7454 / 0.1222 / 0.0786 xuống 0.0397 và δ1 đạt 1.0000) vì mô hình depth tương đối được huấn luyện với loss bất biến theo phép biến đổi affine trong không gian **inverse depth (disparity)** (`pred ≈ a / gt + b`). Nghịch đảo trực tiếp ra depth `1 / (a / gt + b)` là một hàm phi tuyến, không thể biểu diễn bằng `s · depth + t`, nên nhân `median` hay hồi quy tuyến tính trên không gian depth (`lsq_depth`) đều để lại sai số hệ thống ở các vùng gần/xa. Khớp `s · pred + t ≈ 1 / gt` trong không gian disparity mới khôi phục đúng phép biến đổi gốc (`s ≈ 0.3297`, `t ≈ -0.0635`).
- Với mô hình **metric** (đầu ra đã là mét), không cần khớp affine trên disparity; chỉ cần báo hàng `none` (độ chính xác tuyệt đối thật khi không có GT), hoặc dùng `median` scaling (nếu nghi ngờ lệch một hệ số tỉ lệ toàn cục).

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98% | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54% | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76% | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88% | 0.0399 | 0.6944 |

- Trong thí nghiệm tổng hợp này, ngay cả mật độ thấp nhất là **1.88 % pixel (mỗi 24 hàng, mỗi 2 cột)** vẫn chấp nhận được vì AbsRel (0.0399) và `xyz_p95_m` (0.6944 m) gần như không đổi so với căn trên GT dày (0.0397 và 0.6929 m).
- Kết luận này **có thể không giữ nguyên trên dữ liệu thật**, vì: (1) nhiễu trên dữ liệu tổng hợp là i.i.d. (độc lập từng pixel), còn trên robot thật điểm LiDAR thường tập trung thành các dải ngang hẹp với độ cao/vùng phủ lệch nhau, dễ thiếu điểm ở vật gần hoặc nền trời/trần; (2) dữ liệu thật có sai số đồng bộ thời gian, sai lệch extrinsic camera–LiDAR và nhiễu có tương quan không gian nên ít điểm neo (< 2 %) dễ làm ước lượng `(s, t)` bị lệch hoặc nhạy với outlier.

## 3. Ngưỡng mặt đường

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

- **Đánh đổi:** Khi tăng `threshold` từ 0.1 lên 0.3 m, `ground_recall` tăng từ 0.9665 lên 0.9999 (giảm các mảng mặt đất sót tạo box giả), nhưng đồng thời `object_points_lost` tăng từ 2.7 % lên 12.9 % và đặc biệt `low_obstacle_points_lost` vọt từ 22.9 % lên tới **98.0 %**.
- Vì chướng ngại thấp chỉ cao 0.20–0.35 m, đặt `threshold = 0.3` sẽ xóa gần như toàn bộ (98 %) điểm của vật cản thấp vào mặt đường, khiến robot không phát hiện được vật cản thấp để tránh. Ngưỡng chấp nhận được là **0.15 m** (giữ được ~56 % điểm vật cản thấp, mất 5.1 % điểm vật thể) hoặc tối đa **0.20 m** (vẫn giữ được ~41 % điểm vật cản thấp, trong khi `ground_recall` đạt 0.9957).

## 4. DBSCAN và box

- Ở thiết lập mặc định (`threshold = 0.15`, `eps = 0.6`) trên seed 5–9, pipeline tạo trung bình **38.2 box/khung** so với chỉ **9.2 box nhãn/khung** (và ở `0.2 / 0.8` là 20.8 vs 9.2). Nguyên nhân: (1) cột, tường và chướng ngại thấp đều được giữ lại sau khi tách mặt đường nhưng **không có trong nhãn ground truth** nên tất cả đều trở thành false positive; (2) bức tường lớn hoặc mảng điểm mặt đất sót bị chia thành nhiều cụm rời nên tạo thêm nhiều box phụ.
- **Gộp và tách vật:** DBSCAN gộp hai vật thành một box khi khoảng cách ngắn nhất giữa hai vật nhỏ hơn `eps` (và đủ mật độ điểm lõi nối liền). Ngược lại, một vật bị tách làm nhiều cụm khi các phần điểm trên cùng vật cách nhau lớn hơn `eps` — hay gặp ở ô tô ở xa (tia LiDAR thưa dần theo phương ngang) hoặc khi một phần vật bị vật khác che khuất ở giữa.
- **Đổi `eps` theo khoảng cách:** Khoảng cách không gian giữa hai tia kế tiếp của LiDAR tăng tuyến tính theo cự ly `r` (`Δs = r · Δθ`). Vì vậy một `eps` hằng số quá nhỏ sẽ làm đứt cụm ở xa, còn `eps` quá lớn sẽ gộp nhầm các vật ở gần. Khi đi xa hơn, `eps` nên tăng tỉ lệ theo khoảng cách `r` (hoặc chia theo vùng cự ly / dùng tọa độ góc `(r, θ, φ)`).

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

- Cấu hình SGBM được chọn trên seed 0–4 theo tiêu chí `xyz_p95_m` nhỏ nhất (0.6845 m) trong các cấu hình có độ phủ ≥ 0.80 là `numDisparities = 32`, `blockSize = 7` (cho độ sâu đo tối thiểu `z_min = f · B / 32 = 0.779 m`). Trên seed giữ lại 5–9 có kết cấu, độ phủ đạt 0.8935, AbsRel 0.0428 và `xyz_p95_m` = 0.6708 m.
- **Vì sao ảnh không kết cấu hỏng:** SGBM dựa vào so khớp khối (block matching) dọc theo hàng quét ngang để tìm độ lệch disparity. Khi bề mặt phẳng và đồng màu (không có kết cấu), mọi cửa sổ lân cận trông gần như giống hệt nhau nên hàm chi phí không có cực tiểu rõ rệt; kiểm tra tính duy nhất (uniqueness) và tương phản loại bỏ nhiều pixel (độ phủ tụt xuống 0.7721), còn các điểm khớp nhầm tạo ra disparity sai lớn đẩy `xyz_p95_m` lên **4.7306 m**.

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

- **Vì sao RMSE và p95 xếp hạng `nearest`/`linear` ngược nhau:** Trên các bề mặt phẳng liên tục chiếm đa số diện tích ảnh, `linear` nội suy mượt nên sai số bình phương trung bình (**RMSE** thấp hơn ở cả 3 mức: 0.1268 vs 0.1455 ở 1 %, 0.0639 vs 0.0718 ở 10 %). Tuy nhiên, tại **mép vật thể** (bước nhảy depth giữa tiền cảnh và hậu cảnh), `linear` nội suy bắc cầu qua khoảng trống tạo ra các điểm "bay" lơ lửng nằm giữa hai bề mặt — đẩy đuôi **xyz_p95** của `linear` lên cao gấp đôi `nearest` (0.0718 m vs 0.0329 m ở 10 %).
- **Robot nên tin chỉ số nào:** Robot nên ưu tiên **`xyz_p95_m`** (và tránh điểm bay từ nội suy tuyến tính qua mép vật), vì va chạm trong điều hướng và né tránh vật cản đến từ phần đuôi các điểm sai số lớn nhất ở biên vật thể chứ không phải sai số trung bình trên vùng phẳng.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.2 | 0.8 | 0.3558 | 0.8043 | 0.4933 | 0.6321 |

- **Lý do chọn (`threshold = 0.2`, `eps = 0.8`):** Trên tập tuning seed 0–4, cấu hình có F1 cao nhất là `threshold = 0.3, eps = 0.8` (F1 = 0.5045), nhưng nó làm mất tới **97.98 %** điểm của chướng ngại vật thấp (`low_obstacle_points_lost = 0.9798`), quá nguy hiểm cho robot phải tránh vật cản thấp. Cặp `threshold = 0.2, eps = 0.8` đạt recall cao nhất trên tập tuning (0.7368, bằng với `0.3 / 0.8`), đạt F1 = 0.3333 (tăng hơn 50 % so với mặc định 0.15 / 0.6 là 0.2186), nâng `ground_recall` lên 0.9957 (giảm mạnh box rác từ mặt đường sót) trong khi vẫn giữ lại được hơn 41 % điểm vật cản thấp (`low_obstacle_points_lost = 0.5866`). Trên tập giữ lại seed 5–9, cấu hình này giữ nguyên recall 0.8043, tăng precision từ 0.1937 lên 0.3558 (F1 từ 0.3122 lên 0.4933, mean IoU 0.4911).
- **Rủi ro khi chuyển sang dữ liệu thật (KITTI / VinFast):** Đường thật có độ dốc, độ cong, gờ giảm tốc và vỉa hè thay đổi cục bộ mạnh hơn mô hình mặt phẳng toàn cục đơn lẻ của RANSAC, nên một ngưỡng `threshold` cố định có thể vừa làm sót mặt đất ở xa (tăng FP) vừa ăn nhầm lề đường/vật thấp ở gần; ngoài ra box thẳng trục `yaw = 0` khi gặp xe xoay nghiêng hoặc cây/cột sát xe dễ bị tụt IoU hoặc bị gộp cụm nếu không dùng phân vùng mặt đường cục bộ (như Patchwork++) và detector box xoay.

## Bonus (nếu làm)

Không thực hiện phần bonus.

## Dùng AI

Dùng công cụ AI hỗ trợ viết và kiểm thử các hàm TODO 1–9 (`camera.py`, `metrics.py`, `lidar.py`, `stereo.py`), chạy các script đánh giá `run_all.py` và tổng hợp số liệu đối chiếu với `results.json` / `results/*.csv` trong báo cáo.
