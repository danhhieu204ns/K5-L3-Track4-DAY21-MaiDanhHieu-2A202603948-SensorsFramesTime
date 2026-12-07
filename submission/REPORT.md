# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

MSHV: 2A202603948. Số liệu lấy từ `results/` do `run.py all` sinh.

## 1. Dự đoán

Các nhận định sau được ghi sau khi đã bắt đầu viết mã, nên không phải dự đoán trước thí nghiệm theo đúng trình tự CP0.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Vì sao đứng yên vẫn lệch? | Sai góc và vị trí lắp LiDAR so với camera. |
| 2 | Vì sao chạy lại lệch thêm? | Timestamp LiDAR trễ, dẫn đến dùng pose sai thời điểm. |
| 3 | Lệch nào đổi theo khoảng cách? | Lệch tịnh tiến giảm gần theo 1/Z; lệch xoay gần như cố định. |
| 4 | Lệch nào đổi theo vận tốc? | Lệch thời gian tăng gần tuyến tính với tốc độ. |
| 5 | Đoạn nào đo τ rõ nhất? | S3 quay tại chỗ 90°/s. |
| 6 | Mất GNSS 30 s tin nguồn nào? | Encoder, vì IMU có bias và GNSS cuối bị cũ. |

## 2. Cảm biến (CP1)

| Luồng | Tần số (Hz) | Khoảng mất mẫu (bắt đầu, độ dài) | Độ cũ p95 lúc có ảnh (ms) |
|---|---:|---|---:|
| camera | 29,997 | (9,673 s, 0,067 s); (17,974 s, 0,067 s) | — |
| LiDAR | 9,999 | Không có | 82,085 |
| odom | 100,000 | Không có | 9,858 |
| GNSS | 10,000 | (11,950 s, 3,100 s) | 2051,741 |

Sau 30 s mất GNSS, sai số vị trí: IMU **28,708 m**, encoder **0,637 m**, giữ mẫu GNSS cuối **45,000 m**. Bias gia tốc tích phân một lần tạo sai số vận tốc tỷ lệ t; tích phân lần hai tạo sai số vị trí tỷ lệ t². Bias gyro đứng yên là −0,009114 rad/s, tương đương trôi yaw −31,33° nếu kéo dài 60 s.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử phân biệt | Số đo | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch ngang 8,992–13,457 px | Sai extrinsics xoay và tịnh tiến | Fit Δu = a + b/Z trên S0; cả a và b khác 0 | θ = −1,033°; d = 4,696 cm; RMS trước/sau = 12,293/0,054 px | Hiệu chỉnh `T_B_L` | `results/calib_corrected.json`, rồi cập nhật calib robot |
| Chạy: cọc dịch 0,169 m ở S1 | Timestamp LiDAR trễ | So S1 1,5 m/s với S2 0,75 m/s; quét cost τ | τ = 112 ms; dịch S1/S2 = 0,1689/0,0856 m; tỷ số 1,972 | Gắn timestamp lúc đo hoặc trừ τ khi nội suy pose | Driver timestamp và bước đồng bộ |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Ảnh và LiDAR chỉ ràng buộc biến đổi tương đối `T_C_L = inv(T_B_C) @ T_B_L`. Nhiều cặp `T_B_C`, `T_B_L` tạo cùng phép biến đổi; lab giữ `T_B_C` cố định.
2. S0 đứng yên nên `curves.S0` gần phẳng (RMS 0,889–1,020 px). S2 chạy chậm có đáy thoải (0,911–1,532 px); S3 quay nhanh có đáy rõ (1,143–272,620 px). Xem `results/cp5_time.json` và hình cost.
3. Chỉ có S0 thì tìm được lệch lắp đặt tương đối, không tìm được τ. Sau va chạm cần S0 và các đoạn chạy ở tốc độ khác nhau hoặc quay.
4. `tau_initial_calib_ms` = **118 ms**, lớn hơn τ theo calib đã sửa **6 ms**. Sai extrinsics có thể bị phép tối ưu thời gian hấp thụ một phần, nên cần hiệu chỉnh không gian trước.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng test trước khi sửa | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Không lưu thông báo trước sửa; test ảnh không vuông sẽ sai | Đảo `cx` và `cy` | Dùng `K[0,2]` cho u, `K[1,2]` cho v |
| B2 `frames.chain` | Không lưu thông báo trước sửa; phép ghép T sai | Nhân ma trận ngược thứ tự | `out = out @ T` |
| B3 `frames.R_B_from_C` | Không lưu thông báo trước sửa; trục y_B sai dấu | y_B phải bằng −x_C | Hàng thứ hai thành `[-1,0,0]` |
| B4 `timing.camera_time` | Không lưu thông báo trước sửa; τ sẽ cộng độ trễ truyền ảnh | Dùng `t_recv` | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Cả sáu nhận định ở mục 1 phù hợp số đo, nhưng được ghi sau khi bắt đầu viết mã nên không tính là dự đoán độc lập. CP4 giảm RMS 12,293 xuống 0,054 px; CP5 tìm τ 112 ms, tỷ số dịch S1/S2 là 1,972; S3 có dải cost rộng nhất; encoder sai 0,637 m so với IMU 28,708 m và GNSS 45 m.

## 7. Deskew

Trên 32 vòng quét S3, RMS điểm tường giảm từ **0,1401 m** xuống **0,0167 m**. Deskew bù chuyển động trong một vòng quét khi pose và timestamp đúng; nó không tự sửa sai lắp đặt, đồng hồ hay pose.

## 8. Giới hạn

Log mô phỏng có cọc đứng yên, LiDAR đã phân đoạn, odometry coi là chuẩn và distortion camera bằng 0. Robot thật có vật chuyển động, lỗi phân đoạn, pose trôi, méo ảnh và rung cơ khí; residual có thể lớn hơn và các nguyên nhân khó tách hơn.
