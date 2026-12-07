# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách phát hiện |
|---|---|---|
| OpenAI Codex | Viết mã checkpoint, giải thích công thức, kiểm thử, lập báo cáo | Bản đầu `world_shift` nội suy cả điểm ngoài dải odometry, gây `ExtrapolationError` khi chạy `run.py all`; đã lọc timestamp hợp lệ. Bản đầu `depth_from_ground` cảnh báo chia cho 0; đã dùng `np.divide` với `where`. |

Đã kiểm chứng bằng bộ test công khai và `run.py all` trên log MSHV 2A202603948; các số trong báo cáo được đối chiếu với JSON trong `results/`. Cần tự giải thích được toàn bộ mã khi vấn đáp.

## Việc tốn nhiều thời gian nhất

Ghép đúng hệ toạ độ và thời điểm đo để tách sai extrinsics khỏi độ trễ LiDAR; xử lý các điểm ngoài khoảng odometry.

## Một điều sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp tại lúc cảm biến đo và độ ổn định của phép biến đổi camera–LiDAR sau va chạm hoặc rung động.
