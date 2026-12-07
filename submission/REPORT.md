# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

**MSHV:** 2A202603731  
**Ghi chú về mục dự đoán:** theo đúng yêu cầu, dự đoán cần được ghi trước khi viết mã. Do bài được thực hiện theo yêu cầu hỗ trợ sau khi repo đã được mở, sáu câu dưới đây là dự đoán lý thuyết ghi hồi cứu, không phải dự đoán tiền nghiệm; mục 6 vì vậy chỉ đối chiếu với số đo, không tự nhận là đã dự đoán trước.

## 1. Dự đoán

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Dự đoán lý thuyết (ghi hồi cứu): sai extrinsics giữa LiDAR và camera; khi đứng yên, độ trễ thời gian không tạo ra dịch chuyển. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Dự đoán lý thuyết (ghi hồi cứu): timestamp LiDAR trễ; vị trí dùng để ghép ảnh bị dịch xấp xỉ vận tốc nhân độ trễ. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Dự đoán lý thuyết (ghi hồi cứu): lệch tịnh tiến giảm gần theo 1/Z; lệch xoay gần như không đổi theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Dự đoán lý thuyết (ghi hồi cứu): lệch do thời gian tăng tuyến tính theo vận tốc; chạy nửa tốc độ thì dịch chuyển xấp xỉ một nửa. |
| 5 | Đoạn nào đo độ lệch thời gian rõ nhất? | Dự đoán lý thuyết (ghi hồi cứu): S3 quay tại chỗ, do chuyển động góc làm thay đổi phép chiếu mạnh và tạo đường cost theo τ rõ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất? | Dự đoán lý thuyết (ghi hồi cứu): encoder, vì tích phân gia tốc IMU trôi theo t² còn giữ GNSS cuối bỏ qua cả quãng đường đã đi. |

## 2. Cảm biến (CP1)

Số liệu lấy từ `results/cp1_sensors.json`.

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---:|---|---:|
| Camera | 30.005 | [2.373 s, 67.2 ms], [16.474 s, 66.5 ms] | — |
| LiDAR | 10.000 | Không phát hiện | 68.307 |
| Odom | 100.000 | Không phát hiện | 9.852 |
| IMU | 200.000 | Không phát hiện | — |
| GNSS | 10.000 | [11.950 s, 3.100 s] | 2051.704 |

Sai số vị trí sau 30 s mất GNSS: IMU **20.077 m**, encoder **0.567 m**, giữ mẫu GNSS cuối **45.000 m**. Encoder có sai số nhỏ nhất trên log này.

Sai số gia tốc bias tích phân lần thứ nhất tạo vận tốc sai số tỷ lệ với t; tích phân lần hai tạo vị trí sai số tỷ lệ với t². Bởi vậy tăng gấp đôi thời gian sẽ làm sai số vị trí do bias tăng khoảng bốn lần.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch trung bình khoảng 12.3 px theo u | Góc xoay và tịnh tiến ngang của LiDAR khai báo chưa đúng | Fit Δu = a + b/Z trên các cọc ở nhiều khoảng cách; a phản ánh xoay, b/Z phản ánh tịnh tiến | θ = −0.993°, d = 3.527 cm; RMS tái chiếu trước/sau = 12.344 / 0.083 px | Hiệu chỉnh yaw và dịch y của extrinsics LiDAR | `starter/extrinsics.py`, hàm `refine_extrinsics`; calib sinh tại `results/calib_corrected.json` |
| Khi chạy: sai lệch thời gian tương đương khoảng 0.139 m ở S1 và 0.071 m ở S2 khi τ=0 | Timestamp LiDAR nhận trễ so với lúc quét | Quét τ để cực tiểu RMS chiếu lại; xác nhận dịch chuyển giảm theo vận tốc ở S1/S2 | τ = 92.75 ms; dịch chuyển world ở τ=0: S1/S2 = 0.139 / 0.071 m; tỉ số = 1.963 | Đồng bộ bằng τ và nội suy pose tại thời điểm cảm biến | `starter/timing.py`, hàm `camera_time`, `interp_pose`, `estimate_tau` |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Từ quan sát LiDAR chiếu lên camera ta chỉ ràng buộc được phép biến đổi tương đối ᶜT_L. Nếu cả ᴮT_L và ᴮT_C cùng thay đổi mà tích hợp giữa chúng giữ nguyên thì ảnh chiếu giống nhau; do đó không thể quy riêng lỗi cho một trong hai cảm biến. Lab giữ ᴮT_C cố định theo quy ước rồi chỉ hiệu chỉnh ᴮT_L.

2. Cost S0 gần phẳng: robot đứng yên nên đổi τ không làm thay đổi vị trí LiDAR trong world. Trên lưới thử, dải RMS S0 chỉ khoảng 0.889–1.002 px. S2 chạy thẳng chậm có đáy thoải hơn S1 (biên độ RMS khoảng 0.725 px trong dải τ đã quét); S3 quay có tín hiệu thời gian rõ nhất (biên độ khoảng 272.6 px). Quay làm hướng tia và vị trí chiếu đổi nhanh theo τ. Đường S0 trong `results/cp5_time.json` và `results/fig_cp5_cost.png` là đối chứng cho trường hợp không đo được τ.

3. Chỉ có log đứng yên thì đo được sai lệch tương đối extrinsics nhờ nhiều cọc ở các độ sâu khác nhau, nhưng không đo được τ. Muốn hiệu chuẩn sau va chạm cần đoạn đứng yên có vật ở nhiều độ sâu để tìm extrinsics, cộng với đoạn chạy có tốc độ khác nhau và đặc biệt đoạn quay để nhận dạng τ; cần pose odometry phủ đủ thời gian đo.

4. Với calib ban đầu, τ ước lượng là **99.75 ms**; với calib đã sửa là **92.75 ms**. Hiệu ban đầu trừ đã sửa là **7.00 ms**. Sai extrinsics làm sai vị trí chiếu và có thể bị thuật toán tối ưu bù nhầm một phần bằng τ; sau khi hiệu chỉnh tương đối extrinsics, ước lượng thời gian thay đổi.

## 5. Bốn lỗi cài sẵn

Ghi chú: các lỗi dưới đây được nhận diện từ mã khởi tạo và thông điệp assertion trong test CP2/CP3/CP5. Bộ test được chạy sau khi sửa; không lưu lại phiên bản log lỗi trước khi sửa.

| Lỗi | Triệu chứng | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Tọa độ chuẩn hóa sai với ảnh 1280×720; tâm ảnh x/y bị lấy nhầm hàng của K | cx lấy từ K[1,2], cy từ K[0,2] | Dùng cx=K[0,2], cy=K[1,2] |
| B2 `frames.chain` | `chain(A, B)` khác A @ B, thứ tự biến đổi bị đảo | Mỗi ma trận mới được nhân bên trái kết quả tích hiện tại | Nhân `out = out @ T` để phép bên phải được áp dụng trước |
| B3 `frames.R_B_from_C` | Đổi trục optical sang body cho dấu x/y sai, ví dụ không ra (10, −1, −0.5) | Hai phần tử dấu trong ma trận quay sai quy ước trục | Dùng hàng `[0,0,1]`, `[-1,0,0]`, `[0,-1,0]` |
| B4 `timing.camera_time` | Ghép theo lúc nhận, muộn hơn thời điểm đo khoảng 30 ms | Hàm dùng `t_recv` thay vì `t_meas` | Trả về `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Vì mục 1 được ghi hồi cứu, đây là đối chiếu theo lý thuyết với kết quả chứ không phải chấm độ đúng của dự đoán trước khi viết mã. Log xác nhận lệch đứng yên được giảm từ 12.344 xuống 0.083 px sau khi hiệu chỉnh; ở τ=0, độ dịch world tại S1 gần gấp đôi S2 (0.139 m so với 0.071 m); cost S0 gần phẳng trong khi S3 nhạy với τ nhất. Sau 30 s mất GNSS, encoder có sai số nhỏ nhất (0.567 m), so với IMU (20.077 m) và giữ GNSS cuối (45.000 m).

## 7. Deskew

RMS khoảng cách tường tới đường thẳng trước/sau deskew là **0.1394 / 0.0165 m** trên 32 vòng quét ở S3 (`results/cp5_deskew.json`). Deskew sửa biến dạng do robot chuyển động trong thời gian thu một vòng quét, khi có pose nội suy đủ phủ thời điểm từng điểm. Nó không sửa lỗi extrinsics, sai nhãn/đo điểm, hoặc lỗi vị trí tĩnh toàn cục; nó cũng không thể khôi phục chuyển động ngoài khoảng odometry có sẵn.

## 8. Giới hạn

Log là mô phỏng với cọc và tường tĩnh, điểm LiDAR đã phân đoạn và odometry được coi là pose chuẩn. Robot thật có vật thể chuyển động, che khuất, phản xạ và nhiễu phụ thuộc bề mặt, rung cơ khí, sai số odometry, rolling shutter, jitter và độ trễ có thể thay đổi. Vì vậy các tham số ở đây cho thấy cách phân biệt loại sai số trong điều kiện kiểm soát; độ chính xác hiệu chuẩn và τ trên robot thật cần được kiểm tra với nhiều cảnh và chuyển động, cùng ground truth độc lập.
