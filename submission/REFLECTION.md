# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| OpenAI Codex | Đọc quy định Lab, triển khai các hàm CP1–CP5, chạy kiểm tra, sinh log theo MSHV và soạn báo cáo từ `results/` | Không ghi nhận gợi ý thuật toán sai trong bản cuối. Lần chạy ban đầu gặp lỗi encoding Windows và bản sao OneDrive dạng placeholder; phát hiện qua lỗi đầu ra/ghi tệp, chuyển sang workspace cục bộ và bật UTF-8. |

AI đã hỗ trợ viết mã. Người nộp cần tự đọc và giải thích từng hàm trong `starter/` khi vấn đáp. Mục dự đoán trong báo cáo được ghi hồi cứu sau khi mã đã được thực hiện; không được xem là dự đoán tiền nghiệm.

## Việc tốn nhiều thời gian nhất

Phần CP5 tốn nhiều thời gian nhất vì phải đưa từng điểm LiDAR qua các hệ {L} → {B} → {W} → {B} → {C}, nội suy pose tại hai timestamp rồi quét τ trên các đoạn chuyển động khác nhau. Tôi kiểm tra bằng các test CP5 và xem RMS theo từng đoạn trong `results/cp5_time.json`.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra đồng bộ timestamp và độ ổn định của extrinsics qua nhiều lần chạy, dùng chuyển động quay và chạy thẳng có ground truth độc lập. Sau va chạm, không nên chỉ dựa vào một log đứng yên để kết luận về τ.
