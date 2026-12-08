# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

**Trần Hải Long** · MSSV **2A202603891** · 08/12/2026

Số đo lấy từ [results.json](../../src/robot/results.json) và các tệp kết quả được dẫn trong từng mục. Thí nghiệm dùng cảnh mô phỏng có seed cố định và 8 cặp ảnh RGB-D TUM đi kèm.

## 1. Depth và median scaling

| Predictor `noisy`, seed 0 | AbsRel | RMSE (m) | δ1 | Scale |
|---|---:|---:|---:|---:|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Tỷ số giữa trung vị depth tham chiếu và trung vị depth dự đoán sửa lệch tỉ lệ toàn ảnh. Ở đây nó bù cho hệ số mô phỏng 0.8 và giảm AbsRel từ 0.2000 xuống 0.0419. Khi vận hành, robot không có depth tham chiếu dày của mỗi ảnh để tính hệ số đó. Hàng `none` đo sai số depth trước khi dùng thông tin tham chiếu để căn.

Sau căn bình phương tối thiểu (`xyz_after_lsq`), sai số Euclid 3D của predictor `noisy` có trung vị **0.1503 m** và p95 **0.6909 m** trên 69.870 pixel hợp lệ. Khoảng 95% điểm nằm trong bán kính sai số 0.6909 m. Các điểm ở đuôi phân bố có thể sai nhiều hơn.

## 2. Mô hình tương đối và điểm thưa

| Predictor `relative`, seed 0 | AbsRel | δ1 |
|---|---:|---:|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

Đầu ra mô phỏng có dạng `a/Z + b` cộng nhiễu. Khớp scale và shift trên `1/Z` đưa tín hiệu về inverse depth trước khi lấy nghịch đảo ra mét. Độ dời `b` trong mẫu số làm sai số sau nghịch đảo thay đổi theo khoảng cách, nên nhân một hệ số median trên depth chỉ bù được một phần. Mô hình metric đã trả depth theo mét. Chấm trực tiếp ở hàng `none`, rồi báo thêm median scaling nếu cần tách sai lệch thang đo khỏi sai số còn lại. Muốn hiệu chỉnh khi vận hành thì cần mốc khoảng cách độc lập.

**2b.** Căn chỉnh predictor `relative` bằng các điểm tham chiếu mô phỏng, trung bình seed 0–4.

| Điểm dùng để căn | % pixel ảnh | AbsRel | XYZ p95 (m) |
|---|---:|---:|---:|
| gt_dense | 90.9766 | 0.0397 | 0.6929 |
| Mỗi 6 hàng | 7.5391 | 0.0397 | 0.6933 |
| Mỗi 12 hàng | 3.7630 | 0.0398 | 0.6946 |
| Mỗi 24 hàng | 1.8750 | 0.0399 | 0.6944 |

Mật độ thấp nhất đã thử, 1.8750%, đủ cho cảnh mô phỏng này. So với GT dày, AbsRel tăng 0.000129 và XYZ p95 tăng 0.001556 m. Đây là mức thấp nhất trong [lưới đã đo](../../src/robot/results/sparse_sweep.csv). LiDAR thật có thể dồn điểm vào vài bề mặt hoặc thiếu mốc ở vật xa. Lệch thời gian và ngoại chuẩn cũng có thể gán điểm LiDAR vào nhầm mặt, đặc biệt ở biên che khuất. Khi đó số lượng điểm còn ít ý nghĩa nếu chúng không phủ đủ dải khoảng cách.

## 3. Ngưỡng mặt đường

Trung bình seed 0–4 từ [lưới quét](../../src/robot/results/sweep.csv). Các tỉ lệ tính trên nhóm điểm tương ứng. `object_points_lost` tính trên toàn bộ điểm phi mặt đường trong mã chấm.

| Threshold (m) | Ground recall | Object points lost | Low obstacle points lost |
|---|---:|---:|---:|
| 0.10 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.20 | 0.9957 | 0.0759 | 0.5866 |
| 0.30 | 0.9999 | 0.1291 | 0.9798 |

Mở rộng khoảng chấp nhận quanh mặt phẳng giúp RANSAC thu hồi thêm điểm mặt đường, nhưng cũng xóa thêm điểm trên vật. Từ 0.10 m lên 0.30 m, ground recall tăng khoảng 3.3 điểm phần trăm trong khi mất điểm vật thấp tăng khoảng 75.1 điểm. Trong lưới này, 0.10 m là lựa chọn để thử tiếp cho robot cần giữ vật thấp. Ngay trên tập tuning, nó đã xóa 22.86% điểm vật thấp, nên cần đánh giá khả năng phát hiện từng vật trước khi dùng cho tránh va chạm.

## 4. DBSCAN và box

Ở cấu hình mặc định trên seed 5–9, pipeline sinh **38.2 box/khung**, còn bộ nhãn có **9.2 box/khung**. Có 154 FP và 37 TP ở BEV IoU tối thiểu 0.30. Cột, tường, vật thấp và các mảng mặt đường sót có thể sinh cụm. Bộ nhãn box chỉ chấm xe và người. Một box thẳng trục bọc các điểm thấy được của xe xoay cũng có thể không đạt IoU tối thiểu với box nhãn.

Hai vật có thể bị gộp nếu các điểm lõi nối qua một chuỗi hàng xóm trong `eps`. Một vật dễ tách thành nhiều cụm hoặc thành nhiễu khi bị che khuất hoặc khi khoảng cách giữa các điểm vượt `eps`. Khoảng cách giữa các tia trên bề mặt thường tăng theo tầm xa. Có thể dùng `eps` nhỏ ở gần và tăng có giới hạn theo khoảng cách để giảm tách cụm ở xa, rồi kiểm tra tỉ lệ gộp nhầm theo từng dải tầm xa.

## 5. Stereo và ảnh thật

Chọn trên seed 0–4 bằng XYZ p95 thấp nhất trong các cấu hình có độ phủ ít nhất 0.8. Với 32 disparity và cửa sổ 7, p95 tuning là 0.6850 m. Dùng đúng cấu hình đó để đánh giá seed 5–9.

| Cảnh giữ lại | numDisparities | blockSize | Độ phủ | AbsRel | XYZ p95 (m) |
|---|---:|---:|---:|---:|---:|
| Có kết cấu | 32 | 7 | 0.8936 | 0.0428 | 0.6714 |
| Không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

Trên vùng màu phẳng, nhiều vị trí trên cùng hàng có chi phí so khớp gần nhau. SGBM bỏ một số pixel thiếu bằng chứng và vẫn có thể chọn nhầm disparity ở các pixel khác. Với `Z = fB/d`, sai lệch disparity nhỏ có thể làm sai lệch depth lớn khi `d` nhỏ. [Lưới stereo](../../src/robot/results/stereo_sweep.csv)

| TUM, RMSE / XYZ p95 (m) | 1% | 5% | 10% |
|---|---:|---:|---:|
| nearest | 0.1455 / 0.1416 | 0.0914 / 0.0536 | 0.0715 / 0.0329 |
| linear | 0.1268 / 0.2621 | 0.0811 / 0.1178 | 0.0639 / 0.0718 |

Các số là trung bình trên 8 khung và chỉ chấm pixel hợp lệ chưa dùng làm điểm đầu vào. Nội suy tuyến tính làm mượt sai số trên bề mặt liên tục, nhưng có thể tạo depth trung gian ở biên tiền cảnh và hậu cảnh. Nearest giữ giá trị của một mốc thật và cũng có thể lấy mốc ở nhầm phía biên. RMSE đo sai số dọc trục quang học và nhạy với vài sai số rất lớn. XYZ p95 đo đuôi sai số khoảng cách 3D. Với bài toán giữ khoảng hở, ưu tiên p95 và kiểm tra riêng các điểm ở biên vật. Trong mẫu TUM ở 10%, nearest có p95 0.0329 m so với 0.0718 m của linear dù RMSE cao hơn. [Kết quả TUM](../../src/robot/results/tum.csv)

## 6. Đề xuất và rủi ro

| Thiết lập | Threshold (m) | Eps (m) | P | R | F1 | Low lost |
|---|---:|---:|---:|---:|---:|---:|
| Mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| Ưu tiên giữ vật thấp, seed 5–9 | 0.10 | 0.4 | 0.1648 | 0.6304 | 0.2613 | 0.2734 |

Trên seed 0–4, chọn ngưỡng có mức mất điểm vật thấp nhỏ nhất (0.2286 tại 0.10 m). Ở ngưỡng đó, `eps = 0.4 m` có F1 tuning cao nhất (0.2308). Sau khi chốt cấu hình, chấm seed 5–9 bằng [ground_choice.json](../../src/robot/results/ground_choice.json). Mức mất điểm vật thấp giảm từ 45.47% xuống 27.34% so với mặc định, đổi lại recall box giảm từ 0.8043 xuống 0.6304. Nếu tối đa hóa F1 trên tuning, cặp 0.30 / 0.8 đạt F1 0.6116 trên seed 5–9 nhưng loại 92.37% điểm vật thấp.

Khi đưa sang cảm biến thật, đường gồ ghề hoặc dốc thay đổi có thể lệch khỏi một mặt phẳng chung. Ngưỡng hẹp khi đó giữ lại nhiều điểm mặt đường hơn mức thấy trong mô phỏng, có thể sinh cụm giả hoặc nối hai vật. Trước khi chọn ngưỡng cho vận hành, cần đo trên các đoạn đường thật có nhãn vật thấp và báo recall theo từng vật, dải khoảng cách và loại mặt đường.

## Dùng AI

Codex chỉ được ghi công cho việc viết mã.
