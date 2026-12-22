# Phiếu thực hành: hiệu chỉnh bản sao số của robot AGV

Thời lượng khoảng 2 giờ. Mục đích: đo trên robot thật những giá trị mà bản sao số đang phải giả định (bề rộng băng keo cảm biến nhìn thấy, khoảng cách cảm biến IR, góc nón siêu âm, độ trễ và tốc độ động cơ, bề rộng vệt bánh hiệu dụng, mức nhiễu).

Mỗi phép đo có hai loại lượt: **fit** (dùng để tính giá trị) và **check** (chỉ dùng để kiểm tra lại, không dùng để tính). Đừng đổi lượt check thành lượt fit.

> Lưu ý: chương trình này mới chỉ được thử trên robot giả lập, chưa chạy trên phần cứng. Bước chạy thử bánh xe (bước 2) là bắt buộc.

## 0. Chuẩn bị trước buổi

**Mang theo**

- ☐ Robot, cáp USB, laptop có Thonny và Python (`pip install numpy scipy`)
- ☐ 2 pin 18650 đã **sạc đầy**; đồng hồ vạn năng nếu có
- ☐ Băng keo đen 4,5 cm, khoảng 4 m
- ☐ Băng keo giấy sáng màu hoặc bút chì để kẻ đường dẫn (**không dùng băng đen**)
- ☐ Thước 30 cm, thước dây
- ☐ Một hộp khoảng 8 × 8 cm, cao hơn cảm biến siêu âm
- ☐ Một quyển sách dày để làm cữ chặn phía sau robot
- ☐ Sàn phẳng, sáng màu, không bóng, trống ít nhất 2 m × 1 m
- ☐ Lưới 3 × 3 (các nút cách nhau 30 cm) nếu muốn làm phần chạy vòng

**Nạp chương trình** (cắm USB, pin **tắt**)

1. Trong Thonny, tải `main.py` đang có trên ESP32 về máy tính và đổi tên thành `main_robot_goc.py`. Đây là bản sao lưu.
2. Chép lên ESP32: `grid_nav.py` (ở thư mục gốc dự án), `simulation/node_layer.py`, `simulation/robot_main.py` (bản mới nhất), và `cal.py`, `main.py` trong `simulation/calibration/board/`.
3. Nếu trên bo đã có `cal_log.csv` từ lần trước, tải về rồi xoá cả `cal_log.csv` và `cal_next.txt`.
4. Nếu bạn đã chỉnh tay `L_SCALE`, `R_SCALE`, `NODE_CREEP_CM`... trong `robot_main.py`, ghi lại. Báo cáo sẽ cảnh báo nếu chúng khác với bản sao số (`agv_config.py`).

## Quy tắc an toàn

1. **Tắt pin trước khi cắm USB; rút USB trước khi bật pin.** Rút giắc DC chưa chắc đã ngắt nguồn động cơ: hãy tắt công tắc hộp pin, hoặc tháo một cell.
2. Khi bật pin hoặc reset, **cầm robot để bánh không chạm đất** (động cơ có thể giật lúc khởi động).
3. Lần chạy động cơ đầu tiên phải **kê robot để bánh hổng**.
4. Không bao giờ chạy robot trên bàn. Phía trước robot trống ít nhất 1,5 m.
5. **Bấm BOOT khi robot đang chạy = dừng.** Công tắc pin là cách dừng dự phòng.
6. Không giữ BOOT trong lúc bật nguồn hay reset (bo sẽ vào chế độ nạp).
7. Pin 18650: không để kim loại chạm hai cực, không dùng cell rách vỏ, không sạc trong lúc làm. Pin hoặc dây nóng lên: tắt ngay.

## Lịch

| Phút | Việc | Cần |
|---|---|---|
| 0–15 | Dán sàn, đo vị trí vạch (bước 1) | pin tắt |
| 15–20 | Chạy thử bánh hổng (bước 2) | pin |
| 20–35 | Quét cảm biến IR (bước 3) | USB |
| 35–55 | Siêu âm (bước 4) | USB |
| 55–80 | Chạy qua vạch, 21 lượt (bước 5) | pin |
| 80–92 | Quay tại chỗ, 14 lượt (bước 6) | pin |
| 92–110 | Chạy theo thời gian, 13 lượt (bước 7) | pin |
| 110–120 | Chạy vòng, chép file, chạy script (bước 8, 9) | |

Nếu chậm giờ, bỏ theo thứ tự: chạy vòng (bước 8), rồi phần noise của tập check. Không bỏ cả tập check.

Điện áp pin (nếu có đồng hồ): đầu buổi …… V, trước bước 5 …… V, sau bước 7 …… V. Ba bước 5, 6, 7 nên làm liền một mạch.

## 1. Dán sàn

```
 [sách]|robot|      ▌      ▌      ▌      ▌      ▌
             ·------▌------▌------▌------▌------▌----  đường dẫn (bút chì)
             0      1      11     21     31     41 cm (mép gần của vạch)
```

1. Kẻ đường dẫn thẳng dài ít nhất 1,2 m.
2. Đặt sách vuông góc với đường dẫn. Áp đuôi robot vào sách, **điểm giữa trục bánh nằm trên đường dẫn**.
3. Đánh dấu điểm trên sàn ngay dưới **cảm biến IR giữa**. Đây là điểm 0.
4. Đánh dấu điểm chạm sàn của **cả hai bánh** (dùng cho bước 7).
5. Dán 5 vạch băng đen 4,5 cm, mỗi vạch dài ít nhất 25 cm, vuông góc với đường dẫn, mép gần cách điểm 0 khoảng 1, 11, 21, 31, 41 cm. Lúc xuất phát cảm biến giữa phải **nằm ngoài băng**.
6. Đo mép gần và mép xa của từng vạch tính từ điểm 0 (ghi đúng số đo được, không ghi số dự định):

| Vạch | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| Mép gần (cm) | | | | | |
| Mép xa (cm) | | | | | |

Đo thêm: bề rộng băng ở ba chỗ …… / …… / …… cm; bề rộng mặt hộp …… cm.

## 2. Chạy thử bánh hổng (bắt buộc)

1. Kê robot lên hộp, bánh quay tự do. Cắm USB (pin tắt). Trong Thonny bấm Stop, rồi gõ `import cal`, Enter, sau đó gõ `cal.arm('wheels')`.
2. Rút USB. Bật pin. Đợi 3 giây.
3. **Thử dừng khẩn trước:** bấm ngắn BOOT, khi bánh vừa bắt đầu quay (sau 2 giây) thì bấm BOOT lần nữa. Bánh phải dừng ngay. Lượt bị dừng không được tính.
4. Sau đó bấm ngắn BOOT cho từng động tác. Sau 2 giây bánh quay 1 giây:

| Lần | Phải thấy | Đúng? |
|---|---|---|
| 1 | chỉ bánh trái quay tiến | |
| 2 | chỉ bánh phải quay tiến | |
| 3 | cả hai quay tiến | |
| 4 | quay trái: bánh trái lùi, bánh phải tiến | |
| 5 | quay phải: bánh trái tiến, bánh phải lùi | |

Nếu có động tác sai chiều, BOOT không dừng được, hoặc bấm BOOT không có gì xảy ra: **dừng buổi đo ở đây** và kiểm tra lại.

## 3. Quét cảm biến IR (robot đứng yên, USB, pin tắt)

Tắt pin, cắm USB, bấm Stop trong Thonny, gõ `import cal`. (Bước 3 và 4 đều làm như vậy.)

Đặt một đoạn băng đen thẳng. Đặt thước 30 cm **vuông góc với băng**, ngay sau đuôi robot, vạch 0 ở phía bên trái robot. Robot song song với băng, đuôi áp vào thước. Số đọc là vị trí **mép trái khung robot** trên thước.

1. Bắt đầu với cảm biến giữa cách tâm băng khoảng 6 cm về bên trái.
2. Gõ `cal.ir('fit')`. Mỗi vị trí: nhập số đọc rồi Enter; chờ máy in 5 chữ số (1 = thấy băng); dịch sang phải **0,25 cm**.
3. Dừng khi cảm biến giữa đã qua tâm băng khoảng 6 cm về bên phải (khoảng 48 vị trí). Gõ `q`.
4. Chuyển sang **chỗ khác** trên băng, gõ `cal.ir('check')`, làm lại với bước **0,5 cm** (khoảng 24 vị trí).

Nếu mọi vị trí đều in `00000`: cảm biến có thể không được cấp nguồn khi chỉ cắm USB. Ghi lại và chuyển sang bước sau.

## 4. Siêu âm (robot đứng yên, USB, pin tắt)

Kẻ một đường tâm thẳng ra từ cảm biến siêu âm. Kẻ các vạch ngang cách **mặt cảm biến** 20, 30, 40 cm. Không có vật gì khác trong 1,5 m phía trước.

1. Đặt hộp ngay giữa, mặt trước ở vạch 20 cm. Gõ `cal.noise('fit', 'box', 20)`. Giá trị giữa phải gần 20 cm. Nếu không có tiếng vọng nào, cảm biến có thể không được cấp nguồn qua USB: ghi lại, bỏ bước này, đừng tự ý cắm cả pin và USB.
2. Bỏ hộp ra. Gõ `cal.noise('fit', 'empty')`.
3. Gõ `cal.cone('fit', 20)`. Đẩy hộp sang ngang dọc vạch 20 cm, mặt trước luôn hướng thẳng. Nhập độ lệch của **tâm hộp**: dương = bên phải robot, âm = bên trái. Đi 0, 2, 4, 6... đến khi 3 vị trí liên tiếp đều "0 of 20", rồi làm bên trái -2, -4... tương tự. Gõ `q`.
4. Làm lại với `cal.cone('fit', 40)`.
5. Tập check: `cal.cone('check', 30)`, rồi đặt hộp giữa ở 30 cm và gõ `cal.noise('check', 'box', 30)`; xoay robot sang hướng trống khác, gõ `cal.noise('check', 'empty')`.

## Cách chạy các lượt có động cơ (bước 5–8)

1. Pin tắt, cắm USB, bấm Stop trong Thonny, gõ `import cal` rồi `cal.arm('...')`.
2. Rút USB. Cầm robot, bật pin, đợi 3 giây, đặt vào vị trí xuất phát.
3. **Bấm ngắn BOOT**, bỏ tay ra. Robot chạy sau 2 giây (nếu bấm làm xê dịch, chỉnh lại trong 2 giây đó).
4. Robot tự dừng. Đánh dấu vào bảng, đặt lại, bấm cho lượt tiếp.

- Lượt vừa rồi hỏng (lệch khỏi vạch, bị vướng...): đặt robot lại rồi **giữ BOOT 2 giây**. Lượt cũ bị bỏ và **robot chạy lại ngay sau khi thả**.
- Muốn dừng khi đang chạy: bấm BOOT. Lượt đó không được tính; đặt lại và bấm ngắn.
- Mất đếm: cắm USB (tắt pin trước), gõ `cal.status()`.
- Đừng `cal.arm` lại giữa chừng: chuỗi sẽ quay về lượt 1.

## 5. Chạy qua vạch: `cal.arm('ladder')`

Mỗi lượt: đuôi áp vào sách, trục bánh trên đường dẫn. PWM khác nhau giữa các lượt.

| L1 (70) | L2 (90) | L3 (105, check) | L4 (120) | L5 (150) | L6 (135, check) | L7 (190) |
|---|---|---|---|---|---|---|
| ☐ | ☐ | ☐ | ☐ | ☐ | ☐ | ☐ |
| **L8 (170, check)** | **L9 (70)** | **L10 (90)** | **L11 (105, check)** | **L12 (120)** | **L13 (150)** | **L14 (135, check)** |
| ☐ | ☐ | ☐ | ☐ | ☐ | ☐ | ☐ |
| **L15 (190)** | **L16 (170, check)** | **L17 (70)** | **L18 (90)** | **L19 (120)** | **L20 (150)** | **L21 (190)** |
| ☐ | ☐ | ☐ | ☐ | ☐ | ☐ | ☐ |

Ở PWM 70 robot có thể không nhúc nhích. Đó cũng là kết quả đo: cứ giữ lượt đó.

## 6. Quay tại chỗ: `cal.arm('spin')`

Dùng một ngã tư băng đen (mỗi nhánh dài ít nhất 20 cm). Mỗi lượt: **trục bánh đúng tâm ngã tư**, cảm biến giữa nằm trên nhánh phía trước, **luôn quay mặt về cùng một nhánh**. Robot quay 2 vòng rồi dừng.

| S1 trái 90 | S2 phải 90 | S3 trái 120 | S4 phải 120 | S5 trái 105 | S6 phải 105 | S7 trái 150 |
|---|---|---|---|---|---|---|
| ☐ | ☐ | ☐ | ☐ | ☐ | ☐ | ☐ |
| **S8 phải 150** | **S9 trái 120** | **S10 phải 120** | **S11 trái 135** | **S12 phải 135** | **S13 trái 120** | **S14 phải 120** |
| ☐ | ☐ | ☐ | ☐ | ☐ | ☐ | ☐ |

## 7. Chạy theo thời gian: `cal.arm('timed')`

Dời các vạch băng ra (hoặc dùng làn khác trống, có đường dẫn). Xuất phát y như bước 5: đuôi áp sách, hai bánh đúng hai dấu đã đánh.

Sau mỗi lượt, đánh dấu điểm chạm sàn của hai bánh, lấy **trung điểm**. So với trung điểm lúc xuất phát, đo:

- `distance`: khoảng cách thẳng giữa hai trung điểm;
- `right`: lệch sang phải đường dẫn (lệch trái ghi số âm).

| Lượt | PWM, thời gian | distance (cm) | right (cm) |
|---|---|---|---|
| T1 | 110, 3 s | | |
| T2 | 110, 3 s | | |
| T3 | 110, 3 s | | |
| T4 | 110, 3 s | | |
| T5 | 110, 3 s | | |
| T6 | 130, 2,5 s (check) | | |
| T7 | 130, 2,5 s (check) | | |
| T8 | 130, 2,5 s (check) | | |
| T9 | 90, 3 s (check) | | |
| T10 | 90, 3 s (check) | | |
| T11 | 110, 0,4 s (check) | | |
| T12 | 110, 0,4 s (check) | | |
| T13 | 110, 0,4 s (check) | | |

## 8. Chạy vòng ngoài lưới: `cal.arm('square')` (tuỳ chọn, check)

Trục bánh đúng nút góc của lưới 3 × 3, quay mặt dọc theo cạnh sao cho các ô nằm bên **phải** robot. Robot đi F F R bốn lần. Chạy 2 lượt: Q1 ☐ Q2 ☐

Nếu robot dừng giữa vòng và `cal_log.csv` ghi `ERROR AttributeError`: đó là lỗi sẵn có trong `node_layer.py` (lớp `NodeFault` không tạo được trên MicroPython) khi robot lạc. Lượt đó không được dùng.

## 9. Lấy dữ liệu và kiểm tra ngay tại chỗ

1. Tắt pin, cắm USB. Trong Thonny: View > Files, chuột phải `cal_log.csv` > Download vào `simulation/calibration/data/<ngày>/`.
2. Chép `measurements_template.json` vào cùng thư mục, đổi tên `measurements.json`, điền các số đã ghi ở trên.
3. Chạy:
   ```
   python simulation/calibration/fit_calibration.py simulation/calibration/data/<ngày>
   ```
4. Mở `calibration_report.md`. Xem mục **Runs to look at** và bảng **Check runs**. Nếu một lượt bị loại, bạn còn ở phòng thì đo lại được.
5. Chụp ảnh cách bố trí sàn.
6. **Trả robot về như cũ:** xoá `main.py` hiệu chỉnh và chép `main_robot_goc.py` lên lại với tên `main.py`.

Mang về: `cal_log.csv`, `measurements.json`, ảnh.
