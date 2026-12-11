# WeaveFlow — Hướng dẫn Đấu dây, Khởi động An toàn & Hiệu chuẩn trên Arduino UNO R4 Minima

> **CẢNH BÁO AN TOÀN QUAN TRỌNG TRƯỚC KHI CẤP NGUỒN**
> 1. **Tuyệt đối KHÔNG cấp nguồn servo từ chân `5V` của Arduino UNO R4 Minima.** Dòng khởi động của 4× SG90 có thể làm sụt áp, reset mạch hoặc hỏng cổng USB máy tính. Luôn dùng nguồn rời **`5V 3A`** đấu thẳng vào domino xanh `V+ / GND` của PCA9685.
> 2. **Lưu ý khi chuyển sang ESP32 sau này:** Trong giai đoạn test trên UNO R4 Minima (logic 5V), chân `VCC` của PCA9685 nối vào **`5V`** của UNO R4. **Khi chuyển sang ESP32 (logic 3.3V), BẮT BUỘC đổi chân `VCC` của PCA9685 sang `3.3V` của ESP32** để tránh cháy chân I²C của ESP32!
> 3. **Tay máy mica đã lắp sẵn:** Khớp Vai (`CH 1`), Khuỷu (`CH 2`) và Kẹp (`CH 3`) bị giới hạn cơ khí rất chặt bởi thanh kéo bình hành acrylic. Không bao giờ chạy code quét 0°–180° mẫu của thư viện!

---

## 1. Sơ đồ & Bảng Đấu dây

### A. Kết nối Logic & I²C (UNO R4 Minima ↔ PCA9685)
| Arduino UNO R4 Minima | PCA9685 (Hàng chân Logic bên hông) | Ghi chú |
|---|---|---|
| `5V` | `VCC` | Cấp nguồn chip logic PCA9685 ở mức 5V (khớp logic I/O 5V của UNO R4). **Nhớ đổi sang `3.3V` khi qua ESP32!** |
| `GND` | `GND` | **Mass chung (Common GND)** — bắt buộc phải nối để xung PWM và I²C ổn định |
| `A4` (hoặc chân `SDA`) | `SDA` | Đường dữ liệu I²C (địa chỉ mặc định `0x40`, không hàn jumper A0..A5) |
| `A5` (hoặc chân `SCL`) | `SCL` | Đường xung nhịp I²C |
| *(Không nối)* | `OE` | Để trống (mặc định kéo xuống GND = cho phép xuất PWM) |

### B. Kết nối Nguồn Servo (Nguồn rời `5V 3A` ↔ PCA9685)
| Nguồn rời `5V 3A` | PCA9685 (Domino vít màu xanh lá) | Ghi chú |
|---|---|---|
| `+5V` (Dương) | `V+` | Kiểm tra cực tính bằng đồng hồ đo trước khi bật nguồn! |
| `GND` (Âm) | `GND` | Nối chung nội bộ với `GND` logic trên mạch PCA9685 |

### C. Kết nối 4× Servo SG90 vào hàng chân kênh PCA9685
Kiểm tra đúng chiều cắm 3 dây trên hàng chân `CH 0..CH 3` của PCA9685:
- **Hàng `PWM` (thường màu vàng/trắng trên bo):** Dây **Cam / Vàng** (tín hiệu)
- **Hàng `V+` (giữa, thường màu đỏ):** Dây **Đỏ** (+5V)
- **Hàng `GND` (ngoài cùng, thường màu đen):** Dây **Nâu / Đen** (GND)

| Kênh PCA9685 | Khớp tay máy | Ký hiệu WeaveFlow | Chức năng |
|---|---|---|---|
| `CH 0` | Base (Đế xoay) | `DE` | Xoay đế sang trái / phải giữa 6 trạm |
| `CH 1` | Shoulder (Vai) | `VAI` | Nâng lên / hạ xuống cần chính |
| `CH 2` | Elbow (Khuỷu) | `KHUYU` | Vươn tay ra trước / thu về sau |
| `CH 3` | Gripper (Kẹp) | `KEP` | Mở / đóng ngàm bánh răng kẹp vật |

---

## 2. Checklist Cấp nguồn Lần đầu (First-Power-On Checklist)

Thực hiện **đúng thứ tự** sau để đảm bảo không gãy mica:

1. **Tắt nguồn rời `5V 3A`** (chưa cắm điện / chưa bật công tắc nguồn servo).
2. **Nạp firmware trước qua USB:**
   - Mở `firmware/WeaveFlow_ArmCalib/WeaveFlow_ArmCalib.ino` bằng **Arduino IDE**.
   - Cài thư viện **Adafruit PWM Servo Driver Library** trong *Library Manager*.
   - Chọn Board: **Arduino UNO R4 Minima**, chọn đúng cổng COM/USB, bấm **Upload**.
3. **Kiểm tra I²C trước khi bật nguồn servo:**
   - Mở **Serial Monitor** (`115200` baud, Line ending: **Newline**).
   - Bấm nút **Reset** trên UNO R4 Minima và kiểm tra dòng log khởi động:
     - Phải thấy: `[OK] PCA9685 detected at I2C 0x40.`
     - Phải thấy: `[SAFETY] Boot complete: ALL CHANNELS DETACHED (PWM=0).`
   - Nếu thấy `[WARN] PCA9685 NOT detected at 0x40!`: kiểm tra lại dây `VCC`, `GND`, `SDA (A4)`, `SCL (A5)`. Không bật nguồn 5V 3A khi I²C chưa nhận!
4. **Đặt tay máy về tư thế giữa bằng tay (lúc đang mềm):**
   - Nhẹ nhàng dùng tay đưa đế xoay về giữa, cần vai dựng hơi thẳng (góc trung tính), khuỷu gập vừa phải, kẹp hơi hé.
5. **Bật nguồn rời `5V 3A`:**
   - Đèn LED nguồn trên PCA9685 sáng.
   - **Quan sát:** Cả 4 servo **KHÔNG được giật và KHÔNG được phát tiếng rít**, tay máy vẫn mềm (vì firmware giữ `setPWM(ch, 0, 0)`). Nếu có servo giật ngay khi bật nguồn, tắt nguồn ngay và kiểm tra lại sketch đã nạp đúng chưa.

---

## 3. Cách Phân biệt Servo Bên hông: Đâu là `CH 1` (Shoulder) vs `CH 2` (Elbow)?

Trên khung MeArm acrylic đen, hai servo hai bên hông trông giống hệt nhau: một bên điều khiển **Vai (nâng/hạ cần chính)**, bên còn lại điều khiển **Khuỷu (vươn ra / thu vào cẳng tay qua thanh kéo bình hành)**.

Cách nhận diện an toàn **từng kênh một** (chỉ cấp xung 1 servo duy nhất, 3 servo còn lại để mềm hoàn toàn):

1. Đặt ngón tay sẵn trên phím `Space` (hoặc gõ sẵn `!` để E-STOP bất cứ lúc nào).
2. **Kiểm tra `CH 0` (Base):**
   - Gửi: `ARM 0 90`
   - Nhấn `1` (chọn bước `1°`), rồi gửi `a` hoặc `d` 2–3 lần.
   - Xác nhận **đế xoay** di chuyển nhẹ. Nếu không phải đế xoay, rút nguồn 5V 3A và cắm lại đúng dây vào `CH 0`.
   - Gửi: `DISARM 0`
3. **Kiểm tra `CH 1` (Shoulder — Vai):**
   - Dùng tay đỡ nhẹ đầu tay máy gần tư thế trung tính.
   - Gửi: `ARM 1 90`
   - Nhấn `w` hoặc `s` (`1°`/lần) 2–3 lần và quan sát:
     - Nếu **cần chính nâng lên / hạ xuống theo phương đứng** → Đúng là **Shoulder (`CH 1`)**!
     - Nếu **đầu kẹp vươn ra trước / thu về sau theo phương ngang** → Dây đang cắm ngược giữa `CH 1` và `CH 2`! Gửi `DISARM 1`, tắt nguồn 5V 3A, đổi chỗ hai phích cắm `CH 1` ↔ `CH 2`, rồi thử lại.
   - Gửi: `DISARM 1`
4. **Kiểm tra `CH 2` (Elbow — Khuỷu):**
   - Gửi: `ARM 2 90`
   - Nhấn `r` hoặc `f` (`1°`/lần) 2–3 lần và xác nhận cẳng tay **vươn ra / thu vào**.
   - Gửi: `DISARM 2`
5. **Kiểm tra `CH 3` (Gripper — Kẹp):**
   - Gửi: `ARM 3 90`
   - Nhấn `q` hoặc `e` (`1°`/lần) 1–2 lần và xác nhận **ngàm kẹp mở/đóng nhẹ** (dừng ngay nếu nghe tiếng rít).
   - Gửi: `DISARM 3`

---

## 4. Quy trình Hiệu chuẩn Từng bước (Dùng `arm_teleop.py`)

Khuyến nghị đóng Arduino Serial Monitor rồi chạy công cụ live keyboard trên PC:
```bash
cd tools
pip install -r requirements.txt
python arm_teleop.py
```

### Bước 1 — Kiểm tra chiều phím & cấu hình `INVERT[4]`
- Bật từng khớp (`:` → `ARM 0 90`, thử `a`/`d`, rồi `DISARM 0`; lặp lại cho `CH 1..3`).
- Ghi chú khớp nào bị ngược cảm giác điều khiển:
  - `a` = Base trái, `d` = Base phải
  - `w` = Shoulder lên, `s` = Shoulder xuống
  - `r` (hoặc `↑`) = Elbow vươn ra, `f` (hoặc `↓`) = Elbow thu vào
  - `q` = Gripper mở, `e` = Gripper đóng
- Nếu khớp nào ngược, mở `firmware/WeaveFlow_ArmCalib/config.h`, đổi `INVERT[ch]` sang `true`, nạp lại bằng Arduino IDE. *(Lưu ý: `INVERT` chỉ đảo chiều phím bấm, không làm sai lệch góc PCA9685 xuất ra cho ESP32).*

### Bước 2 — Tìm Giới hạn Mềm (`gocMin[4]`, `gocMax[4]`)
Làm **từng khớp một** ở tốc độ tinh (`1` = `1°`):
1. Bật khớp cần đo (với Vai & Khuỷu nên bật cả `CH 1` và `CH 2` để quan sát liên kết bình hành thực tế).
2. Jog dần tới biên mềm hiện tại (`[60..120]` / `[75..115]` / `[75..105]`).
3. Để mở rộng thêm từng độ một cách có kiểm soát, nhấn `:` rồi gõ:
   - `NUDGE <ch> +1` (hoặc `-1`, tối đa `±2°`/lần).
   - Vừa bấm vừa nhìn thanh kéo mica và nghe tiếng SG90.
4. Ngay khi thấy khớp gần chạm cữ hoặc nghe tiếng rè nhẹ:
   - **Lùi lại `2°–3°`** về vùng hoàn toàn êm ái.
   - Chốt biên an toàn bằng lệnh `:` → `MARK MAX <ch>` (hoặc `MARK MIN <ch>`).
5. Sau khi xong 4 khớp, nhấn `m` → `s` để lưu ngay `calibration_profile.json`!

### Bước 3 — Lưu Kẹp (`KEP_MO`, `KEP_DONG`) & Tư thế Nghỉ (`NGHI`)
1. Nhấn `g` để ARM cả 4 kênh.
2. Jog `q` / `e` tới độ mở rộng vừa đủ không chạm cữ → `:` → `SAVE KEP_MO`.
3. Đặt vật mẫu WeaveFlow vào giữa ngàm, jog `e` từ từ cho tới khi giữ chắc mà servo **không bị rít quá tải** → `:` → `SAVE KEP_DONG`.
4. Jog tay máy về tư thế nghỉ gọn gàng, an toàn ở trung tâm không gian làm việc → `:` → `SAVE NGHI`.
5. Nhấn `m` → `s` để lưu `calibration_profile.json`.

### Bước 4 — Hiệu chuẩn 6 Trạm (`0..5`)
Lần lượt với từng trạm:
- `0`: INBOUND (`Vào`)
- `1`: PAINT (`Sơn`)
- `2`: DOOR & GLASS (`Cửa & Kính`)
- `3`: WHEELS (`Bánh xe`)
- `4`: BUFFER (`Ô chờ`)
- `5`: OUTBOUND (`Xuất hàng`)

Với mỗi trạm `i`:
1. Jog `a/d`, `w/s`, `r/f` (hoặc `↑/↓`) đưa đầu kẹp vào đúng tâm **phía trên cao** của trạm `i` (cao hơn vật cần gắp ít nhất 2–3 cm).
2. Nhấn `:` → `SAVE TREN <i>`.
3. Giữ nguyên góc đế `Base` (chỉ jog `w/s` và `r/f`) hạ đầu kẹp thẳng xuống vị trí gắp/đặt vật tại trạm `i`.
4. Nhấn `:` → `SAVE DUOI <i>`. *(Nếu thấy cảnh báo `[WARN] Base angle lech >3 deg`, căn lại Base rồi lưu lại cả `TREN` và `DUOI` cho thẳng trục).*
5. Thử kiểm tra lại bằng `:` → `GOTO TREN <i>` và `GOTO DUOI <i>`.
6. Sau mỗi 1–2 trạm, nhấn `m` → `s` để lưu bản sao lưu `calibration_profile.json` trên PC!

> **Mẹo khi lỡ rút USB hoặc reset UNO R4:** Chỉ cần mở lại `arm_teleop.py`, nhấn `m` → `l` (hoặc chạy `python arm_teleop.py --sync-on-connect`) để đẩy toàn bộ `calibration_profile.json` trở lại RAM của UNO R4 ngay lập tức!

### Bước 5 — Chạy thử Chu trình 8.0 Giây (`TEST`) & Xuất File ESP32
1. Đặt ngón tay sẵn trên phím **`Space`** (E-STOP tức thời bất cứ lúc nào).
2. Nhấn `g` để chắc chắn cả 4 kênh đang ARMED.
3. Chạy thử: `:` → `TEST 0 1` (chuyển từ trạm `0: INBOUND` sang `1: PAINT` qua đúng 12 pha `8000 ms`).
4. Quan sát độ mượt của smoothstep `20 ms`, kiểm tra xem tay máy có va chạm đồ gá hoặc bị sụt áp nguồn không. Thử thêm các cặp xa nhất như `TEST 0 5`.
5. Khi mọi thứ mượt mà, nhấn `m` → `e` để xuất file **`weaveflow_angles.h`** (hoặc nhấn `p` để xem và copy-paste trực tiếp khối C++ sang firmware WeaveFlow ESP32).

---

## 5. Xử lý Sự cố Nhanh (Troubleshooting)
| Triệu chứng | Nguyên nhân khả dĩ | Cách khắc phục |
|---|---|---|
| `[WARN] PCA9685 NOT detected at 0x40` | Lỏng dây I²C hoặc thiếu nguồn `VCC` | Kiểm tra `VCC→5V`, `GND→GND`, `A4→SDA`, `A5→SCL` |
| Servo rung/giật hoặc UNO R4 tự reset khi chạy | Thiếu dòng nguồn hoặc thiếu Mass chung | Kiểm tra nguồn rời đúng `5V 3A`, nối chung `GND` giữa UNO R4 và PCA9685 |
| Servo rít liên tục ở tư thế đứng yên | Đang ép vượt giới hạn cơ khí hoặc `KEP_DONG` quá chặt | Nhấn `Space` ngay, giảm biên giới hạn hoặc nới `KEP_DONG` ra `2°–3°` |
| Gõ lệnh trong Serial Monitor không phản hồi | Line ending đang để `No line ending` | Chuyển Serial Monitor sang **`Newline`** (hoặc `Both NL & CR`) ở `115200` baud |
| `TEST` báo `[ERR] ... chua duoc luu` | Chưa lưu đủ `NGHI`, `KEP_MO`, `KEP_DONG`, hoặc `TREN`/`DUOI` 2 trạm | Lưu đủ bằng `SAVE ...` hoặc nạp lại từ JSON (`m` → `l`) |
