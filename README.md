# WeaveFlow — Bộ Hiệu chuẩn & Điều khiển Tay máy 4-DOF (Arduino UNO R4 Minima)

Bộ công cụ hiệu chuẩn góc, khám phá giới hạn cơ khí an toàn và chạy thử quỹ đạo smoothstep 12 pha (`8000 ms`) cho tay máy acrylic **4-DOF MeArm (4× SG90 + PCA9685)** trên **Arduino UNO R4 Minima**, xuất cấu hình góc 1-to-1 sẵn sàng copy-paste sang firmware **WeaveFlow ESP32**.

---

## Cấu trúc Dự án

```text
WeaveFlow/
├── README.md                                  # Hướng dẫn nhanh (tài liệu này)
├── docs/
│   ├── SPEC.md                                # Đặc tả kiến trúc, giao thức Serial, an toàn & 12 pha
│   └── WIRING_UNOR4_TEST.md                   # Sơ đồ đấu dây, checklist cấp nguồn & quy trình hiệu chuẩn
├── firmware/
│   └── WeaveFlow_ArmCalib/
│       ├── WeaveFlow_ArmCalib.ino             # Sketch chính (Arduino IDE), parser không xung đột
│       ├── config.h                           # Thông số PCA9685 (0x40, 50Hz, 27MHz, 500-2400us), INVERT, PHA_MS
│       ├── servo_driver.h                     # Driver PCA9685: boot-detached, ARM từng kênh, smoothstep + E-STOP
│       └── calib_store.h                      # Lưu RAM gocMin/gocMax, KEP, NGHI, 6 trạm & xuất C++ ESP32
└── tools/
    ├── arm_teleop.py                          # Điều khiển bàn phím trực tiếp (Windows/macOS/Linux), HUD, JSON & .h
    └── requirements.txt                       # Chỉ cần pyserial
```

---

## Bắt đầu Nhanh (Quick-Start)

### 1. Đấu dây An toàn
Xem đầy đủ bảng đấu dây và checklist cấp nguồn lần đầu tại [docs/WIRING_UNOR4_TEST.md](./docs/WIRING_UNOR4_TEST.md):
- **UNO R4 Minima ↔ PCA9685:** `5V → VCC` *(lưu ý: đổi lại `3.3V` khi chuyển sang ESP32)*, `GND → GND`, `A4/SDA → SDA`, `A5/SCL → SCL`.
- **Nguồn rời `5V 3A` ↔ PCA9685:** Đấu thẳng vào domino xanh `V+ / GND` (tuyệt đối không cấp nguồn servo từ chân `5V` UNO R4).
- **4× SG90:** `CH 0` = Base (`DE`), `CH 1` = Shoulder (`VAI`), `CH 2` = Elbow (`KHUYU`), `CH 3` = Gripper (`KEP`).

### 2. Nạp Firmware bằng Arduino IDE
1. Mở **Arduino IDE**, vào **Library Manager** (`Ctrl+Shift+I`) và cài:
   - **`Adafruit PWM Servo Driver Library`** (by Adafruit) — thư viện `Wire.h` có sẵn trong core Arduino.
2. Mở file `firmware/WeaveFlow_ArmCalib/WeaveFlow_ArmCalib.ino`.
3. Chọn Board: **Arduino UNO R4 Minima** và đúng cổng Serial.
4. Bấm **Upload**.
5. Khi khởi động xong, **cả 4 kênh PCA9685 đều ở trạng thái ngắt xung (`setPWM(ch, 0, 0)`)** nên tay máy hoàn toàn mềm và an toàn.

### 3. Điều khiển bằng `tools/arm_teleop.py` (Khuyên dùng)
> Nhớ đóng **Arduino Serial Monitor** trước khi chạy Python để tránh chiếm cổng COM.

```bash
cd tools
pip install -r requirements.txt
python arm_teleop.py
```

Tùy chọn dòng lệnh hữu ích:
```bash
python arm_teleop.py --port COM5                  # Chỉ định cổng cụ thể (Windows)
python arm_teleop.py --port /dev/ttyACM0          # Linux / macOS (/dev/cu.usbmodem...)
python arm_teleop.py --sync-on-connect            # Tự nạp calibration_profile.json lên UNO R4 khi kết nối
```

### 4. Hoặc dùng trực tiếp Arduino Serial Monitor
- Chọn baudrate **`115200`** và Line ending: **`Newline`** (hoặc `Both NL & CR`).
- Gõ `HELP` để xem danh sách lệnh, `ARM 0 90` (hoặc `g`) để bật servo, và gửi `!` hoặc `Space` (đầu dòng) / `x` để **E-STOP tức thời**.

---

## Tóm tắt Phím tắt (`arm_teleop.py`)

| Nhóm | Phím / Lệnh | Chức năng |
|---|---|---|
| **Jog (khi ARMED)** | `a` / `d` | Base (`CH 0`) Trái / Phải |
| | `w` / `s` | Shoulder (`CH 1`) Lên / Xuống |
| | `r` / `f` (hoặc `↑` / `↓`) | Elbow (`CH 2`) Vươn ra / Thu vào |
| | `q` / `e` | Gripper (`CH 3`) Mở / Đóng |
| **Tốc độ bước** | `1` / `2` / `3` | `1°` (tinh) / `3°` (vừa) / `5°` (thô) |
| **An toàn** | **`Space`** hoặc **`x`** | **E-STOP / LIMP TỨC THỜI** (cắt PWM CH 0..3 ngay cả giữa `GOTO`/`TEST`) |
| | `g` | ARM cả 4 kênh (bật lần lượt mềm) |
| | `h` | Chạy mượt về tư thế `NGHI` |
| **Hiệu chuẩn & Xuất** | `:` hoặc `m` | Mở prompt lệnh (`ARM <ch>`, `NUDGE`, `MARK`, `LIMIT`, `SET`, `SAVE`, `GOTO`, `TEST`) & menu lưu JSON / xuất `weaveflow_angles.h` |
| | `p` | Xem & copy nhanh khối C++ cấu hình WeaveFlow ESP32 |

---

## Tài liệu Liên quan
- [docs/SPEC.md](./docs/SPEC.md) — Đặc tả kỹ thuật chi tiết, giao thức `@STATE`/`@PROFILE`, máy trạng thái an toàn và bảng 12 pha `8000 ms`.
- [docs/WIRING_UNOR4_TEST.md](./docs/WIRING_UNOR4_TEST.md) — Hướng dẫn đấu dây, phân biệt `CH 1` vs `CH 2`, và từng bước hiệu chuẩn 6 trạm.
