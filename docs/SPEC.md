# WeaveFlow — Đặc tả Kỹ thuật Hiệu chuẩn & Điều khiển Tay máy 4-DOF (Arduino UNO R4 Minima)

## 1. Mục tiêu & Kiến trúc tổng quan

Tài liệu này mô tả đặc tả kỹ thuật cho bộ công cụ hiệu chuẩn (calibration) và điều khiển trực tiếp (teleop) cánh tay robot **4-DOF MeArm** (khung acrylic đen, cơ cấu bình hành, 4× servo SG90) trong giai đoạn thử nghiệm trên **Arduino UNO R4 Minima**, trước khi chuyển cấu hình góc sang firmware **WeaveFlow ESP32** chính thức.

```
+-----------------------+     USB Serial (115200)     +------------------------+     I2C (0x40, 5V)     +-------------------+
|  PC: arm_teleop.py    | <-------------------------> | Arduino UNO R4 Minima  | <--------------------> | PCA9685 (16-CH)   |
|  (hoặc Serial Monitor)|   Newline cmds + @STATE     | WeaveFlow_ArmCalib.ino |   SDA=A4, SCL=A5       | 50Hz, 27MHz osc   |
+-----------------------+                             +------------------------+                        +---------+---------+
          |                                                                                                       |
          v                                                                                               External 5V 3A PSU
 calibration_profile.json                                                                                 (Green V+/GND)
 weaveflow_angles.h                                                                                               |
                                                                                                         CH0..CH3 -> 4x SG90
```

### Ràng buộc phần cứng cố định (1-to-1 với ESP32)
| Tham số | Giá trị | Ghi chú |
|---|---|---|
| Vi điều khiển test | Arduino UNO R4 Minima | Nguồn từ USB PC, logic I/O 5V |
| Mạch driver servo | PCA9685 qua I²C (`0x40`) | `VCC = 5V` khi test trên UNO R4 (**phải đổi lại `3.3V` khi chuyển sang ESP32**) |
| Tần số PWM & Oscillator | `50 Hz`, `osc = 27000000 Hz` | Giống hệt ESP32 để không sai lệch xung |
| Ánh xạ xung góc | `500–2400 µs` ↔ `0°–180°` | Tuyến tính: `us = 500 + (deg / 180.0) * 1900` |
| Nguồn nuôi servo | Nguồn rời `5V 3A` | Đấu thẳng vào domino xanh `V+ / GND` của PCA9685, tuyệt đối không lấy từ chân `5V` UNO R4 |
| Kênh servo | `CH 0`: Base (`DE`), `CH 1`: Shoulder (`VAI`), `CH 2`: Elbow (`KHUYU`), `CH 3`: Gripper (`KEP`) | 4× SG90 trên cơ cấu MeArm đã lắp sẵn |

---

## 2. Cơ chế An toàn & Máy trạng thái (Safety State Machine)

Vì tay máy đã lắp hoàn chỉnh bằng mica acrylic và SG90 **không có cảm biến hồi tiếp vị trí (open-loop)**:
- Cơ cấu bình hành nối khớp `CH 1` (Shoulder) và `CH 2` (Elbow) cùng bộ ngàm bánh răng `CH 3` (Gripper) **không bao giờ quét an toàn được dải 0°–180°**.
- Mọi sai sót khi cấp xung ban đầu có thể làm servo giật mạnh, kẹt trục, gãy mica hoặc cháy cuộn dây SG90.

### Máy trạng thái an toàn

```
                    (Boot / Reset)
                          |
                          v
                   +--------------+
           +------>|   DISARMED   |<----------------------------+
           |       | (all PWM=0)  |                             |
           |       +------+-------+                             |
           |              |                                     |
           |     ARM <ch> | g / ARM                             |
           |              v                                     |
           |   +--------------------+        g / ARM            |
           |   |   PARTIAL_ARMED    | ----------------+         |
           |   | (chỉ 1..3 kênh bật)|                 |         |
           |   +----+----------+----+                 v         |
           |        |          |               +------+-------+ |
           |  DISARM|   SET/   |               |    ARMED     | |
           |   all  |   NUDGE  |               | (đủ 4 kênh)  | |
           |        |  (kênh   |               +------+-------+ |
           |        |  đã bật) |                      |         |
           +--------+          |            GOTO / HOME / TEST  |
                               |                      v         |
                               |               +------+-------+ |
                               |               |    MOVING    | |
                               |               | (smoothstep) | |
                               |               +------+-------+ |
                               |                      |         |
                    (Space / x / ! bất cứ lúc nào)    |         |
                               +----------------------+---------+
                                          |
                                          v
                                    [E-STOP LIMP]
                                  setPWM(0..3, 0, 0)
```

### Các bất biến an toàn (Safety Invariants)
1. **Khởi động ở trạng thái ngắt xung hoàn toàn (`DISARMED`)**: `setup()` gọi `initDetached()` phát `setPWM(ch, 0, 0)` cho toàn bộ `CH 0..3`. Tay máy mềm hoàn toàn khi cấp nguồn hoặc reset.
2. **Kích hoạt từng kênh (`ARM <ch> [angle]`) và kích hoạt toàn bộ (`g` / `ARM`)**: Cho phép bật từng servo riêng lẻ trong lần bring-up đầu tiên (giúp phân biệt `CH 1` vs `CH 2` và giữ tay máy gần vị trí trung tính mà không bị 4 khớp giật cùng lúc).
3. **Giới hạn mềm bảo thủ mặc định quanh `90°`**:
   - `CH 0` Base (`DE`): `60° – 120°` (khởi đầu `90°`)
   - `CH 1` Shoulder (`VAI`): `75° – 115°` (khởi đầu `90°`)
   - `CH 2` Elbow (`KHUYU`): `75° – 115°` (khởi đầu `90°`)
   - `CH 3` Gripper (`KEP`): `75° – 105°` (khởi đầu `90°`)
4. **Giới hạn cứng bảo vệ SG90**: `[HARD_MIN_DEG = 5°, HARD_MAX_DEG = 175°]` — kể cả `NUDGE` hay `LIMIT` cũng không cho phép vượt ngưỡng này.
5. **E-STOP tức thời (`Space`, `x`, `!`)**:
   - Khi đang chạy quỹ đạo mượt (`GOTO`, `HOME`, `TEST`, kể cả pha giữ kẹp 200 ms), vòng lặp `20 ms` liên tục kiểm tra Serial. Chỉ cần thấy `' '`, `'x'`, `'X'`, `'!'`, hoặc `ESC (0x1B)`, firmware lập tức gọi `estopDetachAll()` (`setPWM(ch, 0, 0)` cho cả 4 kênh) và hủy chuỗi chuyển động ngay lập tức.
   - Khi đang nhàn rỗi, `'!'` ở bất kỳ vị trí nào hoặc `' '` ở ký tự đầu dòng cũng kích hoạt E-STOP ngay mà không cần đợi `\n`.
6. **Chống jog quá tốc độ (Rate-Limited Jogging)**: Mỗi bước jog bị giới hạn khoảng cách thời gian tối thiểu (`JOG_MIN_INTERVAL_MS = 40 ms`) và độ lớn bước tối đa `5°` để tránh giữ phím làm tay máy giật mạnh.
7. **Khám phá giới hạn an toàn bằng `NUDGE`**:
   - `NUDGE <ch> <delta>` chỉ chấp nhận `delta` trong khoảng `[-2, +2]` (khác 0), từ chối các lệnh gõ nhầm như `NUDGE 1 50`.
   - Khi `NUDGE` đi vượt `gocMin[ch]` hoặc `gocMax[ch]` (vẫn trong `[5°, 175°]`), firmware tự động nới rộng `gocMin[ch]` hoặc `gocMax[ch]` tương ứng và in `[LIMIT EXPANDED]`.
   - Nếu nghe servo rè/căng cơ, lùi lại 1°–2° rồi dùng `MARK MIN <ch>` hoặc `MARK MAX <ch>` để chốt lại giới hạn an toàn có khoảng dự phòng.
8. **Chặn chạy `GOTO` / `TEST` khi chưa hiệu chuẩn**:
   - `GOTO TREN <st>` / `GOTO DUOI <st>` từ chối chạy nếu trạm `<st>` chưa được lưu (`SAVE`) hoặc nạp (`LOAD`).
   - `TEST <from> <to>` chỉ chạy khi đủ cả 4 kênh đang `ARMED` và đã lưu/nạp đầy đủ: `NGHI`, `KEP_MO`, `KEP_DONG`, `TREN[from]`, `DUOI[from]`, `TREN[to]`, `DUOI[to]`.
   - Khi lưu `SAVE TREN <st>` và `SAVE DUOI <st>`, nếu góc đế `Base` lệch nhau `> 3°`, firmware phát cảnh báo `[WARN]` để người dùng căn chỉnh lại cho thẳng trục.
9. **Hook giới hạn liên kết khớp Vai–Khuỷu (Coupled Guard)**: `config.h` cung cấp sẵn tùy chọn `COUPLED_GUARD_ENABLED` (mặc định `false`) cùng các ngưỡng `COUPLED_SUM_MIN/MAX` và `COUPLED_DIFF_MIN/MAX` để kích hoạt sau khi đo thực tế tay máy acrylic.

---

## 3. Giao thức Serial Không Xung Đột (Zero-Collision Serial Protocol)

- **Baudrate**: `115200`, `8N1`.
- **Line ending trong Arduino Serial Monitor**: `Newline` hoặc `Both NL & CR`.
- **Nguyên tắc chống xung đột phím**:
  - Tất cả lệnh thường (cả phím đơn như `w`, `a`, `1`, `g` lẫn lệnh nhiều tham số như `SET 0 90`, `set 0 90`, `EXPORT`) đều được **đệm theo dòng cho đến `\n`** và xử lý **không phân biệt hoa/thường (case-insensitive)**.
  - Nhờ đó:
    - Gõ `SET 0 90` hoặc `set 0 90` trong Serial Monitor hoàn toàn không bị nhầm `s`/`e` thành lệnh jog, và dấu cách giữa các tham số không bị nhầm thành E-STOP.
    - Trong `tools/arm_teleop.py`, người dùng nhấn phím đơn **không cần nhấn Enter**; script tự gửi `<key>\n` (độ trễ < 0.2 ms ở 115200 baud) hoặc gửi byte `'!'` tức thời cho E-STOP.
  - **Ngoại lệ E-STOP tức thời (0 ms đợi `\n`)**:
    - Ký tự `'!'` ở mọi thời điểm (idle, đang gõ dở dòng lệnh, hoặc đang chạy `TEST`/`GOTO`).
    - Ký tự `' '` (Space) khi bộ đệm dòng đang rỗng (`lineLen == 0`).
    - Khi đang chạy chuyển động (`MOVING`), bất kỳ byte nào trong `{' ', 'x', 'X', '!', 0x1B}` đều ngắt lập tức.

### Bảng Phím tắt & Lệnh đầy đủ

#### A. Điều khiển Live Jogging & Trạng thái
| Phím / Lệnh | Tác dụng | Ghi chú |
|---|---|---|
| `a` / `d` | Base (`CH 0`) Trái / Phải | Áp dụng `INVERT[0]` cho chiều jog |
| `w` / `s` | Shoulder (`CH 1`) Lên / Xuống | Áp dụng `INVERT[1]` cho chiều jog |
| `r` / `f` | Elbow (`CH 2`) Vươn ra / Thu vào | Trong `arm_teleop.py` ánh xạ thêm phím mũi tên `↑` / `↓` |
| `q` / `e` | Gripper (`CH 3`) Mở / Đóng | Áp dụng `INVERT[3]` cho chiều jog |
| `1` / `2` / `3` | Đổi bước jog: `1°` / `3°` / `5°` | Mặc định `1°` |
| `Space` / `x` / `!` | **E-STOP / LIMP TỨC THỜI** | Cắt PWM cả 4 kênh ngay lập tức |
| `g` / `ARM` | **ARM toàn bộ 4 kênh** tại góc mục tiêu hiện tại | Bật PWM cả 4 kênh |
| `ARM <ch> [angle]` | Bật riêng 1 kênh `0..3` (tùy chọn góc ban đầu) | Dùng cho bring-up từng khớp an toàn |
| `DISARM <ch>` | Ngắt riêng 1 kênh `0..3` | `setPWM(ch, 0, 0)` |
| `h` / `HOME` | Di chuyển mượt về tư thế `NGHI` | Yêu cầu đủ 3 khớp Base/Shoulder/Elbow đang armed |
| `p` / `EXPORT` | In trạng thái hiện tại + khối C++ WeaveFlow | Dùng copy-paste sang firmware ESP32 |
| `STATUS` | Yêu cầu firmware in lại dòng `@STATE` | Dùng đồng bộ HUD |
| `DUMP` | Xuất toàn bộ cấu hình hiện tại qua `@PROFILE` | `arm_teleop.py` dùng để lưu `calibration_profile.json` |
| `HELP` | In hướng dẫn tóm tắt lệnh | — |

#### B. Lệnh Hiệu chuẩn & Kiểm thử Quỹ đạo
| Lệnh | Cú pháp | Mô tả |
|---|---|---|
| Di chuyển 1 khớp mượt | `SET <ch> <angle>` | Di chuyển mượt kênh `0..3` tới `<angle>` (kẹp trong `[gocMin, gocMax]`) |
| Cập nhật giới hạn mềm | `LIMIT <ch> <min> <max>` | Cập nhật `gocMin[ch]` và `gocMax[ch]` (kẹp trong `[5, 175]`) |
| Nhích khám phá giới hạn | `NUDGE <ch> <delta>` | Chỉ nhận `delta ∈ {-2, -1, +1, +2}`; tự động nới `gocMin`/`gocMax` nếu vượt |
| Chốt giới hạn tại góc hiện tại | `MARK MIN <ch>` / `MARK MAX <ch>` | Đặt `gocMin[ch]` hoặc `gocMax[ch]` bằng góc hiện tại |
| Lưu tư thế đặc biệt | `SAVE NGHI` / `SAVE KEP_MO` / `SAVE KEP_DONG` | Ghi nhận góc hiện tại vào RAM |
| Lưu tư thế trạm | `SAVE TREN <0..5>` / `SAVE DUOI <0..5>` | Ghi `{Base, Shoulder, Elbow}` cho trạm `0..5`; cảnh báo nếu Base `TREN` vs `DUOI` lệch `> 3°` |
| Di chuyển tới tư thế trạm | `GOTO TREN <0..5>` / `GOTO DUOI <0..5>` | Chạy mượt smoothstep tới trạm đã lưu |
| Chạy thử chu trình 8.0s | `TEST <from 0..5> <to 0..5>` | Chạy đủ 12 pha `8000 ms` giữa 2 trạm đã lưu (ngắt ngay bằng `Space`/`x`/`!`) |
| Nạp dữ liệu đồng bộ từ PC | `LOAD LIMIT <ch> <min> <max>`<br>`LOAD KEP <mo> <dong>`<br>`LOAD NGHI <b s e>`<br>`LOAD TREN <st> <b s e>`<br>`LOAD DUOI <st> <b s e>` | `arm_teleop.py` dùng để nạp lại `calibration_profile.json` sau khi UNO R4 reset |

### Định dạng Telemetry máy đọc (`@STATE` & `@PROFILE`)
Mọi dòng bắt đầu bằng `@` dành cho `arm_teleop.py` phân tích tự động (nhưng vẫn dễ đọc trên Serial Monitor):
```text
@STATE armed=15 step=1 pos=90,90,90,90 min=60,75,75,75 max=120,115,115,105 inv=0,0,0,0 kep=90,90 nghi=90,90,90 flags=nghi:0,kmo:0,kdong:0,tren:00,duoi:00
```
Khi chạy `DUMP`, firmware phát bổ sung các dòng:
```text
@PROFILE_BEGIN
@PROF LIMIT 0 60 120
...
@PROF KEP 90 90 0 0
@PROF NGHI 90 90 90 0
@PROF ST 0 90 90 90 0 90 90 0
...
@PROFILE_END
```

---

## 4. Quỹ đạo Smoothstep & Chu trình 12 Pha (8000 ms)

### Công thức nội suy mượt (Smoothstep)
Cập nhật mỗi `20 ms` (`SMOOTH_STEP_MS = 20`):
- Với thời gian đã trôi `t` trên tổng thời lượng `T`:
  $$f = \text{clamp}\left(\frac{t}{T}, 0, 1\right), \quad s = f^2 (3 - 2f)$$
- Góc từng khớp `i ∈ {0..3}` tại thời điểm `t`:
  $$\theta_i(t) = \theta_{i,\text{start}} + (\theta_{i,\text{target}} - \theta_{i,\text{start}}) \cdot s$$

### Bảng 12 pha chu trình `TEST <from> <to>` (`PHA_MS[12]`)
Tổng thời lượng: $300 + 500 + 1200 + 700 + 400 + 200 + 700 + 1500 + 800 + 300 + 700 + 700 = 8000\text{ ms}$.

| Pha | Thời gian (`PHA_MS`) | Mục tiêu chuyển động `{Base, Shoulder, Elbow, Gripper}` | Mục đích |
|---:|---:|---|---|
| 0 | `300 ms` | `{curB, curS, curE, KEP_MO}` | Mở kẹp an toàn trước khi di chuyển |
| 1 | `500 ms` | `{NGHI[0], NGHI[1], NGHI[2], KEP_MO}` | Đưa tay về tư thế nghỉ an toàn `NGHI` |
| 2 | `1200 ms` | `{DE[from], TREN[from][0], TREN[from][1], KEP_MO}` | Xoay đế & di chuyển lên phía trên trạm nguồn |
| 3 | `700 ms` | `{DE[from], DUOI[from][0], DUOI[from][1], KEP_MO}` | Hạ xuống vị trí gắp tại trạm nguồn |
| 4 | `400 ms` | `{DE[from], DUOI[from][0], DUOI[from][1], KEP_DONG}` | Đóng kẹp giữ vật |
| 5 | `200 ms` | Giữ nguyên `{DE[from], DUOI[from][0], DUOI[from][1], KEP_DONG}` | Dwell ổn định lực kẹp SG90 (vẫn kiểm tra E-STOP) |
| 6 | `700 ms` | `{DE[from], TREN[from][0], TREN[from][1], KEP_DONG}` | Nhấc vật thẳng đứng lên `TREN[from]` |
| 7 | `1500 ms` | `{DE[to], TREN[to][0], TREN[to][1], KEP_DONG}` | Mang vật di chuyển sang phía trên trạm đích |
| 8 | `800 ms` | `{DE[to], DUOI[to][0], DUOI[to][1], KEP_DONG}` | Hạ vật êm xuống vị trí đặt `DUOI[to]` |
| 9 | `300 ms` | `{DE[to], DUOI[to][0], DUOI[to][1], KEP_MO}` | Mở kẹp thả vật |
| 10 | `700 ms` | `{DE[to], TREN[to][0], TREN[to][1], KEP_MO}` | Nhấc kẹp rời vật lên `TREN[to]` |
| 11 | `700 ms` | `{NGHI[0], NGHI[1], NGHI[2], KEP_MO}` | Thu tay máy về tư thế nghỉ `NGHI` |

---

## 5. Hợp đồng Tương thích ESP32 (WeaveFlow Future-Compatibility Contract)

### Quy ước `INVERT[4]`
- `INVERT[4]` trong `config.h` **chỉ đảo chiều phím jog** (`a/d`, `w/s`, `r/f`, `q/e`) để người điều khiển cảm thấy tự nhiên dù servo gắn ngược mặt.
- **Toàn bộ góc lưu trữ, hiển thị và xuất ra (`EXPORT` / `weaveflow_angles.h`) đều là góc thô PCA9685 (`0°–180°` ↔ `500–2400 µs`)**. Do đó khi dán sang firmware WeaveFlow ESP32, mọi góc khớp 1-to-1 mà không cần thêm logic đảo góc trên ESP32.

### Thứ tự 6 trạm (`0..5`)
| Index | Mã trạm | Tên tiếng Việt |
|---:|---|---|
| `0` | `INBOUND` | Vào |
| `1` | `PAINT` | Sơn |
| `2` | `DOOR & GLASS` | Cửa & Kính |
| `3` | `WHEELS` | Bánh xe |
| `4` | `BUFFER` | Ô chờ |
| `5` | `OUTBOUND` | Xuất hàng |

### Danh sách biến C++ bắt buộc khi `EXPORT`
```cpp
// Thứ tự khớp: {Base (DE), Shoulder (VAI), Elbow (KHUYU), Gripper (KEP)}
int gocMin[4] = { 60, 75, 75, 75 };
int gocMax[4] = { 120, 115, 115, 105 };

int KEP_MO   = 90;
int KEP_DONG = 90;

// 0: INBOUND (Vào), 1: PAINT (Sơn), 2: DOOR & GLASS (Cửa & Kính),
// 3: WHEELS (Bánh xe), 4: BUFFER (Ô chờ), 5: OUTBOUND (Xuất hàng)
int DE[6] = { 90, 90, 90, 90, 90, 90 };

int TREN[6][2] = {
  { 90, 90 }, // 0: INBOUND (Vào)
  { 90, 90 }, // 1: PAINT (Sơn)
  { 90, 90 }, // 2: DOOR & GLASS (Cửa & Kính)
  { 90, 90 }, // 3: WHEELS (Bánh xe)
  { 90, 90 }, // 4: BUFFER (Ô chờ)
  { 90, 90 }  // 5: OUTBOUND (Xuất hàng)
};

int DUOI[6][2] = {
  { 90, 90 }, // 0: INBOUND (Vào)
  { 90, 90 }, // 1: PAINT (Sơn)
  { 90, 90 }, // 2: DOOR & GLASS (Cửa & Kính)
  { 90, 90 }, // 3: WHEELS (Bánh xe)
  { 90, 90 }, // 4: BUFFER (Ô chờ)
  { 90, 90 }  // 5: OUTBOUND (Xuất hàng)
};

// {Base, Shoulder, Elbow}
int NGHI[3] = { 90, 90, 90 };
```

---

## 6. Quy trình Hiệu chuẩn Chuẩn (Tóm tắt)

1. **Kiểm tra đấu dây & khởi động an toàn** (chi tiết xem [WIRING_UNOR4_TEST.md](./WIRING_UNOR4_TEST.md)).
2. **Xác nhận ánh xạ kênh `CH 0..3` và chiều `INVERT[4]`**:
   - Dùng `ARM 0 90`, jog nhẹ `1°` (`a`/`d`), rồi `DISARM 0`. Lặp lại cho `CH 1`, `CH 2`, `CH 3`.
   - Nếu phím `w` làm vai đi xuống thay vì đi lên (hoặc `q` làm đóng thay vì mở), bật `INVERT[ch] = true` trong `config.h` và nạp lại.
3. **Tìm giới hạn mềm `gocMin[4]` / `gocMax[4]`**:
   - Bật từng khớp, dùng `NUDGE <ch> +1` / `NUDGE <ch> -1` quan sát thanh kéo mica.
   - Khi thấy bắt đầu sát cữ hoặc nghe servo rít nhẹ, lùi lại `2°–3°` làm biên an toàn rồi chạy `MARK MAX <ch>` / `MARK MIN <ch>`.
4. **Hiệu chuẩn Kẹp & Tư thế Nghỉ**:
   - Jog `CH 3` tìm độ mở thoáng → `SAVE KEP_MO`.
   - Đưa vật mẫu vào ngàm, jog `CH 3` vừa đủ chắc (không để servo rít quá tải) → `SAVE KEP_DONG`.
   - Đưa tay máy về tư thế gập gọn an toàn giữa bàn → `SAVE NGHI`.
5. **Hiệu chuẩn 6 trạm (`0..5`)**:
   - Với mỗi trạm `i ∈ {0..5}`: đưa đầu kẹp vào đúng tâm phía trên trạm → `SAVE TREN <i>`, sau đó hạ thẳng xuống độ cao gắp/đặt → `SAVE DUOI <i>`.
   - Lưu `calibration_profile.json` sau mỗi trạm trong `arm_teleop.py` để tránh mất dữ liệu nếu đứt USB.
6. **Chạy thử 8.0s & Xuất cấu hình**:
   - Đặt ngón tay sẵn trên phím `Space`, chạy `TEST 0 1`, `TEST 1 5`, v.v. kiểm tra độ mượt SG90.
   - Chạy `EXPORT` (hoặc xuất `weaveflow_angles.h` từ `arm_teleop.py`) để dán trực tiếp vào firmware WeaveFlow ESP32.
