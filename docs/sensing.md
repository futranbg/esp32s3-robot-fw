# Wi-Fi CSI sensing (fw1.1.0+, hiện hành fw1.1.1)

Robot dùng Wi-Fi Channel State Information để phát hiện **người có mặt / chuyển động** trong phòng, không cần thêm cảm biến phần cứng.

## Cơ chế

- Chỉ chạy khi robot ở chế độ STA và đã nối Wi-Fi (AP setup thì sensing tắt, `/api/sensing` trả `ready:false`).
- Khi bắt đầu: `WiFi.setSleep(false)`, cấu hình CSI LLTF lọc theo MAC AP (BSSID), rồi bật `esp_ping` tới gateway mỗi 50 ms (20 Hz, gói 1 byte, stack 3072).
- Callback CSI chỉ lọc frame từ BSSID AP, bỏ 4 byte đầu nếu `first_word_invalid`, tính biên độ từng subcarrier (tối đa 128 cặp I/Q), metric = biến thiên biên độ trung bình chuẩn hoá; bỏ mẫu có biên độ trung bình < 2.0; EMA `metric = 0.7*metric + 0.3*raw`.
- FSM: cần ≥5 mẫu và mẫu mới nhất < 1 s (`ready`). Vào `motion` sau 2 mẫu liên tiếp vượt ngưỡng hiệu dụng `max(thr, baseline*3)`; ra khỏi `motion` sau 20 mẫu liên tiếp dưới `0.7*ngưỡng`. Có `motion` thì `present=true`; hết `motion`, giữ `present` thêm `hold_ms` (mặc định 15000 ms). Baseline EMA 0.99/0.01 chỉ cập nhật khi `!present`.
- Calibrate phòng trống 10 s: `thr = clamp(max(2.5*mean, mean+4*stddev), 0.005, 5.0)`, `baseline=mean`, lưu NVS namespace `csisense` (`en`, `thr`, `hold_ms`, `cal`).
- Khi robot tự chuyển động (gait, motion, sequence, pose, party, neutral blend, OTA, demo sway lúc chưa relax): sensing chuyển `busy=true`, callback bỏ mẫu, `prevValid=false`; sau khi hết busy có cooldown 2 s rồi tính lại từ mẫu mới. Trạng thái `present` được giữ nguyên khi busy.

## API (đều cần auth như các API khác: Basic hoặc `X-Robot-Token` / `?token=`)

### `GET /api/sensing`

Trả JSON:

```json
{"ok":true,"enabled":true,"ready":true,"present":false,"motion":false,"busy":false,"metric":0.0042,"baseline":0.0040,"thr":0.0120,"hold_ms":15000,"samples":123,"age_ms":25,"calib":false,"peer":"aa:bb:cc:dd:ee:ff"}
```

- `metric`: metric EMA hiện tại; `baseline`: baseline học được; `thr`: ngưỡng lưu NVS.
- `calib:true`: đang calibrate (10 s); `peer`: BSSID AP đang lọc.

### `POST /api/sense`

Body JSON, mọi trường tùy chọn:

| Trường | Giá trị | Ghi chú |
|---|---|---|
| `enabled` | bool | bật/tắt sensing, lưu NVS |
| `hold_ms` | 1000..120000 | thời gian giữ `present` sau khi hết motion, lưu NVS |
| `thr` | 0.001..5.0 | ngưỡng thủ công, lưu NVS |
| `calibrate` | true | bắt đầu calibrate 10 s phòng trống |

Trả về cùng schema `/api/sensing`. Lỗi: `400 {"ok":false,"err":"json"|"hold_ms"|"thr"}`; `409 {"ok":false,"err":"busy"}` khi calibrate lúc robot đang busy hoặc sensing tắt.

Ví dụ:

```bash
curl -u robot:PASS -X POST http://192.168.188.101/api/sense -d '{"calibrate":true}'
```

Trước khi calibrate nên để robot đứng yên: gọi `POST /api/stop` hoặc đợi robot tự relax (60 s) để không còn demo sway.

### `GET /api/status` (tương thích cũ + thêm mới)

Giữ nguyên các key cũ (trong đó `motion` vẫn là **string** tên motion đang chạy). Thêm:

- `present`: bool — có người/đang giữ presence.
- `sensing_motion`: bool — đang có chuyển động (không dùng tên `motion` để tránh trùng key string cũ).

## NVS

Namespace `csisense`: `en` (bool), `thr` (float), `hold_ms` (uint32), `cal` (bool). Các giá trị này giữ nguyên qua reboot và OTA.

## Tích hợp firmware

- `src/csi_sense.h`, `src/csi_sense.cpp`: module sensing.
- `src/main.cpp`: gọi `csiSenseBegin()` sau khi STA kết nối; thêm route `/api/sensing`, `/api/sense`; trong `loop()` tính cờ busy và gọi `csiSenseSetBusy()` + `csiSenseLoop()`; `statusJson()` bổ sung 2 key mới; `FW_VERSION` = `1.1.1`; fw1.1.1 thêm `server.collectHeaders({"X-Robot-Token"})` (header auth) và scale toàn bộ mặt OLED 1.2x quanh tâm màn hình.
- Không thêm thư viện ngoài: dùng `esp_ping` + `esp_wifi_set_csi` có sẵn trong Arduino-ESP32 (IDF 4.4).

## Kiểm thử

- CI PR chỉ build + kiểm tra firmware.bin, **không** commit bins, **không** tạo release, **không** đổi web flasher.
- Live test (chỉ sau khi Sếp duyệt merge/OTA): `/api/status` tương thích + `fw:1.1.0`; `/api/sensing` samples tăng ~100/5 s; calibrate → `thr>0`, `baseline≈metric`; người đi 1–3 m → motion/present trong ≤3 s; phòng trống 120 s không false motion; `POST /api/walk` → `busy:true`, không tự trigger; NVS giữ sau reboot; không lỗi regression status/servo/play/WS :81/MCP `robot_status`.

## fw1.2.0 — radar 1 link

- GET /api/radar (needAuth): adds enabled, ready, ts, calib, bins:32, delta[32]; 32 bins from 64 L-LTF subcarriers; per-bin EMA baseline learned when not present; frozen while present.
- GET /radar: 1-link radar page (embedded, no CDN), explicit KHONG CO HUONG label; 10 Hz polling; stops when tab hidden.
- OLED FACE_WATCH: eyes glance +/-3.5 px + blink when idle and present/motion; never writes servos.
- busy clears present/motion to avoid stale flags after motion.

## fw1.2.1

- Adds glance flag to /api/radar (1.2 s after metric crosses effective threshold).
- Watch face blink/glance made more visible; waterfall UI rescaled to +/-35%.

## fw1.2.2

- Radar page /radar adds Tat CSI / Bat CSI button calling POST /api/sense enabled.
