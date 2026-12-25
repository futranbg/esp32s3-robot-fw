# Radar CSI 1 link (fw1.2.0)

Radar **1 link, 1 anten (1T1R), không có hướng và không có khoảng cách**. Đây là
hiển thị trực quan của cảm biến CSI hiện có: mỗi khung CSI L-LTF (64 subcarrier)
được gom thành **32 dải** (2 subcarrier/dải) và so với baseline EMA từng dải.

## Endpoint

`GET /api/radar` — cần token (`X-Robot-Token` hoặc `?token=`), giống `/api/sensing`.
Trả JSON:

```json
{"ok":true,"ts":12345,"enabled":true,"ready":true,"busy":false,
 "metric":0.1234,"baseline":0.1350,"thr":0.3267,"present":false,
 "motion":false,"samples":20330,"age_ms":12,"calib":false,
 "bins":32,"delta":[-4,0,7,...]}
```

- `delta[k]` = `clamp(round(100 * (amp[k]/base[k] - 1)), -100, 100)`, 32 số nguyên.
- Baseline từng dải chỉ học khi **không present** (EMA 0.02; lúc hiệu chuẩn 0.10).
  Khi `present`/`motion` thì baseline giữ nguyên để thấy độ lệch.
- Khi `busy` (robot đang chạy gait/motion/sequence/party/...) callback CSI nghỉ,
  `present`/`motion` được xóa và cờ `busy:true`.
- Snapshot dùng seqlock nhỏ (`s_radarSeq` chẵn/lẻ), HTTP handler thử đọc lại tối đa 4 lần.

## Web UI

`GET /radar` — trang nhúng PROGMEM (không CDN), cùng Basic auth với `/remote`:

- Vòng radar + vệt quét **theo thời gian**, nhãn rõ `1 LINK · KHÔNG CÓ HƯỚNG`;
  không có blip/chấm mục tiêu giả. Độ sáng tâm theo `metric / max(thr, 3*baseline)`.
- 3 trạng thái: TRỐNG / CÓ HIỆN DIỆN–CHUYỂN ĐỘNG / HIỆU CHUẨN–BUSY (và TẠM DỪNG).
- Biểu đồ metric 60 giây (vùng present, đường ngưỡng hiệu dụng, đường metric).
- Waterfall 32 dải cuộn dọc (xanh = giảm, cam/đỏ = tăng so với baseline).
- Nút Hiệu chuẩn 10s (`POST /api/sense {"calibrate":true}`), Tạm dừng, Toàn màn hình.
- Poll 10 Hz (`fetch('/api/radar')` mỗi 100 ms); dừng khi tab ẩn hoặc bấm Tạm dừng.

## OLED watch face (chỉ biểu cảm)

Khi robot rảnh và `present || motion` (CSI `ready`), OLED dùng face nội bộ
`FACE_WATCH`: mắt đưa qua lại ±3.5 px (chu kỳ ~1.6 s) và chớp ~140 ms mỗi 2.8 s.
Face này **không ghi servo**, không đổi mode/gait/motion; ưu tiên thấp hơn face
điều khiển tay (`/api/face`) và các trạng thái robot đang chạy. Không có trong
danh sách 19 tên face API.

## Giới hạn

1 link không cho góc tới (AoA) hay khoảng cách; mọi thứ trên UI là biên độ theo
thời gian. Muốn có hướng cần Hướng 2 (thêm 2–3 node ESP32-S3) hoặc mảng anten/SDR.

## fw1.2.1 fixes

- Waterfall color scale now +/-35% full scale (was +/-100%) so normal per-bin jitter stays dim instead of looking like constant motion; label shows full scale.
- OLED watch face: glance +/-3.8 px at ~1.4 s period, blink 230 ms every 1.9 s; also shows a 1.2 s glance when metric briefly crosses the effective threshold even before motion latches (GET /api/radar adds glance:true). Still expression only; never writes servos.
- Web page shows MẮT OLED state (ĐANG NGÓ + CHỚP / ĐANG NGÓ (ĐỈNH NGẮN) / BÌNH THƯỜNG / NGHỈ khi robot chạy).
- Note: waterfall color shows bin amplitude jitter, not direction; a colorful waterfall is NOT by itself a motion trigger. Motion needs 2 consecutive FSM samples above max(thr, 3*baseline); present then holds 15 s.

## fw1.2.2

- Radar page adds a CSI service on/off button: POST /api/sense {"enabled":false|true}.
  Disabling stops detection/glance and persists en=false in NVS; button toggles to "Bật CSI" to enable again.
