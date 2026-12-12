# ColorMix – Custom Paint Mixer (Web + QR + Node-RED + MQTT + ESP32 + Grafana)

```
 ┌──────────────┐  QR (JSON RGB)  ┌───────────────┐  HTTP POST /api/order  ┌───────────┐
 │ Web Generator│ ──────────────▶ │ Web Scanner   │ ─────────────────────▶ │  Node-RED │
 │ index.html   │   print / PNG   │ kamera laptop │ ◀── GET /api/status ── │           │
 └──────────────┘                 └───────────────┘                        └─────┬─────┘
                                       MQTT colormix/order (RGB)     ┌───────────┤
                                                                     ▼           ▼
                                                              ┌──────────┐  ┌──────────┐   ┌─────────┐
                                                              │  ESP32   │  │ InfluxDB │──▶│ Grafana │
                                                              │  pompa   │  └──────────┘   └─────────┘
                                                              └────┬─────┘        ▲
                                                                   └─ MQTT colormix/status ─┘ (via Node-RED)
```

## Struktur folder

| Path | Isi |
|---|---|
| `web/index.html` | Generator: pilih warna (picker/slider/preset/**ambil dari gambar**), nama → QR code (PNG/JSON/print) |
| `web/scan.html` | Scanner: kamera laptop (jsQR), validasi, kirim ke Node-RED, stop, status ESP32 live (berat, RGB, PI per pompa) |
| `web/common.js` | Helper bersama: validasi JSON + perkiraan komposisi (%) cat Merah/Hijau/Biru |
| `node-red/data/flows.json` | Flow: kirim order (warna target), stop, terima status/telemetry, InfluxDB, simulator ESP32 |
| `esp32/ColorMixerPID/ColorMixerPID.ino` | Firmware ESP32-S3 (3 pompa + mixer MOSFET, TCS34725, load cell HX711) |
| `grafana/provisioning/` | Datasource & dashboard Grafana otomatis |
| `docker-compose.yml` | Mosquitto, Node-RED, InfluxDB 1.8, Grafana |

## Menjalankan

```powershell
docker compose up -d --build
```

| Layanan | URL |
|---|---|
| Generator warna | http://localhost:1880/ |
| Scanner | http://localhost:1880/scan.html |
| Node-RED editor | http://localhost:1880/admin |
| Grafana | http://localhost:3000 (admin / admin) |
| MQTT broker | `<IP-laptop>:1883` |

> **Bentrok port?** Kalau ada stack lain yang memakai 1880/1883/3000, matikan dulu stack itu
> atau pakai port lain:
> `$env:MQTT_PORT='1884'; $env:NODERED_PORT='1881'; $env:GRAFANA_PORT='3001'; docker compose up -d`

Kamera hanya bisa dibuka di **secure context**, jadi buka scanner lewat `http://localhost:...`,
bukan lewat IP (untuk akses dari HP/laptop lain butuh HTTPS).

## Format JSON di QR code

```json
{ "v": 1, "id": "CM-20261117-AB12", "name": "Biru Laut", "r": 30, "g": 110, "b": 200 }
```

Node-RED memvalidasi lalu publish ke `colormix/order`:

```json
{ "id": "CM-20261117-AB12", "name": "Biru Laut", "r": 30, "g": 110, "b": 200, "hex": "#1E6EC8", "ts": 1794916331162 }
```

**Tanpa volume:** ESP32 closed-loop (sensor warna + satu PI per pompa) menyalakan pompa sampai error
ketiga pompa masuk toleransi, lalu mengaduk 3 detik dan berhenti. Komposisi % di halaman web hanya perkiraan
(sebanding R:G:B). QR lama yang masih berisi `vol` tetap diterima, field itu diabaikan.

Keterbatasan: cat bercampur secara *subtraktif*, jadi mencampur merah, hijau, dan biru cenderung
menghasilkan warna gelap/kecokelatan. Warna terang (putih, kuning muda) tidak bisa dibuat tanpa cat
putih. Rumus ini mengikuti rasio RGB; hasil fisiknya perlu dikalibrasi dengan sampel.

## Topik MQTT

| Topik | Arah | Payload |
|---|---|---|
| `colormix/order` | Node-RED → ESP32 | order `{"id","name","r","g","b","hex","ts"}` + `"cont":true` untuk melanjutkan campuran |
| `colormix/status` | ESP32 → Node-RED (retained) | `{"device","state","order","progress","step","weight","rssi","white"}` + `error` kalau ada; `state` = idle / mixing / done / error / offline (LWT) |
| `colormix/cmd` | Node-RED → ESP32 | `{"cmd":"stop"}` |
| `colormix/telemetry` | ESP32 → Node-RED | tiap ≥ 0.5 s saat mixing: RGB target `tr/tg/tb`, RGB sensor `mr/mg/mb`, error pompa `er/eg/eb`, pulsa pompa `ur/ug/ub` (ms), total nyala pompa `dr/dg/db` (ms), berat `wt` (g), jarak warna `err`, `phase` |

API Node-RED: `POST /api/order` → 200 ok, 400 invalid, 409 `busy` (mixer sedang jalan) atau
`duplicate` (QR sudah pernah diproses; scanner menawarkan kirim ulang). `POST /api/stop` → hentikan mixer.
`GET /api/status` → status + telemetry + hasil mixing (`result`) terakhir.

## Firmware ESP32-S3 (`esp32/ColorMixerPID`)

1. Order masuk → mixer mengaduk 2 detik, lalu **auto-kalibrasi putih**: rata-rata 20 bacaan sensor jadi acuan
   putih (255) untuk order itu. Wadah harus berisi **cat putih saja**. Kalau bacaannya terlalu gelap, terlalu
   terang, atau berwarna, order berhenti dengan error dan pompa tidak menyala. Setelah itu tiga kontroler PI independen (`piRed`, `piGreen`, `piBlue`) jalan.
   Tombol **Lanjutkan campuran** di scanner mengirim ulang order terakhir dengan `"cont": true`: ESP32 hanya
   mengaduk 2 detik lalu lanjut memakai acuan putih terakhir (tersimpan di flash). Isi wadah jangan diganti.
2. Tiap siklus, dihitung kombinasi cat merah/hijau/biru yang paling mendekatkan warna ke target, memakai tabel
   `ABSORB` (seberapa banyak tiap cat menurunkan R, G, B). Hasilnya jadi error tiap pompa; pompa yang tidak
   membuat warna lebih dekat error-nya 0.
   Error > toleransi (7) → pompa menyala satu pulsa 40–400 ms; error ≤ 7 → pompa diam.
   Pompa menyala bergantian dengan jeda 1.5 detik.
3. Ketiga error ≤ 7 lima kali berturut-turut → aduk akhir 3 detik → `done`.
4. Berat dipantau lewat HX711 selama mixing, hanya untuk monitoring (tidak menghentikan proses).

Semua kalibrasi ada di sketch, **bukan** di Node-RED: referensi putih (`WHITE_R/G/B`, pembanding auto-kalibrasi), load cell
(`calibration_factor`), dan tuning PI (`Kp`, `Ki`, `tolerance` per pompa). Load cell di-tare otomatis saat boot.

Kalau **ganti cat**, ukur ulang `ABSORB` di sketch: jalankan satu pompa dari cat putih, catat turunnya R, G, B,
lalu bagi dengan yang terbesar. Kalau toleransi berubah, sesuaikan `PI_TOLERANCE` di `web/scan.html` dan garis
toleransi di Grafana.

Board: **ESP32S3 Dev Module** (core 3.x). Library: PubSubClient, ArduinoJson 7, Adafruit TCS34725, HX711.
Pin: pompa merah/hijau/biru 4/7/6, mixer 17, I2C SDA 9 / SCL 8, HX711 DOUT 12 / SCK 11.

## Hasil mixing & alasan berhenti

Setiap mixer berhenti, scanner memunculkan pop-up berisi hasil dan alasannya; riwayatnya ada di Grafana (dihitung node
*Simpan status + alasan berhenti*):

| Hasil | Kapan |
|---|---|
| Berhasil | `done` dan jarak warna akhir ≤ 20 (`DIST_OK` di node tersebut) |
| Selesai, tapi warna belum sesuai | `done`, tapi jarak warna akhir > 20 |
| Dihentikan manual | perintah stop |
| Gagal | ESP32 melaporkan error, atau restart di tengah mixing |
| Koneksi terputus / tidak diketahui | ESP32 offline saat mixing; firmware tetap jalan walau MQTT putus |

**Warning pompa:** kalau satu pompa sudah menyala ≥ 5 kali dan ≥ 1 detik total tapi sumbangan warnanya < 3,
scanner menampilkan peringatan (cat habis, selang kosong/tersumbat, pompa macet). Mixing tidak dihentikan.
Batasnya `MIN_PULSES`, `MIN_DOSE_MS`, `MIN_EFFECT` di node *Telemetry -> Influx*. Untuk mencobanya di simulator,
ubah `DEAD` di node *Simulasi mixing*.

## Demo tanpa ESP32

Di Node-RED editor, buka tab **Simulator ESP32** → double-click tab → *Enabled* → Deploy.
Simulator membalas setiap order dengan status mixing → done → idle, lengkap dengan berat dan
telemetry PI, dan juga bereaksi ke tombol Stop. Matikan lagi saat ESP32 asli dipakai.

Tes manual dengan CLI:

```bash
docker exec colormix-mosquitto mosquitto_sub -t 'colormix/#' -v
docker exec colormix-mosquitto mosquitto_pub -r -t colormix/status -m '{"device":"esp32-mixer","state":"idle","progress":0}'
```

## Dashboard Grafana

Total order, order selesai, status ESP32, progress, **total berat**, RSSI WiFi; grafik PI per pompa
(error + garis toleransi, pulsa ms), RGB target vs sensor, riwayat berat, jarak warna; tabel hasil mixing + alasan berhenti; tabel order
terbaru, riwayat progress, dan R/G/B per order. Dashboard bisa diedit di UI.
Kalau mau permanen, export JSON-nya ke `grafana/provisioning/dashboards/colormix.json`.
