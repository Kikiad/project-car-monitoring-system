# Protokol Serial2 Binary Model A v4 — Telemetri Kendaraan dan Pemulihan Fault

**Tanggal:** 27 November 2026  
**Implementasi:** `OBD_GPS_ModelA_VehiclePVT_v4.ino`  
**Target:** Arduino Mega 2560 + NEO-M8N + MCP2515 (kristal 16 MHz)  
**Versi byte frame:** `0x04`  
**Status validasi:** pengujian struktur dan vektor CRC secara programatis; **belum diuji di perangkat keras**.

> Dokumentasi ini mendeskripsikan perilaku kode v4, bukan jaminan implementasi SAE J1979 pada setiap ECU. Versi 4 mempertahankan **panjang dan offset ketiga payload v3**; byte versi frame berubah dan bit status tambahan didefinisikan. Firmware penerima harus mengenali `version=0x04`.

## 1. Arsitektur, wiring, dan konfigurasi

```text
           UBX NAV-PVT                         Serial2 UART 115200 (8N1)
NEO-M8N --------------------> Mega 2560 --------------------------------> MCU2 / logger
  TX -> RX3 pin 15              |  TX2 pin 16 -> RX MCU2 (level shift jika 3.3V)
  RX <- TX3 pin 14              |
                               | SPI: CS=7, SCK=52, MOSI=51, MISO=50
                               v
                         MCP2515 <------------------> ECU CAN 11-bit 500 kbit/s

Serial0 USB 115200 untuk diagnostik, BUKAN protokol binary.
```

| Konstanta | Default | Penjelasan |
|---|---:|---|
| `GPS_BAUD` | 9600 | Baud pertama yang dicoba, diikuti 38400/115200 (tanpa mengubah baud di receiver) |
| `NAVIGATION_HZ` | 1 | Frekuensi NAV-PVT, 1 Hz; 5 Hz hanya bila konfigurasi dan beban UART memadai |
| `LINK_BAUD` | 115200 | Serial2, 8N1 |
| `REQUEST_MS` | 400 ms | Satu request PID bergantian; setiap PID ~2,8 detik |
| `SNAPSHOT_MS` | 1000 ms | GPS dan CAN dikirim masing-masing ~1 Hz |
| `STATUS_MS` | 5000 ms | Pengiriman status ~0,2 Hz |
| `MONITOR_MS` | 4000 ms | Cetak debug, dapat memblokir bila TX penuh |
| `GPS_FRESH_MS` | 3000 ms | Batas data PVT fresh |
| `CAN_FRESH_MS` | 5000 ms | Batas data ECU/PID fresh |
| `INIT_RETRY_MS` | 30000 ms | Jarak minimal inisialisasi ulang per subsistem |
| `GPS_WARNING_MS` | 10000 ms | Memicu status PVT missing (bit 10) |
| `GPS_PVT_LOST_MS` | 30000 ms | Memicu invalidasi dan reinitialisasi GPS |
| `GPS_BAUD_PROBE_TIMEOUT_MS` | 700 ms | Timeout per kandidat baud di `gnss.begin()` |
| `GPS_MAX_CONSECUTIVE_FAILURES` | 5 | Memicu jeda tambahan setelah gagal 5 kali |
| `CAN_MAX_CONSECUTIVE_FAILURES` | 5 | Serupa pada CAN |
| `GPS_RETRY_PAUSE_MS` | 120000 ms | Cooldown GPS setelah 5 kegagalan |
| `CAN_RETRY_PAUSE_MS` | 120000 ms | Cooldown CAN setelah 5 kegagalan |

**Batasan desain:** pemulihan _terjadwal_ **belum sepenuhnya nonblocking**, karena `gnss.begin()` dan fungsi konfigurasi GNSS dapat menunggu balasan modul. Saat pemulihan GPS berlangsung, pelayanan CAN dan Serial2 dapat tertunda sementara. Untuk operasi real-time yang ketat, gunakan state machine UART nonblocking atau MCU terpisah.

## 2. Format frame binary umum

```text
AA 55 | VERSION | TYPE | SEQ | LEN | TIMESTAMP_MS (4 LE) | PAYLOAD (LEN) | CRC16 (2 LE)
 0  1 |    2    |   3  |  4  |  5  |        6..9         |     10...     |  10+LEN
```

| Offset frame | Panjang | Data | Keterangan |
|---:|---:|---|---|
| 0 | 2 | `AA 55` | Sinkronisasi |
| 2 | 1 | `0x04` | Protocol version v4 |
| 3 | 1 | TYPE | `0x01` GPS, `0x02` CAN, `0x03` STATUS |
| 4 | 1 | SEQ | Bertambah setiap frame yang **berhasil diantrikan** untuk TX; rollover 255→0 |
| 5 | 1 | LEN | Hanya panjang payload |
| 6 | 4 | `uint32 LE` | `millis()` saat snapshot dijadwalkan, tidak selalu sama dengan waktu sampel PVT |
| 10 | LEN | bytes | Payload sesuai TYPE |
| `10+LEN` | 2 | `uint16 LE` | CRC16-CCITT-FALSE |

Total ukuran frame = **12 + LEN**. Multibyte selalu **little-endian** (kecuali request CAN OBD-II yang diproses terpisah). Data signed memakai representasi two's complement.

| TYPE | LEN | Total | Jadwal standar |
|---|---:|---:|---|
| GPS `0x01` | 44 | 56 byte | 1 per detik |
| CAN `0x02` | 27 | 39 byte | 1 per detik |
| STATUS `0x03` | 18 | 30 byte | 1 per 5 detik |

### CRC

CRC-16/CCITT-FALSE: polynomial `0x1021`, init `0xFFFF`, no reflection, XOR-out `0x0000`. Hitung dari **VERSION (offset 2) sampai payload terakhir**, tidak termasuk sinkronisasi atau CRC. Kirim CRC low byte dahulu.

```python
def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc

# crc16_ccitt_false(frame[2:-2]) == int.from_bytes(frame[-2:], "little")
```

## 3. TYPE `0x01`: GPS / Vehicle NAV-PVT (44 byte)

Semua offset pada bagian ini **relatif terhadap awal payload (frame offset 10)**.

| Offset | Ukuran | Tipe | Field | Interpretasi |
|---:|---:|---|---|---|
| 0 | 4 | `int32` | `lat` | derajat = raw / 1e7 |
| 4 | 4 | `int32` | `lon` | derajat = raw / 1e7 |
| 8 | 4 | `int32` | `altMm` | meter MSL = raw / 1000 |
| 12 | 4 | `int32` | `speedMmS` | km/jam = raw × 0.0036 |
| 16 | 2 | `uint16` | `year` | Tahun **WIB**, hasil konversi UTC+7 |
| 18 | 1 | `uint8` | `month` | Bulan WIB |
| 19 | 1 | `uint8` | `day` | Hari WIB |
| 20 | 1 | `uint8` | `hour` | Jam WIB |
| 21 | 1 | `uint8` | `minute` | Menit WIB |
| 22 | 1 | `uint8` | `second` | Detik WIB |
| 23 | 1 | `uint8` | `fixType` | Jenis solusi navigasi |
| 24 | 1 | `uint8` | `numSV` | Satelit digunakan dalam solusi |
| 25 | 4 | `uint32` | `hAccMm` | Estimasi akurasi horizontal, meter = raw/1000 |
| 29 | 4 | `uint32` | `vAccMm` | Estimasi akurasi vertikal, meter = raw/1000 |
| 33 | 4 | `int32` | `headingE5` | Arah gerak, derajat = raw/100000 |
| 37 | 4 | `uint32` | `speedAccMmS` | Estimasi akurasi kecepatan, km/jam = raw×0.0036 |
| 41 | 2 | `uint16` | `pDopCenti` | PDOP = raw/100 |
| 43 | 1 | `uint8` | `gpsFlags` | Mask bit validitas |

`gpsFlags`: bit 0 `0x01=PVT_FRESH`; bit 1 `0x02=POSITION_VALID`; bit 2 `0x04=DATETIME_VALID`; bit 3 `0x08=ACCURACY_AVAILABLE`; bit 4..7 reserved 0. Nilai position dan estimasi akurasi diisi **nol** jika posisi tidak valid. `fixType`, `numSV`, dan PDOP tersedia saat PVT fresh walaupun belum fix. Validitas UTC memerlukan flag dan rentang kalender; `second==60` diterima oleh sketch. Jangan menganggap `lat=0, lon=0` sebagai koordinat asli ketika bit 1 = 0.

| `fixType` | Arti | Catatan |
|---:|---|---|
| 0 | No fix | posisi tidak valid |
| 1 | Dead reckoning only | ditolak oleh mask validitas posisi v4 |
| 2 | 2D fix | tinggi kurang dapat dipercaya |
| 3 | 3D fix | kondisi umum yang diharapkan |
| 4 | GNSS+dead reckoning | dapat tersedia pada perangkat dengan dukungan DR |
| 5 | Time-only fix | bukan posisi kendaraan |

`gnssFixOK` juga harus `true` untuk mengaktifkan `POSITION_VALID`. `headingE5` adalah **course over ground**, bukan arah hadap bodi ketika berhenti. Program monitor menampilkan heading hanya pada kecepatan ≥500 mm/s. `hAcc`, `vAcc`, `speedAcc`, dan PDOP adalah estimasi/kualitas menurut receiver, **bukan pengukuran error aktual terhadap ground truth**. Gunakan threshold kualitas aplikasi sesuai uji lapangan.

Jika ingin 5 Hz, ubah `NAVIGATION_HZ=5`, atur baud UART modul (bukan hanya konstanta Mega) ke 38400, dan ubah jadwal pengiriman GPS secara terpisah menjadi 200 ms. **v4 default masih mengirim snapshot 1 Hz**, meskipun solusi GNSS dikonfigurasi 5 Hz.

## 4. TYPE `0x02`: CAN / PID OBD-II (27 byte)

Request dikirim sebagai CAN standard ID `0x7DF`, DLC 8, data `02 01 PID 00 00 00 00 00`. Respons diterima dari `0x7E8..0x7EF`, Mode `0x41`, hanya single-frame. Urutan satu request setiap 400 ms: `5E → 0C → 0D → 05 → 5C → A6 → 2F`.

| Offset | Ukuran | Tipe | Field | PID | Rumus |
|---:|---:|---|---|---|---|
| 0 | 2 | `u16` | `fuelRateRaw` | `5E` | liter/jam = raw × 0.05 |
| 2 | 2 | `u16` | `rpmRaw` | `0C` | rpm = raw / 4 |
| 4 | 1 | `u8` | `speedRaw` | `0D` | km/jam = raw |
| 5 | 1 | `u8` | `coolantRaw` | `05` | °C = raw - 40 |
| 6 | 1 | `u8` | `oilTempRaw` | `5C` | °C = raw - 40 |
| 7 | 4 | `u32` | `odometerRaw` | `A6` | km = raw / 10 (asumsi sketch) |
| 11 | 1 | `u8` | `fuelLevelRaw` | `2F` | % = raw × 100/255 |
| 12 | 1 | `u8` | `freshMask` | — | bit 0..6 mengikuti daftar PID |
| 13 | 2 | `u16` | `ageFuelRate` | `5E` | milidetik |
| 15 | 2 | `u16` | `ageRPM` | `0C` | milidetik |
| 17 | 2 | `u16` | `ageSpeed` | `0D` | milidetik |
| 19 | 2 | `u16` | `ageCoolant` | `05` | milidetik |
| 21 | 2 | `u16` | `ageOilTemp` | `5C` | milidetik |
| 23 | 2 | `u16` | `ageOdometer` | `A6` | milidetik |
| 25 | 2 | `u16` | `ageFuelLevel` | `2F` | milidetik |

`freshMask`: bit 0 FuelRate; 1 RPM; 2 speed; 3 coolant; 4 oil; 5 odometer; 6 fuel level; 7 reserved. Cache CAN raw lama **tidak dihapus saat data menjadi stale**, tetapi bit `freshMask` dihapus oleh fungsi validitas umur. Saat **inisialisasi ulang CAN**, mask dan timestamp PID sengaja dihapus sehingga cache lama tidak dapat ditandai fresh. Field umur `0xFFFF` artinya belum pernah terukur atau sudah ≥65535 ms. Jika umur 6000 ms tetapi mask=0, data juga stale.

**Peringatan PID A6:** skalanya `raw/10 km` berasal dari asumsi implementasi dan konfigurasi yang Anda gunakan; dukungan PID/format dapat berbeda antar ECU. Parser saat ini **tidak mendukung ISO-TP multi-frame** dan tidak mendeteksi respon negatif layanan `0x7F` secara khusus. Verifikasi terhadap dokumentasi kendaraan sebelum dipakai untuk pengukuran resmi.

## 5. TYPE `0x03`: STATUS (18 byte)

| Offset | Ukuran | Tipe | Field | Keterangan |
|---:|---:|---|---|---|
| 0 | 4 | `u32` | `uptimeMs` | waktu `millis()` saat paket dibuat |
| 4 | 2 | `u16` | `freeRam` | RAM bebas AVR menurut `freeRAM()` |
| 6 | 2 | `u16` | `statusFlags` | rincian berikut |
| 8 | 2 | `u16` | `canTxErrors` | jumlah error kirim MCP2515 modulo 65536 |
| 10 | 2 | `u16` | `canRxErrors` | jumlah error baca MCP2515 modulo 65536 |
| 12 | 2 | `u16` | `canOverflowCount` | event sampling RX overflow, bukan jumlah frame hilang eksak |
| 14 | 2 | `u16` | `uartDrops` | snapshot pending tertimpa sebelum terkirim |
| 16 | 2 | `u16` | `canRxCount` | jumlah balasan PID valid diterima modulo 65536 |

### Bit `statusFlags` v4

| Bit | Mask | Arti |
|---:|---:|---|
| 0 | `0x0001` | GPS configured |
| 1 | `0x0002` | PVT fresh, umur ≤3000 ms |
| 2 | `0x0004` | Posisi valid = PVT fresh + fixOK + fixType 2/3/4 |
| 3 | `0x0008` | Date/time fresh dan flag u-blox valid |
| 4 | `0x0010` | Estimasi akurasi tersedia untuk posisi valid |
| 5 | `0x0020` | CAN controller configured |
| 6 | `0x0040` | Baru-baru ini menerima respons CAN (< =5000 ms) |
| 7 | `0x0080` | MCP EFLG nonzero saat terakhir disampling |
| **8** | **`0x0100`** | **GPS fault / belum terkonfigurasi** |
| **9** | **`0x0200`** | **CAN fault / belum terkonfigurasi** |
| **10** | **`0x0400`** | **GPS configured tetapi PVT hilang ≥10 detik** |
| **11** | **`0x0800`** | **CAN configured namun tidak menerima balasan ECU terbaru** |
| 12–15 | `0xF000` | Reserved 0 |

Status berbeda dari kesalahan fisik: flag bit11 tidak membuktikan kerusakan CAN controller. ECU bisa tidak mendukung PID, tidak ada koneksi kendaraan, ID/bitrate salah, atau kendaraan sedang mati. Demikian pula GPS no fix di terowongan **bukan kehilangan komunikasi UART**, selama NAV-PVT masih masuk secara berkala.

### Status contoh (dengan kombinasi bit)

| Kondisi | Flag penting | Respons yang disarankan di MCU2 |
|---|---|---|
| Normal | configured+fresh+position valid+CAN responding | pakai data yang valid |
| GPS belum siap | bit 8=1, bit 1=0 | koordinat invalid; terus pakai CAN jika bit 5/6 valid |
| GPS kehilangan fix, PVT masih fresh | bit 0=1, bit 1=1, bit 2=0 | jangan gunakan koordinat baru, tidak perlu reset receiver |
| GPS PVT tidak masuk 10–29 s | bit 10=1 | laporkan GNSS data timeout; coba recovery pada 30 s |
| GPS PVT tidak masuk ≥30 s | bit 8=1 (setelah recovery detector) | inisialisasi ulang pada kesempatan terjadwal |
| CAN controller tidak init | bit 9=1 | gunakan GPS; CAN data invalid |
| ECU diam >5 s | bit 11=1, bit 6=0 | diagnostik jalur ECU; **jangan reset MCP2515 otomatis** |

## 6. Mekanisme startup dan recovery v4

### 6.1 Startup (tetap melanjutkan loop walau salah satu init gagal)

1. Inisialisasi Serial0 debug, Serial2 link.
2. `setupCAN()` memasang pin 53 sebagai output SPI dan melakukan `reset`, `setBitrate`, `setNormalMode`; hasil menentukan `canConfigured` dan `canLastError`.
3. `setupGPS()` mencoba `GPS_BAUD` dahulu, lalu 38400 dan 115200, **mengabaikan kandidat baud duplikat**. `gnss.begin(Serial3, 700)` untuk masing-masing; setelah ditemukan, set UBX-only, rate, auto PVT, dan minta nonaktif NAV-SAT.
4. Bila konfigurasi PVT sukses, `gpsConfigured=true` tetapi **`havePvt=false`** sampai ada paket NAV-PVT baru.
5. Simpan waktu percobaan terakhir untuk cooldown. `loop()` selalu berjalan dan status tetap dikirim meski ada inisialisasi gagal.

### 6.2 Saat `loop()` aktif

1. Selalu layani `readGPS()` dan `readCAN()` terlebih dahulu (jika subsistem configured).
2. `recoverSystems()` mendeteksi GNSS PVT timeout: bila 30 s setelah PVT terakhir (atau setelah siap, bila belum pernah PVT) tidak ada data, invalidasi cache PVT dan beri `gpsLastError=5`.
3. Jika GPS belum terkonfigurasi dan **minimal 30 detik sejak percobaan terakhir**, coba `setupGPS()` lagi (kecuali sedang cooldown 120 s).
4. Jika CAN belum terkonfigurasi dan **minimal 30 detik sejak percobaan terakhir**, coba `setupCAN()` lagi. **Tidak** mereset MCP2515 hanya karena tidak ada respons ECU.
5. Setelah lima kegagalan inisialisasi berturut-turut, tambahkan jeda 120 detik sebelum percobaan berikutnya.
6. Lanjutkan request CAN setiap 400 ms; jadwalkan data GPS/CAN per detik dan STATUS tiap 5 detik; pantau debug setiap 4 detik.

**Perlu diketahui:** pencetakan ke Serial0 dan perintah konfigurasi GNSS dapat memblokir sementara. Jadwal pengiriman merupakan best effort, bukan deadline hard-real-time.

### 6.3 Matriks kondisi dan mitigasi

| Gejala | Indikasi | Aksi otomatis | Aksi teknisi |
|---|---|---|---|
| GPS tidak terdeteksi | gpsError=1; bit8=1 | scan 9600/38400/115200 lagi setiap 30 s | cek TX GPS→RX3 15, GND, catu daya, GNSS UART speed |
| Pengaturan UBX gagal | gpsError=2; bit8=1 | retry terjadwal | cek library, noise UART, firmware receiver |
| Pengaturan nav rate gagal | gpsError=3 | retry | coba 1 Hz, cek kemampuan firmware |
| Auto NAV-PVT gagal | gpsError=4 | retry | cek parser/library, dukungan UBX |
| GPS PVT hilang ≥30 s | gpsError=5; bit8=1 | invalidasi data + reinit | cek blocking akibat CAN/Serial2, suplai/antenna, UART RX overflow |
| GPS no fix namun PVT fresh | bit1=1; bit2=0 | tidak reset GPS | pindah ke area langit terbuka, cek antena |
| CAN setBitrate gagal | canError=1; bit9=1 | retry 30 s | cek CS7, SPI, osilator 16MHz |
| CAN normal mode gagal | canError=2; bit9=1 | retry 30 s | cek modul MCP2515 |
| CAN ECU tidak jawab | bit11=1; bit5=1 | tidak reset CAN | periksa kendaraan, PID, bitrate, terminasi, ID |
| MCP RX overflow | error status bit7 dan overflowCount naik | clear overflow flag saat poll kesehatan | kurangi blocking / atur filter MCP2515 |
| Serial2 tidak ada penerima | TX lokal tetap berlanjut | tidak bisa mendeteksi tanpa ACK | pasang heartbeat/ACK dari MCU2 |

### 6.4 Arti penghitung dan kode error

**Local debug (Serial Monitor, tidak dikirim pada payload STATUS v4):**

- `gpsRetryCount` / `canRetryCount`: jumlah retry terjadwal **setelah startup**.
- `gpsInitFailures` / `canInitFailures`: jumlah upaya inisialisasi gagal, termasuk percobaan awal.
- `gpsStaleEvents`: jumlah timeout komunikasi NAV-PVT yang menyebabkan invalidasi GPS.
- `gpsLastError`: 0 OK, 1 tidak terdeteksi, 2 output UBX gagal, 3 set rate gagal, 4 auto PVT gagal, 5 NAV-PVT timeout.
- `canLastError`: 0 OK, 1 set bitrate gagal, 2 normal mode gagal.
- Variabel recovery counter bertipe 16-bit; **saturating** (berhenti di 65535) untuk sebagian counter. Mereka direset saat MCU restart.

Jika MCU2 perlu mengetahui detail kode error dan jumlah retry dari link Serial2, diperlukan perluasan payload STATUS atau paket diagnostik baru. Versi v4 sengaja hanya memanfaatkan bit STATUS kosong demi mempertahankan ukuran 18 byte.

## 7. Contoh frame uji terhitung CRC

Contoh berikut adalah **data sintetis**, tidak berasal dari kendaraan. Sequence `1`, timestamp `10000` ms, version `04`.

### GPS `0x01` (56 byte)

```text
AA 55 04 01 01 2C 10 27 00 00 1C 26 C7 FD 1C 69 C7 3D C0 D4 01 00 1B 41 00 00 EA 07 0B 1B 0F 1F 14 03 0F 3A 07 00 00 80 0C 00 00 28 70 85 00 5A 00 00 00 8E 00 0F 79 9A
```

Decode referensi: latitude -3.7280228, longitude 103.6478748, ketinggian 120 m, kecepatan ~60.00 km/h, WIB 2026-11-27 15:31:20, fix 3, 15 SV, hAcc 1.85 m, vAcc 3.20 m, heading 87.45°, sAcc 0.324 km/h, PDOP 1.42, flags 0x0F.

### CAN `0x02` (39 byte)

```text
AA 55 04 02 01 1B 10 27 00 00 FA 00 40 1F 3C 7D 82 78 74 13 00 BF 7F 64 00 C8 00 2C 01 90 01 F4 01 58 02 BC 02 A3 0C
```

Decode: FuelRate 12.50 L/h, RPM 2000, speed 60 km/h, coolant 85°C, oil 90°C, odometer 127500.0 km, fuel ~74.9%, mask 0x7F.

### STATUS `0x03` (30 byte)

```text
AA 55 04 03 01 12 10 27 00 00 10 27 00 00 80 0C 7F 00 00 00 00 00 00 00 00 00 32 00 34 0A
```

Decode: uptime 10000ms, freeRAM 3200B, flags 0x007F, 50 CAN responses, no TX/RX/overflow/drop error.

**Catatan:** ketika serial monitor dipakai untuk test, frame hex di atas **jangan** dikirim lewat `Serial2.print()` sebagai teks; UART binary harus menggunakan `Serial2.write()`.

## 8. Implementasi decoder MCU penerima

Pseudocode stream parser:

```text
1. Cari sinkronisasi AA 55 di stream byte.
2. Tunggu 8 byte header lanjutan (VER TYPE SEQ LEN TIMESTAMP).
3. Jika VER != 04, abaikan frame ini atau parser versi lama tersendiri.
4. Validasi TYPE dan LEN persis sesuai tabel tipe.
5. Tunggu LEN + 2 byte (payload dan CRC).
6. Hitung CRC16 CCITT-FALSE dari offset 2 hingga offset 10+LEN-1.
7. Bandingkan CRC u16 little-endian di akhir frame.
8. Jika CRC tidak cocok, lakukan resinkronisasi dengan mencari AA 55 berikutnya.
9. Decode field little-endian; periksa flags sebelum menggunakan nilai.
10. Pantau SEQ (rollover 8-bit) untuk mendeteksi gap frame.
```

Implementasi Python referensi:

```python
import struct

def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc

def parse_frame(frame: bytes):
    if len(frame) < 12 or frame[:2] != b"\xaa\x55":
        raise ValueError("Bad sync or short frame")
    version, kind, seq, length, tick = struct.unpack_from("<BBBBI", frame, 2)
    if version != 4 or kind not in (1, 2, 3):
        raise ValueError("Unsupported version/type")
    if length != {1:44, 2:27, 3:18}[kind] or len(frame) != length + 12:
        raise ValueError("Invalid length")
    stored_crc = struct.unpack_from("<H", frame, len(frame)-2)[0]
    computed_crc = crc16_ccitt_false(frame[2:-2])
    if computed_crc != stored_crc:
        raise ValueError("CRC mismatch")
    payload = frame[10:-2]
    if kind == 1:
        vals = struct.unpack("<iiiiHBBBBBBBIIiIHB", payload)
        return dict(type="GPS", seq=seq, timestamp_ms=tick,
                    lat=vals[0]/1e7, lon=vals[1]/1e7,
                    speed_kmh=vals[3]*0.0036, hAcc_m=vals[12]/1000,
                    vAcc_m=vals[13]/1000, heading_deg=vals[14]/1e5,
                    sAcc_kmh=vals[15]*0.0036, pDOP=vals[16]/100,
                    flags=vals[17])
    if kind == 2:
        header = struct.unpack_from("<HHBBBIBB", payload, 0)
        ages = struct.unpack_from("<7H", payload, 13)
        return dict(type="CAN", seq=seq, timestamp_ms=tick,
                    raw=header, ages_ms=ages)
    uptime, ram, flags, tx_err, rx_err, overflows, drops, can_rx = struct.unpack("<IHHHHHHH", payload)
    return dict(type="STATUS", seq=seq, timestamp_ms=tick,
                uptime_ms=uptime, free_ram=ram, flags=flags,
                can_tx_err=tx_err, can_rx_err=rx_err,
                can_overflows=overflows, uart_drops=drops, can_rx_count=can_rx)
```

**Saat mengolah GPS**, perhatikan `gpsFlags & 0x02` sebelum menggunakan lat/lon. Untuk CAN, gunakan `freshMask` sebelum mengolah raw setiap PID. Status CAN `ECU_RESPONDING` tidak memastikan *semua* PID didukung.

## 9. Migrasi v3 → v4 dan kompatibilitas

| Unsur | v3 | v4 |
|---|---|---|
| Header sync | `AA 55` | sama |
| VERSION byte | `03` | **`04`** |
| Payload GPS/CAN/STATUS | 44 / 27 / 18 | **tidak berubah** |
| GPS fields | vehicle PVT | **tidak berubah** |
| CAN PID | tujuh PID | **tidak berubah** |
| STATUS flags | bit 0–7 | tambah bit 8–11 |
| GPS init gagal | tetap gagal sampai reset | retry tiap 30 s + cooldown |
| GNSS PVT timeout | stale, tanpa reinit | invalidate + retry terjadwal |
| CAN init gagal | tetap gagal sampai reset | retry tiap 30 s + cooldown |
| ECU no response | no response | no response, **bukan** alasan reset CAN |
| GPS baud | fixed 9600 | deteksi 9600/38400/115200 |

MCU2 yang memvalidasi versi ketat akan menolak VERSION=04 sampai parser diperbarui. Decoder yang mengabaikan versi masih mungkin membaca layout v4, tetapi sebaiknya **wajib validasi version+CRC**. Bila ingin rollback cepat, kembali upload v3 pada Mega dan parser MCU2.

## 10. Prosedur uji dan penerimaan

1. **Cold boot normal:** GPS/ECU tersambung; pastikan data GPS fresh, fix valid, CAN responding, frame 01/02/03 dengan CRC benar.
2. **GPS dicabut sebelum startup:** GPS init error; CAN tetap meminta dan menerima PID; frame STATUS `bit8=1` dan GPS frame `bit1=0`.
3. **GPS dicolok kemudian:** setelah interval retry, GPS setup berhasil, tunggu PVT fresh, bit8 kembali nol.
4. **Antenna ditutup / masuk terowongan:** PVT mungkin masih fresh namun no fix; tidak boleh trigger reinit hanya karena fix invalid.
5. **UART GPS dilepas sesudah fix:** PVT stale setelah 3 s, warning setelah 10 s, invalidasi dan reinit setelah 30 s.
6. **MCP2515 tidak terpasang saat boot:** CAN fault bit9, GPS tetap fresh, CAN reinit tiap 30 s.
7. **ECU tidak merespons:** CAN configured tetap true, bit11=1; tidak boleh reset MCP hanya karena respon tidak ada.
8. **RX overflow:** jika `EFLG 0x40/0x80`, `canOverflowCount` naik; uji blocking di monitor atau konfigurasi filter SPI.
9. **Serial2 penerima tidak tersambung:** Mega tetap mengirim; tanpa ACK tidak mungkin mendeteksi status koneksi downstream.
10. **Rollover dan recovery:** simulasi `millis` mendekati overflow dalam unit test; cek pengurangan unsigned dan SEQ rollover.
11. **Seri gagal berkali-kali:** lima inisialisasi gagal beruntun mengaktifkan cooldown 120 s; tidak terjadi restart loop tanpa henti.
12. **Tes beban 5 Hz (opsional):** konfigurasikan GNSS UART+rate benar; monitor PVT fresh, drop, CAN overflow; default snapshot tetap 1 Hz.

### Kriteria minimum lulus

- Semua tipe frame mempunyai LEN dan CRC valid; timestamp dan counter bertambah wajar.
- Tidak ada koordinat yang dipakai penerima ketika `POSITION_VALID=0`.
- GPS yang gagal tidak memutus pengiriman CAN yang sehat dan sebaliknya, kecuali jeda singkat selama panggilan GNSS blocking.
- Gagal init tidak menyebabkan loop retry terus-menerus setiap iterasi.
- Decoder mengabaikan field stale walaupun raw berisi nilai lama.
- `uartDrops` dan `canOverflowCount` tidak terus meningkat dalam beban normal.

## 11. Keterbatasan dan pengembangan lanjutan

- **Pemulihan ini best-effort**, bukan state machine nonblocking murni; GNSS library setup mungkin memblokir beberapa detik.
- Tidak ada watchdog di v4. Menambah watchdog membutuhkan audit semua blocking interval agar tidak menyebabkan restart loop.
- CAN belum menerapkan hardware ID masks/filters yang spesifik dan belum ada recovery khusus CAN bus-off; `canOverflowCount` memberi indikator keterlambatan pembacaan.
- Tidak ada handshake/ACK Serial2. `binarySent` hanya mencatat enqueue di TX lokal, bukan bukti MCU penerima menerima.
- Pengukuran akurasi GPS yang dipublikasikan receiver bukan verifikasi akurasi lapangan.
- Heading rendah kecepatan tidak stabil; jangan dipakai sebagai heading bodi kendaraan saat parkir.
- Tidak ada reassembly ISO-TP multi-frame; dukungan PID A6 harus diverifikasi pada ECU konkret.
- Recovery tidak melakukan power-cycle GNSS secara fisik, hanya reinitialisasi konfigurasi serial/modul.
- Perhitungan timestamp paket menggunakan waktu penjadwalan snapshot dan bukan waktu pasti akuisisi PVT.

## 12. Checklist sebelum dipasang pada kendaraan

- [ ] Arduino Mega dan GNSS mempunyai ground bersama; level UART RX GNSS sesuai catu daya modul.
- [ ] MCP2515 benar-benar kristal 16 MHz, CAN bus 500 kbit/s, terminasi benar.
- [ ] Konfigurasi baud yang ditemukan benar, GNSS NAV-PVT periodik, NAV-SAT bukan persyaratan.
- [ ] CAN PID benar-benar didukung kendaraan; PID yang tidak didukung tetap diberi freshMask=0.
- [ ] MCU2 menerima versi `04`, memvalidasi LEN dan CRC serta status faults.
- [ ] Skenario unplug/replug GPS/MCP2515 telah diuji pada bench tanpa kendaraan bergerak.
- [ ] Laporan serial menunjukkan nilai `gpsRetryCount` dan `canRetryCount` saat retry.
- [ ] Penggunaan CPU / RAM / buffer diuji dalam beberapa jam dengan logging aktif.

---

Dokumen ini menjadi **kontrak protokol** untuk versi v4; versi selanjutnya harus memperbarui VERSION jika mengubah payload atau makna field.
