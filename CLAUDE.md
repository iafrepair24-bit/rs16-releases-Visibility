# RS16 — aturan proyek

## PENGUKURAN WAKTU DIKUNCI (perintah pemilik, 20 Nov 2026)

Cara pengukuran waktu RS16 sudah dinyatakan bagus oleh pemilik dan **tidak boleh diubah**,
di versi mana pun, kecuali pemilik sendiri memerintahkan perubahan pada bagian ini secara eksplisit.
Permintaan lain (tampilan, menu, tombol, font, history, IMU, dll.) BUKAN izin untuk menyentuh bagian ini.
Versi acuan: `RS16_V36_8/RS16_V36_8.ino` di commit `f10f59a` (branch `esp32-devkit-test`).
Kode sekarang ada di `RS16_V36_9/RS16_V36_9.ino` (V36.9 = V36.8 + koneksi aplikasi); isi fungsi yang dikunci harus tetap sama dengan acuan.

Yang dikunci (nama fungsi/konstanta, ditandai `[DIKUNCI]` di kode):

- Waktu dari GPS: `gpsTowDeltaMsV30()`, `gpsTowInterpolateV30()` (iTOW u-blox, interpolasi linier antar sampel).
- Penerimaan data: `handleUbxPacketV30()` bagian NAV-PVT dan `gpsOnPvtSampleV40()` — SETIAP paket NAV-PVT
  langsung diproses mesin drag/circuit/logger (tidak boleh kembali ke "sekali per loop").
- Mesin drag: `serviceDragV31()` seluruhnya —
  - jarak = integrasi trapesium kecepatan Doppler (deadband 0,5 km/h), sampel dengan jeda >= 500 ms membatalkan run;
  - start: rollout ON = saat jarak 0,3048 m (1 ft) diinterpolasi; rollout OFF = saat kecepatan melewati 1 km/h diinterpolasi;
  - sebelum timing mulai, kecepatan < 1 km/h membuang jarak pra-start seketika; start hanya dari kondisi diam;
  - checkpoint & finish (jarak atau kecepatan) diinterpolasi di antara dua sampel GPS;
  - berhenti di tengah run: `DRAG_STOP_DISCARD_MS_V40` = 500 ms (dibuang), `DRAG_STOP_SAVE_MS_V40` = 2000 ms (disimpan STOP).
- `finishDragV31()` (perhitungan `totalMs`), `dragSavePartialV37()`.
- Target: `dragFinishDistanceV31()` (1/4 mile 402,336 m, 1/8 mile 201,168 m), `dragTargetsV31()`, `dragFinishSpeedV31()`.
- Run baru dari layar FINISH: logika gerak 2 sampel + putar ulang sampel diam di `serviceDragFinishFreezeV36()`.
- Circuit: perhitungan lap di `serviceCircuitV31()` (interpolasi lintasan garis, lap minimal 10 s, lap 1 dari lintasan pertama).
- Rate GPS: `configureGnssRateMsgsV36()` + `gnssPickRateV40()` (0,04 s / 0,06 s, turun otomatis ke 0,06 s kalau modul tidak sanggup).
  Perubahan resmi 24 Nov 2026 (perintah pemilik "berikan pilihan 15hz 0,06 dan 25hz 0,04", V36.9.8): rate dipilih di menu
  GNSS UPDATE RATE, isi `gnssPickRateV40()` yang sekarang menjadi acuan:
  `static void gnssPickRateV40(){ gnssMeasAutoV40 = gnssUpdateRateIdxV36 ? 40 : 60; gnssRateFellBackV40 = false; }`
  (fungsi terkunci lain tetap harus identik dengan f10f59a).
- Perubahan resmi 28 Nov 2026 (perintah pemilik: "buat 2 pilihan 15 hz 0,06 dan 25hz 0,04 ... 0,04 sama dengan qstarz",
  "hapus coding mode lama pada perhitungan jarak", rollout RaceBox & Qstarz selalu ON), V36.9.16, di `serviceDragV31()`:
  - 15 HZ (0,06 s) = gaya RaceBox = V36.8: stopwatch mulai saat jarak 1 ft (diinterpolasi). Tidak berubah.
  - 25 HZ (0,04 s) = gaya Qstarz: stopwatch mulai di sampel diam 0 km/h terakhir sebelum gerak (`dragQzStartTowV52`,
    maks 1,5 s sebelum gerak terdeteksi); jarak & checkpoint tetap dihitung dari titik 1 ft -> waktu 1 ft pertama ikut terhitung.
  - Penyimpanan posisi sebelumnya `prevLat/prevLon` (tidak dipakai menghitung jarak) dihapus dari mesin drag & `DragRuntimeV31`.
  Isi `serviceDragV31()` V36.9.16 menjadi acuan baru (fungsi terkunci lain tetap identik dengan f10f59a).
- Aturan BERHENTI dikonfirmasi pemilik 28 Nov 2026, V36.9.18 ("meskipun berhenti sebelum finis jika sudah melewati jarak
  paling awal lalu berhenti hingga speed 0 data tersimpan, yang tidak tersimpan jika belum melewati sama sekali"):
  belum lewat checkpoint pertama + diam >= 500 ms = dibuang, auto 0; sudah lewat checkpoint pertama + diam (0 km/h) >= 2000 ms
  = disimpan (STOP, LAST). Ini sama dengan V36.9.16 (aturan V36.9.17 "hanya simpan kalau finish" dibatalkan pemilik).
  Isi `serviceDragV31()` V36.9.18 (= V36.9.16) menjadi acuan dan DIKUNCI bersama pilihan rate 15 HZ (0,06 s, gaya RaceBox) /
  25 HZ (0,04 s, gaya Qstarz) di atas (fungsi terkunci lain tetap identik dengan f10f59a).
- Perubahan resmi 2 Des 2026 (perintah pemilik "kerjakan sudah yang dikunci diperbaiki agar bisa akurat kayak racebox yang 0,06",
  setelah tes banding: run 1 RS16 +2,9 s karena motor maju pelan dulu, run start bersih selisih <= 0,04 s), V36.9.69, di
  `serviceDragV31()` KHUSUS 15 HZ (0,06 s): sebelum checkpoint 1, motor yang sudah jalan lalu melambat lagi (turun >= 1 km/h dari
  puncaknya dan <= 6 km/h) -> titik start pindah ke situ (`dragRearmStillV37`) dan ikut terus selama masih pelan (<= kecepatan paling
  pelan + 0,5 km/h) sampai benar-benar digas; rollout 1 ft, jarak & waktu dihitung ulang dari titik itu. Percobaan yang dipindah lalu
  diam >= 0,5 s = hasil terakhir tampil lagi (`dragShowRestoreV40`, sama seperti STOP sebelum checkpoint 1). Start bersih dari diam
  dan 25 HZ tidak berubah (dites simulasi: identik). Isi `serviceDragV31()` V36.9.69 menjadi acuan baru dan DIKUNCI.
- Perubahan resmi 15 Des 2026 (perintah pemilik "pada mode drag otomatis lurus kecuali circuit", "kerjakan pada 0,06 aturan
  seperti ini, untuk 0,04 lebih berat 0,2 second dari 0,06"), V36.9.78, di `serviceDragV31()`:
  - Jarak DRAG = GARIS LURUS dari titik start (posisi sampel sebelum gerak, `dragLineAnchorV80`/`dragLineDistV80`, WGS84,
    tidak pernah turun), seperti RaceBox. Rollout 1 ft & checkpoint/finish memakai jarak ini (diinterpolasi). Gerak tetap
    dideteksi dari kecepatan Doppler (>= 1 km/h dari diam), aturan STOP & aturan jalan pelan V36.9.69 tetap.
    Dites dengan CSV RaceBox 08-12-2026 RUN 2: 3,173/17,050/32,482/40,542 vs RaceBox 3,173/17,049/32,481/40,541.
  - Posisi 8 sampel terakhir disimpan per iTOW (`dragPosPushV80` di awal `serviceDragV31`) karena run baru dari layar FINISH
    memutar ulang sampel lama ([DIKUNCI] `serviceDragFinishFreezeV36` tidak diubah).
  - 25 HZ (0,04 s) = aturan 15 HZ + 0,2 s (`DRAG_25HZ_EXTRA_MS_V80`, stopwatch mulai 200 ms sebelum titik 1 ft); gaya Qstarz
    V36.9.16 (`dragQzStartTowV52`) dihapus. CIRCUIT tetap jarak sepanjang jalan.
  Isi `serviceDragV31()` V36.9.78 menjadi acuan baru dan DIKUNCI (fungsi terkunci lain tetap identik dengan f10f59a).
- Perubahan resmi 15 Des 2026 (pemilik memilih "E": run palsu saat alat diam), V36.9.80, di `serviceDragV31()`: titik start
  (1 ft, atau 1 km/h kalau rollout OFF) dihitung seperti V36.9.78 lalu DITAHAN sebagai calon (`dragPendV82`/`dragPendTowV82`);
  timer resmi jalan saat `dragMoveConfirmV82()` = IMU merasakan gerak dalam 1,5 s terakhir (`imuMotionUpdateV82()` di
  `serviceImuV31`: akselerasi/gyro low-pass 0,2 s vs dasar diam 2 s, > 0,06 g atau > 8 dps, tidak tergantung arah pasang);
  waktu start = calon (hasil tidak berubah walau IMU telat). 2 s setelah calon tanpa gerak IMU = derau GPS, dibuang (kembali diam).
  IMU tidak terbaca -> cadangan: sAcc <= 1 km/h & satelit (numSV) >= 6. Riwayat posisi jadi 32 sampel.
  Dites simulasi CSV RaceBox RUN 2: IMU gerak/telat/tanpa IMU = 3,173/17,050/32,482/40,542; IMU diam = tidak start.
  Pilihan D (buang lonjakan kecepatan di tengah run) TIDAK dikerjakan. Isi `serviceDragV31()` V36.9.80 menjadi acuan baru dan DIKUNCI.

Riwayat pengecualian:
- 24 Nov 2026 — mode cari satelit 1 Hz (`serviceGpsSearchModeV40()`) sempat diizinkan, lalu DICABUT pemilik di hari yang sama
  ("kembalikan mode pencarian GPS satelit ke versi 36.8"). Sejak V36.9.7 pencarian satelit = V36.8 acuan: tidak ada mode 1 Hz
  dan tidak ada kirim-balik data satelit (MGA-DBD, commit 91b725a). Fungsi GPS/GNSS harus sama dengan f10f59a,
  kecuali penyadap `gpsUbxTapV40()` di `parseUbxByteV30()` (hanya mengirim baris "RS,..." ke aplikasi, V36.9).
- 30 Nov 2026 — perintah pemilik "kalau sudah dapat racebox gak pernah melepas lagi" (V36.9.36): `serviceGpsReadyLatchV35()`
  langsung READY begitu 3D fix nyata (>= 4 sat, tanpa tunggu 0,6 s) dan READY tidak dilepas lagi sampai alat mati / cold start.
  Fungsi GPS/GNSS lain tetap sama dengan f10f59a.
  V36.9.72 (perintah pemilik 6 Des 2026): ikon satelit `drawSatIconV36()` (tampilan saja) -- belum READY = hanya silang merah,
  READY = langsung bar biru (satelit dipakai, min 1 bar) dan tidak kembali ke silang (ikut kunci READY).
  V36.9.85 (perintah pemilik "A&C", seperti RaceBox, tampilan saja): ikon READY = 3 bar menurut akurasi hAcc (> 5 m 1, 2-5 m 2,
  < 2 m 3); layar satelit: modul fix 3D sah = AKURASI (hAcc) + DOP, belum fix = NO FIX merah. Cara kunci READY tidak berubah.
  V36.9.86 (perintah pemilik; ikon diperbaiki V36.9.87: baru hidup = silang merah, jam GPS muncul = 3 bar kosong, READY = terisi biru); layar satelit
  belum fix = SEARCHING biru. Menu DRAG/CIRCUIT/LOGGER & SETUP bisa dibuka sebelum READY; START (DRAG setup/READY, CIRCUIT setup/standby,
  LOGGER) sebelum READY = notif "SATELIT NO FIX" 2 s (`startNeedGpsV86()`), tidak mulai. READY = bunyi tit + bar biru terisi.
- 15 Des 2026 -- perintah pemilik "kerjakan simpan satelit" ("gak perlu micro sd, windbond itu sudah cukup"; "cara menghitung jarak
  jangan dirubah"), V36.9.88: MGA-DBD (seperti commit 91b725a) dipasang lagi, disimpan di IC flash Winbond (HFS) `/g/dbd.bin`:
  `gpsUbxTapV40()` menyadap NAV-PVT (posisi terakhir 3D) & MGA-DBD; `serviceGpsDbdV40()` minta & simpan setelah terkunci 2 menit,
  lalu tiap 10 menit (tidak saat RUNNING); `gpsDbdSaveNowV40()` saat POWER OFF; `gpsConfigureFoundV40()` -> kirim balik posisi
  (MGA-INI-POS_LLH 50 km) + database; COLD START (`gnssColdStartV36`) membuang file. Mesin [DIKUNCI] & mode pencarian tidak berubah.
- 7 Des 2026 -- perintah pemilik "kerjakan" (GPS hidup/berkedip tapi layar "CHECK GPS UART"), V36.9.76:
  `serviceGpsRecoveryV32()` mencari ulang modul (`gpsScanBeginV40(0)`) kalau tidak ada byte >= 5 s, atau kalau ada byte
  tapi NAV-PVT tetap tidak ada setelah setelan rate dikirim ulang 1x (dulu: "background scan disabled", tidak pernah
  dicari lagi). Daftar baud pencarian (`GPS_SCAN_BAUD_V40`, `detectAndConfigureGpsV32`) + 460800 & 921600.
  Belum dikerjakan (ditawarkan): ganti baud versi CFG-VALSET untuk chip M10 di `setGpsPort115200V32()`.
  Fungsi GPS/GNSS lain tetap sama dengan f10f59a.

Kalau ada perubahan lain yang terpaksa menyentuh fungsi di atas, BERHENTI dan tanya pemilik dulu.
Setelah setiap perubahan, pastikan isi fungsi-fungsi di atas identik dengan commit `f10f59a`
(bandingkan isi tiap fungsi di `RS16_V36_9/RS16_V36_9.ino` dengan `git show f10f59a:RS16_V36_8/RS16_V36_8.ino`).

## Lain-lain

- Bahasa komunikasi dengan pemilik: Indonesia. "Kerjakan" = perintah untuk melaksanakan.
- Setiap mengubah kode, hapus kode yang digantikan agar tidak menumpuk, KECUALI kode yang dikunci (perintah pemilik 28 Nov 2026).
- Kerjakan HANYA yang diperintahkan pemilik; jangan mengubah bagian lain yang tidak diperintahkan (perintah pemilik 30 Nov 2026:
  "kalo saya perintahkan apapun itu jangan otak atik yang tidak saya perintahkan"). Usulan tambahan cukup ditawarkan, tidak dikerjakan.
- Jangan ubah logo dan bitmap menu utama.
  (23 Des 2026, pilihan pemilik, V36.9.103: nama produk di ALAT = "RS16 RACING SPEED - LAP TIMER & DATA LOGGER" -- pembuka 2 pita
  (RACING SPEED biru atas, LAP TIMER & DATA LOGGER putih bawah), SYSTEM INFO & SEE YOU NEXT TIME 2 baris. Aplikasi ikut (perintah
  pemilik "dan aplikasi sinkronkan"): 1.3.17 + firmware V36.9.104 -- layar Info & tulisan 2 baris di bawah logo video overlay.)
  (30 Nov 2026, pilihan pemilik: nama produk "RS16 RACING SPEED - DATA TIMER" -- juga di SYSTEM INFO, aplikasi, video overlay.
  Pembuka alat V36.9.45 `animOpeningV62()`: tulisan lama di gambar logo dibuang saat tampil (data `RS16_OPENING_RLE` tetap),
  diganti tulisan font Orbitron Black 9 px tajam (V36.9.46; huruf 6 px dari logo = pecah/blur) di atas pita miring biru/putih, garis neon,
  bendera balap kotak-kotak, beranimasi +-0,6 s. Animasi grafik (V36.9.42) tidak disukai pemilik.)
  (25 Nov 2026, perintah pemilik: tulisan menu utama diperbesar lewat `drawMenuLabelsV45()` yang menimpa pita tulisan
  saat digambar; data bitmap `RS16_MENU_RLE`, ikon & logo tetap tidak diubah.)
  (25 Nov 2026, V36.9.11, pilihan pemilik: menu utama premium "Carbon & Chrome", `drawMenuLuxV47()` mengganti
  piksel hitam latar di framebuffer; bitmap/ikon/logo tetap. Batasi warna: framebuffer berpalet 256 warna.)
- Hardware: PCB V2 100x55 (ESP32-WROOM-32). IMU U8 = LSM6 (footprint ICM-42688 LGA-14, pin kompatibel).
  Chip U8 pemilik = LSM6DS3 (WHO 0x69, 16 Des 2026: menjawab I2C 0x6B, SPI FF). Gerber: kaki 1 SDO -> IO19 (ESP32 kaki 31, R33,
  flash U7 kaki 2, microSD kaki 7, JP2 ke SDO LCD), kaki 12 CS -> IO5 (ESP32 kaki 29, R16 pull-up), 13 SCK -> IO18, 14 SDI -> IO23,
  kaki 2/3/6/7/9/10/11 GND, 5/8 3V3; U8 di sisi bawah PCB.
  V36.9.96/97 (perintah pemilik): diagnosa SENSOR INFO -- I2C menampilkan alamat yang menjawab + isi reg walau chip belum dikenal;
  tes jalur otomatis: CS (GPIO5 LOW -> chip harus berhenti menjawab I2C) & SDO (GPIO19 ditarik -> alamat 0x6B/0x6A harus pindah),
  hasil "CS OK/PUTUS  SDO OK/PUTUS". Dukungan QMI8658 (V36.9.96) dihapus di V36.9.97.
  V36.9.98 (perintah pemilik "kerjakan"; tes: CS OK, SDO OK, SPI tetap FF): saat CS HIGH LSM6 juga mendengar I2C di kaki SCK/MOSI,
  lalu lintas LCD bisa menulis register acak (mis. CTRL3_C SIM = SPI 3 kabel). `imuLsmI2cRescueV97()` lewat I2C: BOOT + SW_RESET +
  CTRL4_C I2C_disable lalu SPI dicek lagi -- `initImuV31(true)` saat nyala, diagnosa, coba ulang di luar pengukuran (retry 2 s tidak).
  Daya lewat IP5306 (tanpa latch, tanpa sinyal deteksi charger ke ESP32). Sejak V36.9.20 (perintah pemilik 28 Nov 2026):
  colok charger saat alat mati = alat tidak hidup sendiri. V36.9.23 (perintah pemilik 29 Nov 2026, "seperti alat normal"):
  NYALA hanya dengan menahan POWER (`sleepAgainV53()`: boot POWERON/BROWNOUT/DEEPSLEEP tanpa POWER ditahan -> `deepSleepNowV53()`),
  MATI hanya dengan POWER (tahan 2 s -> YES). V36.9.89 (perintah pemilik 15 Des 2026): POWER singkat tidak apa-apa (mode layar mati
  dihapus karena menguras baterai); popup YES/NO baru (pilihan aktif biru) & layar POWER OFF baru (simbol power + bar proses).
  Layar mati bertuliskan "SEE YOU NEXT TIME" (V36.9.91). V36.9.92 (perintah pemilik "kalo dicharger ya tetap charger ... cari solusi
  selain hardware" -> "kerjakan"): MATI RINGAN -- setelah YES / AUTO SHUTDOWN ESP32 deep sleep + bangun timer tiap 10 s
  (`softOffKeepV92()`: radio WiFi STA + scan aktif 0,8 s = beban +-120 mA; V36.9.99 diperkuat dari 20 s / 0,3 s, pilihan pemilik "A") supaya IP5306 tidak memutus listrik; charger = tetap tidur, tahan
  POWER = nyala tanpa kedip. GPS tidur cadangan `gpsBackupV92()` (UBX-RXM-PMREQ, pin TX dikunci HIGH, `gpsUnholdV92()` saat nyala).
  BROWNOUT tanpa POWER & BATTERY CRITICAL = deep sleep tanpa penjaga (mati total). V36.9.91 "POWERON langsung nyala" dibatalkan.
  V36.9.95 (pilihan pemilik "A": jalur tombol POWER -> KEY IP5306 diputus di PCB, karena tekan 2x = IP5306 memutus listrik):
  boot POWERON tanpa POWER (charger dari mati total) = `detectAndConfigureGpsV32()` + `gpsBackupV92()` lalu MATI RINGAN.
  Restart software / OTA normal. SYSTEM INFO baris 1 = alasan boot (diagnosa).
  18 Des 2026: kaki 5 (KEY) IP5306 disambung LAGI oleh pemilik (dites: tekan 2x tidak mematikan). PCB pemilik sekarang:
  R6 473 (47k) + R7 103 (10k) = 3V3 +-3,42 V, R37 39R, R38 103 (10k, kilat putih hilang).
  V36.9.100 (perintah pemilik "revisi firmware"): cabut charger saat menyala = restart BROWNOUT/POWERON tanpa POWER -> kalau NVS
  "on" (alat sedang menyala) & baterai > 3,5 V = langsung menyala lagi ke menu tanpa opening (`powerResumeV100`, maks 3x
  berturut-turut, "rsm" dinolkan setelah 20 s); `deepSleepNowV53` menulis "on" = false.
  V36.9.101 (perintah pemilik "kerjakan"): MATI RINGAN (`softOffKeepV92`, bangun tiap 10 s + beban WiFi) DIHAPUS karena KEY
  tersambung lagi -- YES / AUTO SHUTDOWN / BATTERY CRITICAL / boot tanpa POWER = deep sleep tanpa penjaga + `gpsBackupV92()`,
  IP5306 memutus listrik sendiri (+-32 s) = MATI TOTAL; tahan POWER = nyala (IP5306 dibangunkan lewat KEY).
  Cabut charger saat menyala = listrik putus sesaat (ESP32 restart POWERON, layar kedip lalu menu lewat V36.9.100); perbaikan
  yang disarankan: elko 1000 uF / 10 V di 5V-GND dekat VOUT IP5306. V36.9.102 (detektor brownout dimatikan) tidak menolong
  (bukan brownout) -> dibatalkan, firmware dipakai = V36.9.101 (pilihan pemilik); V36.9.103/104 = V36.9.101 + nama produk baru (+ aplikasi 1.3.17 tertanam).
  WiFi (V36.9.27, perintah pemilik): status terakhir diingat di NVS "wifi" -- ON tetap ON setelah mati-hidup/restart
  (`wifiRememberV55()`; power off tidak mengubahnya). Layar APPLICATION = kartu berikon `drawApplicationMenuV31()`.
  Kilat putih saat nyala dari mati total = GPIO14 terangkat saat bootloader; perbaikan PCB: R38 100k -> 10k.
  Ikon baterai `drawBatteryIconV93()`: bar seperti semula (V36.9.95, perintah pemilik "kembalikan saja cukup petir jika cas";
  angka persen V36.9.93/94 dihapus) + petir BIRU (pemilik: warna hanya putih & biru) saat dicas = PERKIRAAN `batteryChargingV93` (tegangan naik >= 80 mV dalam
  +-4 s = dicolok, turun >= 80 mV = dicabut).
- ROAD RACE / CIRCUIT (V36.9.54, perintah pemilik 1 Des 2026), semua di LUAR `serviceCircuitV31()` [DIKUNCI, tidak diubah;
  finish = garis start yang sama, pilihan pemilik]: TRACK "MANUAL START" (OK di standby = garis start di posisi itu, arah dari
  jalan pertama >= 5 km/h, lap 1 dari mulai bergerak), SETUP "TARGET LAPS" (OFF/1..30, NVS "clap", final lap = selesai otomatis
  + simpan), berhenti 0 km/h >= 3 s setelah bergerak = sesi ditutup (>= 1 lap disimpan, 0 lap dibuang), auto start tetap ON
  (FINISH -> diam -> jalan = sesi baru), selisih lap vs lap sebelumnya di layar RUNNING. Kode: `serviceRoadRaceV65()`.
  V36.9.55 (perintah pemilik): layar RUNNING = peta sirkuit besar hampir layar penuh (utara atas, skala X/Y sama) + waktu di bawah
  (LAP, waktu lap, LAST, BEST, speed, selisih, sektor). Jalur lap 1 disimpan tiap 2,5 m (satuan 0,25 m, maks 500 titik), dikunci
  setelah putaran gambar dan dipakai lagi selama garis start sama (< 5 m); garis S/F kotak-kotak tegak lurus arah balap, titik posisi live.
  V36.9.56 (perintah pemilik "saat gambar sirkuit jangan masuk laps"; sejak V36.9.60 kecuali AUTO TRACK): putaran MENGGAMBAR (dari garis start sampai kembali ke garis)
  TIDAK dihitung lap; lap 1 mulai saat lewat garis setelah peta jadi (dijaga lewat circuitFirstCrossV40 di serviceRoadRaceV65).
  V36.9.57 (perintah pemilik): peta yang selesai digambar DISIMPAN di IC flash (/tm.bin, `trackMapSaveV67/LoadV67`) -> "SIRKUIT
  TERSIMPAN - READY LAPS"; setelah alat mati peta dimuat lagi kalau garis start sama (< 5 m). Keluar jauh dari sirkuit (> 50 m dari
  peta selama >= 1 s) = lap yang berjalan TIDAK dicatat ("DI LUAR SIRKUIT"); masuk lagi (< 25 m) = READY LAPS, lap dihitung & dicatat
  mulai lewat garis start (lewat circuitFirstCrossV40, serviceCircuitV31 tetap).
  V36.9.58 (perintah pemilik "tebal kayak yg diaplikasi"): lintasan peta digambar tebal `thickSegV68()` (bayangan 9 px + garis putih 5 px,
  sambungan bulat), bendera S/F 33x9 px, titik posisi r 8.
  V36.9.59 (pilihan pemilik "warna sesuai speed"): warna garis = `spdColorV68()` sama dengan spdColor() aplikasi (biru pelan -> hijau ->
  kuning -> merah cepat, min/max putaran gambar, 16 tingkat). Kecepatan tiap titik `trackPathSV68` ikut disimpan di /tm.bin
  (magic RM17; file lama RM16 tetap terbaca = garis putih).
  V36.9.60 (perintah pemilik "pakai auto langsung masuk laps", latihan tidak sempat putaran gambar): TRACK AUTO TRACK (mode 0) =
  lap 1 DIHITUNG & dicatat sambil menggambar; peta dikunci + disimpan saat lap itu selesai. MANUAL START / LAST / NEW tetap aturan V36.9.56.
  V36.9.61 (video tes pemilik: AUTO memakai garis lama di tempat lain -> "MENUJU GARIS START", tidak ada lap): di STANDBY, AUTO TRACK
  memakai garis tersimpan hanya kalau peta tersimpan ada & motor <= 50 m dari lintasannya; selain itu garis baru di titik mulai jalan.
  LAST TRACK tetap selalu garis lama. Lap hanya terhitung kalau lewat garis searah (rute bolak-balik di jalan lurus = tidak ada lap).
  V36.9.62 (cek total circuit, perintah pemilik "pastikan fungsi bukan hanya pajangan"): popup LAP (1,5 s, "BEST LAP!") & SEKTOR
  (1,2 s, ikut SECTOR POPUP) kini digambar; AUTO LAP OFF = LAP MANUAL `circManualLapV69()` (OK saat lewat garis, di luar fungsi
  dikunci, waktu = sampel GPS saat OK); kotak CIRCUIT READY: LAP & LAST = sesi terakhir, BEST = "cbest"; bug standby menghapus
  circDrawFromLineV67 setelah OK MANUAL START (butuh 2 putaran) diperbaiki. Catatan: SAVED TRACK 1 = LAST TRACK (1 slot);
  SECTOR 33%/66% hanya info (batas sektor ada di serviceCircuitV31 [DIKUNCI]).
  V36.9.63 (perintah pemilik "jika auto awal 0 speed bergerak ke angka 3 itu start"): AUTO TRACK tanpa garis = titik & waktu start saat
  kecepatan naik dari diam (< 1 km/h) melewati 3 km/h (`circSpdTrackV70()` tiap loop, waktu & posisi diinterpolasi 2 sampel;
  `circAutoLineV70()` memasang garis sebelum serviceCircuitV31 [DIKUNCI, tetap 5 km/h] sempat); arah garis dari jalan >= 5 km/h;
  berhenti (< 1 km/h) sebelum 5 km/h = start diulang di 0 -> 3 km/h berikutnya. Auto start CIRCUIT (STANDBY & FINISH -> sesi baru) 3 km/h.
  V36.9.64 (road race Indonesia 2 lajur pergi-U-turn-pulang, pilihan pemilik "zoom ikut motor"): hitungan lap sudah aman (garis hanya
  terhitung searah; lajur seberang tidak memicu lap -- dites). Tampilan: `trackSepUnitsV71()` = jarak terdekat ke "lajur lain"
  (jarak sepanjang jalur > 2,5 x jarak lurus + 20 m); kalau di peta penuh < 10 px -> peta zoom ikut motor (lajur ~20 px, maks 3 px/m),
  panah arah balap, peta kecil seluruh sirkuit + kotak area di pojok kanan bawah; bendera S/F selebar lajur start (trackStartSepUV71),
  label S/F menghindari lintasan. Sirkuit biasa tetap peta penuh seperti sebelumnya.
  V36.9.65 + aplikasi 1.3.14 (perintah pemilik "data di history tidak menunjukkan grafik dan sirkuit", pilihan: alat & aplikasi):
  HISTORY CIRCUIT alat: tabel lap -> RIGHT = PETA SIRKUIT lap (warna kecepatan, bendera S/F, UP/DOWN = lap, mulai di BEST) -> RIGHT =
  GRAFIK SPEED VS TIME lap (drawSpeedTimeGraphV63, tag "LAP"). Sumber jalur /q (2 Hz, maks 1200 titik di RAM, malloc saat dibuka).
  Rekaman CircLogV38: pad2 -> l1Ds (mulai lap 1, 0,1 s sejak sesi, +1; `circL1MarkV72()` sebelum simpan), /api/runs kirim "l1" (ms/-1).
  Batas lap (alat `hcSplitV72()` = aplikasi `circSplit()`): l1 atau (sesi lama) dicari dari jalur -- kecocokan paling akhir; lap yang
  tidak kembali ke garis (lap dibatalkan) -> cari lintasan garis berikutnya. Kecepatan dari selisih posisi. Aplikasi: pilihan lap
  (L1..Ln, best), peta lap terpilih, grafik kecepatan lap + best lap (hijau).
  V36.9.66 + aplikasi 1.3.15 (perintah pemilik): GRAFIK HISTORY circuit = seluruh sesi lap 1..akhir dengan garis putus-putus di tiap
  batas lap + label L1, L2, ... (lap terpilih biru, waktunya di pojok kanan atas; drawSpeedTimeGraphV63 param tU = detik/satuan).
  Aplikasi: pilihan "Semua" (bawaan) = grafik seluruh sesi + garis L1..Ln + FINISH. Tabel lap alat: kursor UP/DOWN (dulu hanya
  gulir kalau > 6 lap -> "tidak bisa digulir"), RIGHT = peta & grafik lap terpilih.
  MENU CIRCUIT (perintah pemilik "samakan seperti drag ... setup dulu baru tekan START bukan kanan"): menu putar START/TRACK/SECTOR/
  SETUP + 3 sub-menu DIHAPUS, diganti satu daftar SETUP `drawCircuitSetupV73()` (TRACK, TARGET LAPS, AUTO LAP, AUTO START, SECTOR,
  SECTOR POPUP, BEEP, RESET SECTOR): RIGHT = ubah (TARGET LAPS: edit UP/DOWN), START = mulai (CIRCUIT READY), LEFT = menu utama.
  NEW TRACK tidak lagi menghapus garis tersimpan saat dipilih (garis baru menimpa saat dipasang). SAVED TRACK 1 (= LAST TRACK) dibuang.
  V36.9.67 (perintah pemilik, menggantikan menu V36.9.66): MENU CIRCUIT = START RACE / TRACK (`drawCircuitMenuV74`).
  START RACE -> SETUP (`drawCircuitSetupV73`): TRACK (BARU / SIRKUIT n tersimpan), START LINE (AUTO = titik 0->3 km/h, lap 1 dihitung;
  MANUAL = OK di garis, putaran gambar tidak dihitung) & SIMPAN SIRKUIT ON/OFF (hanya TRACK BARU), TARGET LAPS, AUTO LAP, AUTO START,
  SECTOR OFF/AUTO 33-66%/MANUAL (RIGHT) (pilihan pemilik: sektor masuk setup), SECTOR POPUP, BEEP -> START = mulai. Setup terpisah
  di luar & AUTO/LAST/NEW TRACK lama dihapus (circuitTrackModeV31 diturunkan: 1 tersimpan, 0 AUTO baru, 4 MANUAL baru).
  TRACK = daftar sirkuit tersimpan /t/NN.bin (maks 20; garis+arah, jarak lap, tanggal, best lap, peta+kecepatan): RIGHT = lihat
  peta, START 2x = hapus. Sirkuit baru masuk daftar saat peta jadi kalau SIMPAN ON (lalu setup TRACK = sirkuit itu); kalau OFF,
  garis disimpan di RAM untuk sesi berikutnya race yang sama (dilupakan saat START di setup). /tm.bin lama dipindah ke slot pertama.
  NVS: ctm (0/4 start line), ctk (slot, -1 baru), csv (simpan), csec (sektor). Peta zoom/off-track/READY LAPS tetap.
  V36.9.68 + aplikasi 1.3.16 (perintah pemilik "tampilkan laps 1 berapa detik ... beri tanda bendera laps 1 2 dst" pada grafik):
  grafik HISTORY circuit alat: waktu tiap lap di bawah kurva ("L1 44.12" / "44.12", bersusun s.d. 4 baris kalau rapat; best hijau,
  terpilih biru) + bendera finish kotak-kotak bernomor 1, 2, ... di tiap akhir lap. Aplikasi: tanda START + "🏁n waktu" di tiap
  akhir lap pada grafik Semua, daftar waktu L1..Ln di bawah grafik.
- Rekaman mentah DRAG (V36.9.70, perintah pemilik 2 Des 2026, untuk banding sampel per sampel dengan CSV RaceBox):
  `dragRawLogV76()` (dipanggil dari `serviceLoggerV31()`, di luar fungsi dikunci) menulis SETIAP sampel GPS selama layar DRAG
  RUNNING/FINISH (+ hitung mundur sejak V36.9.74) ke microSD `/LOG_D_YYYYMMDD_HHMMSS.CSV` (satu file per masuk DRAG; baris "# RS16 versi DRAG mode RATE ROLLOUT",
  kolom tow_ms,speed_kmh,sacc_kmh,hacc_m,sat,fix,lat,lon,screen,state,dist_m,cp,start_tow). Ikut /api/files & DATA MANAGEMENT.
- DRAG SETUP bebas (V36.9.73, perintah pemilik 6 Des 2026 "jadi bebas"): PRIMARY & RANGE 1-4 (DISTANCE 1-2000 m, SPEED 5-400 km/h)
  disimpan persis seperti diatur di `customSetM` / `speedSetKmh` (NVS "cp" / "sp5"), tidak saling menggeser. `dragPointsDeriveV78()`
  menurunkan customPointM / speedPointKmh (dibaca mesin [DIKUNCI]): RANGE diurutkan naik, RANGE > PRIMARY dibatasi = PRIMARY.
- Layar DRAG berjalan (V36.9.74, perintah pemilik 6 Des 2026, dari gambar ide yang dipilih pemilik): DISPLAY SETTING
  SPEED + TIME / DISTANCE + TIME / SPEED + DISTANCE = spidometer `drawDragSpeedoV78()` (busur warna kecepatan, waktu range di sudut,
  selisih vs BEST/LAST hijau/merah), 3 LINTASAN = `drawDragLaneScreenV78()` (lintasan start-finish + lampu start drag). START ditekan
  (layar READY, setup, FINISH) = hitung mundur 3-2-1 berbunyi lalu READY (`UI_DRAG_COUNT_V78`, `serviceDragCountdownV78()`), baru armed.
  Angka besar font Orbitron Black (ORB_*_V78: 2 bit, angka 0 bentuk O, angka 1 lebih sempit). Semua di luar fungsi [DIKUNCI].
  V36.9.77 (perintah pemilik "beri tampilan beda-beda jangan sama"): tiap DISPLAY SETTING layar sendiri -- SPEED + TIME =
  spidometer `drawDragSpeedoV78()`, DISTANCE + TIME = `drawDragTimerV79()` (stopwatch besar, jarak + bar 30 segmen, kotak waktu range),
  SPEED + DISTANCE = `drawDragDashV79()` (speed & jarak besar, grafik kecepatan langsung dari dTrace), LINTASAN = `drawDragLaneScreenV78()`.
- Speed/jarak di layar saat motor diam (V36.9.79, perintah pemilik 15 Des 2026 "jika tidak bergerak motor speed dan jarak jangan
  asal gerak"), TAMPILAN saja: `spdShowV81()`; aturan sejak V36.9.84 (perintah pemilik "seperti racebox", pilihan "XZ"):
  tampil apa adanya hanya kalau fix 3D sah & sAcc <= 2 km/h & >= 1 km/h, selain itu langsung 0.0; angka speed layar DRAG & FINISH
  satu desimal di bawah 100 (`spdTxtV84()`); jarum spidometer halus `spdNeedleV84()`,
  layar DRAG berjalan tiap 50 ms;
  dipakai DRAG (sebelum start & setelah selesai, `dragLiveKmhV78`), FINISH, CIRCUIT, LOGGER, G-METER. `dragLiveDistV78` = 0
  sebelum timer jalan; jarak FINISH hanya bertambah saat motor bergerak. V36.9.90 (perintah pemilik "kerjakan max"): MAX di layar DRAG
  = 0 sampai timer jalan (`dragShowMaxV90()`, mesin tetap mencatat speed mentah). Mesin [DIKUNCI] & data rekaman tidak diubah.
- Menu AKSELERASI (V36.9.81, perintah pemilik 15 Des 2026 "perbaiki font yang masih tidak jelas dan menunya didalam"): menu
  ACCELERATION & IMU CALIBRATION digambar dengan font firmware (`drawAccelRowsV83`); bitmap lama V24 + tabel penghapus dihapus.
- IC flash W25Q128 (U7, CS GPIO25) KHUSUS untuk riwayat balap (perintah pemilik 24 Nov 2026) + data satelit /g/dbd.bin (V36.9.88): /h DRAG, /c CIRCUIT,
  littlefs di `RS16_V36_9/src/rlfs`. Flash internal (LittleFS) hanya cadangan kalau U7 tidak terbaca.
- Build: board ESP32 Dev Module, Partition Scheme "Minimal SPIFFS (1.9MB APP with OTA)".
- Aplikasi Android pemilik: "RS16 Race Speed" (proyek APK terpisah, id.rs16.racespeed). Protokol ke alat:
  WebSocket ws://192.168.4.1:81 (alat kirim `HELLO,RS16,<versi>` lalu `RS,iTOW,lat,lon,kmh,hdg,sat,gLat,gLong` per sampel),
  update firmware POST /update (multipart, Basic auth). Perintah `HZ,..` dari aplikasi lama sengaja diabaikan (rate dikunci);
  sejak aplikasi 1.3.4 tombol Rate GPS & kolom alamat WiFi dihapus (alamat otomatis, rate dipilih di menu alat).
  Ambil data (aplikasi 1.2.0, firmware V36.9.6+): GET /api/files, /api/file?name=/LOG_..CSV (microSD), /api/runs?t=h|c&d=YYYYMMDD
  (riwayat dari IC flash). Sumber APK ada di `aplikasi_apk/RS16RaceSpeed`; aplikasi yang sama tertanam di firmware (gzip).
  Sinkron (aplikasi 1.3.0, firmware V36.9.14+): aplikasi -> alat `SET,DRAG,<quarter|dist|speed|s0s>,<target>` / `SET,CIRCUIT`
  (alat masuk READY / CIRCUIT, ditolak `SET,BUSY` saat mengukur; balasan `SET,OK,<teks>`); alat -> aplikasi `SYNC,h|c,YYYYMMDD`
  setelah hasil tersimpan -> aplikasi mengambil hasil resmi alat (hasil hitungan aplikasi sendiri tidak disimpan saat sinkron).
  Jalur GPS (firmware V36.9.15+, aplikasi 1.3.1): /p/YYYYMMDD.bin (RunPathV51, per run DRAG), /q/YYYYMMDD_NNN.bin (titik 2 Hz
  per sesi CIRCUIT); /api/runs ikut kirim lat/lon run drag, GET /api/path?d=&i= jalur sesi circuit. APK mengambil ubin peta
  satelit lewat jaringan internet (openInternet) walau tersambung WiFi alat; sejak 1.3.5 ubin disimpan di HP (cache/tiles)
  dan ubin yang gagal dicoba lagi otomatis.
  Menu balap aplikasi (1.3.2, perintah pemilik 29 Nov 2026) HARUS sama dengan alat: tab DRAG (DISTANCE / SPEED / 1/4 MILE /
  1/8 MILE) dan CIRCUIT; nama mode memakai nama layar alat (1/4 MILE, 0-500 M, 0-100 KPH).
  Detail run DRAG (1.3.7, pilihan pemilik 30 Nov 2026, seperti RaceBox): waktu besar, peta, kotak video, grafik, Summary.
  Video dari galeri disimpan di IndexedDB HP ('rs16video', kunci = id run), sinkron lewat `vOff` (detik video = start run);
  video overlay dibuat MediaRecorder dan disimpan ke galeri Movies/RS16 (bridge vidBegin/vidChunk/vidEnd). Compare belum dibuat.
  Aplikasi 1.3.18 + firmware V36.9.105 (25 Des 2026, perintah pemilik "kerjakan semua", seperti aplikasi Qstarz): detail run DRAG =
  tabel sesi (run mode sama di hari yang sama, selisih vs best, ketuk = buka run), tombol Play (replay di peta + grafik, 0,5/1/2/4x,
  angka speed di peta), grafik WAKTU / JARAK, tab Ringkas / Sector / Split (10/20/50/100 m) / Kondisi (start speed, finish jarak/speed,
  3 titik antara; disimpan di run `cond`, "Kembali ke hasil alat"). Hitungan di HP dari jalur run (alat kirim 60 titik), jarak dikoreksi
  supaya tepat di titik waktu resmi alat (`dragProf()`); waktu resmi alat tidak berubah. Firmware V36.9.105 = V36.9.104 + aplikasi tertanam.
  Aplikasi 1.3.19 + V36.9.106 (pilihan pemilik "A", perintah "jangan pernah ubah cara baca grafik dan cara pengukuran"): kotak Jarak
  grafik, peta & video overlay kembali persis 1.3.17 (jarak jalur run tanpa koreksi; dites identik); `dragProf()` hanya untuk tab
  Sector / Split / Kondisi & grafik JARAK.
