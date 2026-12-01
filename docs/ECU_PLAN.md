# EngineSim → simulasi mesin + platform tuning ECU: analisis dan rencana

Dokumen ini menjawab `tuning-update.md` bagian 19, langkah 1–6: memeriksa kode yang sudah ada, memetakan
fitur yang sudah ada dan yang belum, lalu membagi pekerjaan per fase. Pekerjaan dilakukan satu fase per
satu, dengan tes di akhir tiap fase.

Status: **Fase 1–7 selesai (lihat bagian 4). Semua fitur spesifikasi di tabel bagian 2 sudah ✅, kecuali model ECU /
I/O / CAN yang sengaja tidak didukung (➖). Paket update 1–3 selesai; diesel (paket 4) berikutnya (lihat "Rencana update
berikutnya").**

---

## 1. Kondisi kode sekarang (ringkas)

| Area | Yang sudah ada | Lokasi |
|---|---|---|
| Fisika mesin | Termodinamika 0D per silinder, aliran katup kompresibel, pembakaran Wiebe, Woschni, indeks knock, friksi FMEP, inersia crank | `src/sim/Cylinder.*`, `src/sim/Engine.*` |
| Konfigurasi | Inline/V/boxer 1–16 silinder (I3/I4/I5/I6/V6/V8/V10/V12/flat-4/flat-6 bisa dibentuk), rotari Wankel, bore/stroke/rod/CR, firing order, fase bebas, cam/valve, VVT | `EngineParams.h`, `Presets.cpp` |
| Intake / bahan bakar | Throttle, plenum, ITB, runner waveguide, EFI port/TB, karburator lengkap, wall film X-tau, DFCO | `src/sim/Intake.*` |
| "ECU" | **Tertanam di fisika**: target AFR hanya 3 skalar (cruise/WOT/boost), tabel VE yang dipelajari otomatis (21×32, belum bisa diedit), satu trim closed-loop, IAC PI + dashpot, pengayaan cranking/after-start, timing pengapian gaya distributor (base + mekanis + vakum − retard boost), rev limiter keras (pemotongan pengapian atau bahan bakar) | `Intake.cpp`, `Engine.cpp` |
| Boost | Turbo (peta kompresor, poros, wastegate pneumatik PI), supercharger Roots/screw/sentrifugal, BOV, anti-lag | `src/sim/Boost.*` |
| Drivetrain | Kopling, gearbox 1–8 gigi (manual, kopling otomatis, transmisi otomatis), ban slip, aero | `src/sim/Vehicle.*` |
| Dyno | Free / hold rpm / sweep, overlay run, jejak live + peak hold | `src/sim/Dyno.*`, `Panels.cpp` |
| Monitoring | Gauge rpm/MAP/AFR/boost, grafik scope 20 dtk, heatmap fuel map (hanya baca) | `Widgets.cpp`, `Panels.cpp` |
| Arsitektur | UI → `EngineParams` (POD, mutex + versi) → thread simulasi (96 kHz) → ring audio, telemetri | `Simulator.*` |
| Tes | `sim_tests` (sanity / survey / fuzz), `drive_test`, `silence_probe`, `ir_test`, `boost_trace`, `freerev_check` | `tests/` |

**Celah arsitektur utama:**
- **ECU membaca state fisika langsung.** MAP, rpm, dan lambda diambil sebagai nilai sebenarnya, dan logika ECU tercampur dengan model intake dan pengapian. Spesifikasi (bagian 7 dan 14) meminta ECU membaca sensor virtual dan berjalan sebagai modul terpisah.
- **Belum ada model termal.** Suhu coolant, oli, dan IAT dinamis belum ada; yang ada hanya suhu ambient dan EGT. Pengayaan warm-up, koreksi ECT/IAT, dan proteksi suhu butuh model ini.
- **Belum ada kalibrasi yang bisa disimpan atau dimuat.**
- **Belum ada data logging.**

---

## 2. Pemetaan spesifikasi → status

Keterangan: ✅ sudah ada · 🟡 sebagian (perlu dirombak atau diperluas) · ❌ belum ada · ➖ sengaja tidak didukung

Tabel ini menggambarkan kondisi setelah Fase 7 (diperbarui terhadap kode, bukan kondisi awal).

| § | Fitur | Status | Catatan |
|---|---|---|---|
| 1 | Arsitektur I3–V12, flat-4/6, rotari | ✅ | Termasuk preset I5 dan flat-6 |
| 1 | Bore/stroke/rod/CR/firing/limiter/inersia | ✅ | |
| 1 | Redline terpisah, friksi mekanis yang bisa diatur | ✅ | Fase 7: redline (zona merah tach + lampu shift) dan pengali friksi |
| 1 | Komponen (piston, rod, crank, cam, pegas katup, manifold, throttle body, injector, coil, busi, pompa oli/air) | ✅ | Fase 1b; valve float dinamis di Fase 6 |
| 2 | Pemilihan model ECU | ➖ | Ditandai "not supported" di ECU Setup: satu profil ECU generik |
| 2 | Pola trigger crank, sinkronisasi cam | ✅ | Fase 7: 60-2, 36-1, 36-2-2-2, 24-1, 12-1, 4 gigi + cam; sinkron setelah celah lewat, rpm per gigi |
| 2 | Mode injeksi sequential / batch / semi-sequential | ✅ | Fase 7, bisa dipilih; tanpa fase cam → semi-sequential |
| 2 | Konfigurasi pengapian | ✅ | Fase 7: tipe coil di ECU Setup |
| 2 | Assignment I/O, CAN bus | ➖ | Ditandai "not supported" di ECU Setup |
| 2 | Speed density / Alpha-N / MAF / hybrid, open / closed loop | ✅ | Fase 2–3 |
| 3 | Tabel VE, target AFR/λ, injector + dead time, tekanan bahan bakar | ✅ | Fase 2 |
| 3 | Pengayaan cranking/warm-up/akselerasi, DFCO, after-start, trim | ✅ | Fase 2–3 |
| 3 | Editor tabel (sel, interpolasi, smoothing, copy/paste, undo/redo, sel aktif, compare, per silinder) | ✅ | Fase 2 |
| 3 | Permukaan 3D | ✅ | ImPlot3D |
| 4 | Tabel pengapian, cranking, koreksi per silinder, koreksi suhu/beban | ✅ | Fase 2 |
| 4 | Dwell time | ✅ | Fase 7: tabel dwell vs tegangan aki + batas duty; energi percikan mengikutinya |
| 4 | Knock detection + retard | ✅ | Fase 3, per silinder |
| 5 | Turbo, wastegate, inersia, efisiensi, peta kompresor / turbin | ✅ | Peta tabel + CSV di Fase 6 |
| 5 | Tabel boost (rpm/gigi/TPS), duty wastegate, PID, overboost, boost cut | ✅ | Fase 3 |
| 6 | Idle, DBW, soft/hard limiter, launch, 2-step/3-step, flat shift, anti-lag, VVT, VTEC | ✅ | Fase 3, 5, dan setelah Fase 5 |
| 6 | Torque management | ✅ | Fase 7: batas torsi per gigi lewat throttle DBW, retard, spark cut |
| 6 | Kontrol berbasis gigi (selain boost) | ✅ | Fase 7: limiter dan trim timing per gigi |
| 7 | Sensor virtual (tegangan, noise, delay, gagal, fallback) | ✅ | Fase 1c |
| 8 | Lambda STFT/LTFT, batas, kondisi learning, Auto Tune | ✅ | Fase 3 |
| 8 | Kontrol knock per silinder, PID boost | ✅ | Fase 3 |
| 9 | Proteksi dan limp mode | ✅ | Fase 3, 10 aturan |
| 10 | Launch, TC, rolling anti-lag, flat shift, 2/3-step, boost by gear, nitrous, transbrake | ✅ | Fase 5 |
| 10 | Torque management (balap) | ✅ | Sama dengan §6 |
| 11 | Dashboard live yang bisa diatur | ✅ | Fase 4 |
| 12 | Data logging, grafik, CSV, perbandingan sesi | ✅ | Fase 4, 55 channel |
| 13 | Dyno steady/sweep, perbandingan, ekspor, satuan | ✅ | Fase 4 + step test dan koreksi di Fase 6 |
| 14 | Pemisahan fisika / sensor / ECU, frekuensi bisa diatur | ✅ | Fase 1c |
| 15 | Manajemen kalibrasi (simpan, muat, versi, compare, lock, validasi) | ✅ | Fase 2 |
| 16 | UI gelap padat, navigasi 12 bagian | ✅ | Fase 1a |
| 17 | Pause/resume/reset, sesi deterministik | ✅ | Fase 1c |

**Sisa pekerjaan:**
- Pemilihan model ECU, assignment I/O, CAN bus (§2) — sengaja tidak didukung (ditandai di ECU Setup).
- Diesel (ditunda; fitur ECU yang menjadi syaratnya sudah selesai di Fase 7) — Paket 4 di bawah.
- Mesin 2-tak (belum didukung: tipe mesin hanya piston 4-tak dan rotari) — Paket 5 di bawah.

### Rencana update berikutnya (urutan prioritas)

Bobot: **S** kecil (beberapa jam) · **M** sedang (±1 sesi) · **L** besar (beberapa sesi) · **XL** sangat besar.

| Urutan | Paket | Isi | Bobot | Butuh dulu | Kenapa di urutan ini |
|---|---|---|---|---|---|
| 1 | **Bahan bakar dan flex fuel** ✅ | pilihan bahan bakar (regular / premium / race / E10 / E20 / E85 / E100 / metanol) dengan AFR, LHV, oktan, panas penguapan, kecepatan api; sensor flex fuel + koreksi ECU otomatis | **L** | – | Fondasi: AFR stoik dan LHV sekarang konstanta tetap di ±20 tempat. Wideband (paket 2) dan diesel (paket 4) butuh sifat bahan bakar yang bisa berganti. Efeknya juga paling terasa (knock, tenaga, start dingin). |
| 2 | **Sensor knalpot** ✅ | sensor EMAP (backpressure, rasio drive pressure, proteksi); wideband membaca gas di pipa; posisi EGT (per silinder, sebelum / sesudah turbin) | **M** | paket 1 (λ dihitung dari AFR stoik bahan bakar yang dipakai) | Pekerjaan kecil-menengah dengan manfaat tuning besar; posisi sensor ini dipakai paket 3. |
| 3 | **Peta aliran dan kesehatan mesin** ✅ | skema jalur gas dari konfigurasi, partikel aliran (kecepatan = aliran, warna = suhu, aliran balik terlihat), warna komponen dari keadaan simulasi, panel kesehatan, hover nilai, mode diagnosis | **L** | paket 2 (sensor digambar di posisinya, EMAP di skema turbo) | Murni tampilan di atas data yang sudah ada; paling bagus setelah sensor berada di posisi nyata. |
| 4 | **Diesel** | pembakaran kompresi (tanpa busi), injeksi langsung + timing injeksi, tanpa throttle (beban = jumlah bahan bakar), busi pijar, turbo VGT, smoke limit, EGR | **XL** | paket 1 (bahan bakar sebagai data), paket 2 (EMAP penting untuk turbo diesel) | Terbesar dan paling berbeda dari mesin bensin; dikerjakan terakhir setelah fondasinya siap. |
| 5 | **Mesin 2-tak** | tipe mesin baru: kompresi karter (reed / port piston), port transfer & buang yang dibuka piston, scavenging, oli campur, knalpot expansion chamber (tuned pipe), four-stroking | **XL** | Kelompok A (gas, Woschni, pembakaran), model misfire umpan balik residu (sesudah Kelompok B), akustik Kelompok B | Diminta 2026-11-20. Sama besar dengan diesel dan sama-sama tipe mesin baru; urutan terhadap diesel bisa ditukar. |

Tiap paket ditutup dengan tes sendiri dan regresi penuh, seperti fase-fase sebelumnya.

### Yang belum / bisa disempurnakan — diesel dan 2-tak (dicatat 2026-11-21)

Dicatat atas permintaan, belum dikerjakan. Dicek terhadap kode saat ini (commit 1f192d6). **Belum ada** = fitur tidak ada
di kode; **dipilih / kalibrasi** = ada, tetapi angkanya bukan dari sumber; **akurasi** = ada, hasilnya masih menyimpang
dari data. Bobot seperti tabel di atas.

**Diesel (paket 4)**

| # | Hal | Jenis | Keadaan sekarang | Bobot |
|---|---|---|---|---|
| D1 | Injeksi multi-pulsa: post-injection (dan lebih dari satu pilot) | ✅ 2026-11-21 | pilot kedua + post (common rail); efek post ke jelaga belum terwakili | M |
| D2 | Bentuk laju injeksi dan tekanan rail common rail | ✅ 2026-11-21 | orifis nosel, ramp jarum (dipilih), peta rail (dipilih), daya pompa | M |
| D3 | Emisi NOx dan jelaga (asap) | ✅ 2026-11-21 (readout) | Zeldovich + Hiroyasu; level absolut dikalibrasi, efek EGR ke NOx terlalu kuat | L |
| D4 | Pendingin EGR | ✅ 2026-11-21 | + port intake diesel kini mengikuti suhu plenum (sebelumnya tetap ambien) | S–M |
| D5 | Efisiensi turbin VGT tergantung posisi vane (W&E pers. 48) | ✅ 2026-11-21 (dikoreksi) | pers. 48 tidak punya suku vane: efisiensi atas BSR | M |
| D6 | Pembatas asap mendarat di λ 1.30–1.34 (target 1.38) | ✅ 2026-11-21 | udara per langkah diintegralkan per segmen engkol: λ 1.39 | S |
| D7 | Korelasi tunda masih menyalakan pada CR rendah (mis. 9.5:1) | ✅ diuji | batas suhu dingin (4c) sudah mencegahnya: CR 12 tidak hidup, CR 16 hidup | S |
| D8 | Post-heat busi pijar belum memendekkan tunda / mengurangi asap putih | ✅ 2026-11-21 | jalur penyalaan busi pijar (Pastor dkk.): efeknya kecil di model | S |
| D9 | Konstanta pilihan: batas start dingin 815 K, peluruhan ringing 1 ms, pembagi tunda main 2.2, dwell pilot idle, f_vgt, peta EGR / boost | sebagian didukung | 2.2 didukung pengukuran Sandia (tunda post 2× lebih pendek); sisanya tetap kalibrasi | — |
| D10 | Porsi premixed Watson (SAE 800029) dan faktor BRPM WAVE | tidak dipakai | sumber tidak bisa diverifikasi — dibiarkan | — |
| D11 | Hanya satu preset diesel (24, I4 1.9 TDI-style) | ✅ 2026-11-21 | + EA189 CR, 6BT pompa inline, Duramax L5P, Hatz 1B40 | S |

**2-tak (paket 5)**

| # | Hal | Jenis | Keadaan sekarang | Bobot |
|---|---|---|---|---|
| T1 | Delivery ratio masih ±0.1–0.15 di bawah terukur (125 Blair: 1.10 / 1.03 vs 1.26 / 1.15); TE putaran rendah 0.41 vs 0.50 | ✅ 2026-11-21 | saluran intake 2-tak kini gas-dinamika 1D (Duct): DR 125 Blair 1.25 / 1.19 / 1.15 / 1.10 vs 1.20 / 1.15 / 1.15 / 1.10; panjang saluran 200 mm dipilih | L |
| T2 | Tenaga preset 25 ±31 N·m vs CR250R 51 N·m (Honda) / YZ250 41.5 N·m (MXA) | sebagian | 125 Blair dengan pipa A2 asli: bmep 9.0 vs 10.4 bar (−10…−14 %); preset 25 ±33 N·m, preset baru −8…−25 % | — |
| T3 | Pipa tala memuncak terlalu tinggi (tala 8000 → puncak 9000 rpm) | sebagian | penyebab: gas pipa terlalu panas (603 vs 517 °C terukur); gesek / kalor kini cara Blair (Blasius + analogi Reynolds dengan Pr): 582 °C; sisa +55…70 K | S–M |
| T4 | Panjang saluran transfer 1.5 × langkah | dipilih (tetap) | parameter (tab Ports); Blair tidak memberi dimensinya — dengan intake 1D, DR 125 Blair cocok tanpa mengubahnya | — |
| T5 | Periode bakar per ruang bakar (41° preset 25) | ✅ sebagian | kecepatan squish Blair pers. 4.5.7 (cocok Prog.4.1: 21.0 vs 20.9 m/s); periode bakar dari squish = opsi (kalibrasi satu mesin, GP 125 meleset +6…+19°) | M |
| T6 | Power valve (katup knalpot yang menurunkan timing buang di putaran rendah) | ✅ 2026-11-21 | tepi port + kebocoran, servo dari rpm; optimum 125 Blair di 8500 rpm = 100° ATDC (Blair Gbr. 5.31: 100°) | M |
| T7 | Oli campur (premix): rasio oli, efek kecil ke AFR / LHV, asap | ✅ 2026-11-21 | campuran cairan (karburator mengukur volume); porsi oli terbakar 0.5 dan sifat oli dipilih; asap g/jam | S |
| T8 | Intake port piston dan rotary / disc valve (selain reed) | ✅ 2026-11-21 | port piston (rok piston), disc valve (Blair pers. 5.2.8–5.2.10, sudut port 56°) — dua arah | M |
| T9 | Tampilan 3D 2-tak | ✅ (565245e) | silinder ber-port, pipa tala terlipat | M |
| T10 | Beban CPU: 1 / 2 / 3 silinder ±32 / 55 / 75–90 % (rig) | ✅ 2026-11-21 | 2-tak ≥ 2 silinder di 48 kHz + duct paralel (DuctPool, hasil identik bit-per-bit): blip gas penuh / lepas 2 / 3 / 4 silinder 43 / 52 / 63 % (sebelumnya 56 / 77 / 114 %) | M |
| T11 | Mesin 2-tak EFI (injeksi) | ✅ 2026-11-21 | preset 32 (KTM 300 TPI-style): start, idle, torsi dites; base map ±17 s | S |
| T12 | Konstanta pilihan: kekakuan / redaman reed (kalibrasi ke Collins), Cd transfer 0.75 (dipinjam), gesek / kalor dinding pipa, interpolasi kelas pipa, timing port preset 25 (tidak terverifikasi), muatan awal karter λ 0.8 | sebagian | gesek / kalor pipa kini Blair (Blasius, pers. 2.4.1); timing preset 25 sesuai tipikal Blair Gbr. 1.9 (MX 82 / 113); sisanya tetap | — |
| T13 | Tidak ada preset 2-tak multi-silinder (twin / triple) | ✅ 2026-11-21 | preset 30 (RD350 YPVS twin), 31 (H1 triple port piston) | S |

**Umum (ikut memengaruhi turbo diesel)**
- Fluks massa rata-rata waveguide knalpot tidak persis kekal antar pipa yang suhunya berbeda (turbin melihat ±13 % lebih
  dari katup buang) — diketahui sejak paket 2, belum diperbaiki.


**Paket 1 – Bahan bakar dan flex fuel (detail):** ✅ selesai — lihat "Paket 1 – implementasi" di bagian 4.
- Pilihan bahan bakar di Engine Setup, masing-masing dengan sifat fisiknya. Nilai di bawah adalah kisaran dari
  literatur dan masih perlu dicek ulang saat implementasi:

  | Bahan bakar | RON / MON | AFR stoik | LHV MJ/kg | Panas penguapan kJ/kg | Catatan |
  |---|---|---|---|---|---|
  | Regular (Pertalite RON 90, US "87" AKI) | 90 / ±82 | 14.6–14.7 | ±43 | ±350 | rasio kompresi ±9–10:1 |
  | Premium (Pertamax 92, RON 95, Pertamax Turbo 98) | 92–98 / 84–88 | 14.6–14.7 | ±43 | ±350 | rasio kompresi ±10–13:1 |
  | Race fuel (tanpa timbal) | ±100–110 / 98–105 | ±14.0–14.7 | ±43–44 | ±350 | knock resistance tinggi |
  | E10 | +2–3 RON di atas basisnya | ±14.0 | ±41.5 | ±400 | O₂ ±3.5 % berat |
  | E20 | ±+5 RON | ±13.4 | ±40 | ±450 | |
  | E85 | ±105–108 / ±88–90 | ±9.8 | ±29 | ±800 | injektor ±+35 % aliran; susah start dingin |
  | Etanol murni (E100) | 108–110 / ±90–92 | 9.0 | 26.9 | ±900 | |
  | Metanol (M100) | 108–109 / ±87–89 | 6.45 | 20.0 | ±1100 | injektor ±2× aliran; api hampir tak terlihat |

- Efeknya di simulasi (semua harus nyata, bukan sekadar label):
  - **AFR stoikiometri dan LHV per bahan bakar.** Sekarang `kStoich` 14.7 dan `kLHV` 44 MJ/kg adalah konstanta
    tetap di ±20 tempat. Keduanya menentukan massa bahan bakar, energi pembakaran, dan tampilan AFR/λ.
  - **Knock dari oktan.** Ambang indeks knock mengikuti RON/MON (sensitivitas RON − MON berpengaruh di beban
    tinggi), sehingga bensin regular di mesin rasio kompresi tinggi knock dan knock control me-retard.
  - **Pendinginan muatan dari panas penguapan.** Alkohol mendinginkan muatan (muatan lebih padat, ikut menahan
    knock).
  - **Kecepatan api.** Alkohol terbakar sedikit lebih cepat, sehingga durasi pembakaran lebih pendek.
  - **Start dingin.** Alkohol sulit menguap saat dingin, jadi butuh pengayaan cranking/warm-up lebih besar dan bisa
    gagal start di suhu rendah.
  - **Injektor dan pompa.** Duty injektor naik sesuai kebutuhan massa bahan bakar.
  - **Sensor flex fuel (wajib, bukan opsional).** Sensor kadar etanol di saluran bahan bakar (frekuensi 50–150 Hz
    = E0–E100, ditambah suhu bahan bakar) sebagai sensor virtual baru, lengkap dengan noise, jeda, dan kegagalan.
    ECU memakainya untuk mengoreksi otomatis:
    - AFR stoikiometri dan pulse injektor;
    - timing (lebih maju dengan etanol tinggi);
    - pengayaan cranking / warm-up (alkohol susah menguap saat dingin);
    - ambang knock.
    Kadar etanol berubah bertahap saat mengisi bahan bakar campuran (tangki + saluran). Tanpa sensor atau saat sensor
    rusak: ECU memakai nilai cadangan dari kalibrasi, sehingga ganti bahan bakar = kalibrasi harus disesuaikan.
- Rujukan:
  - [IEA AMF – sifat etanol](https://iea-amf.org/content/fuel_information/ethanol/fuel_properties)
  - [IEA AMF – sifat metanol](https://iea-amf.org/content/fuel_information/methanol/fuel_properties)
  - [NREL 63091 – heat of vaporization campuran etanol](https://www.nrel.gov/docs/fy15osti/63091.pdf)
  - [SAE 2010-01-2112 – AFR stoikiometri bensin beretanol](https://saemobilus.sae.org/content/2010-01-2112)
  - [ORNL – knock limit E85](https://bioenergykdf.ornl.gov/system/files/The%20Impact%20of%20Low%20Octane%20Hydrocarbon%20Blending%20Streams%20on%20the%20Knock%20Limit%20of%20E85_Szybist.pdf)
  - [ESDM – jenis BBM Indonesia (RON 90 / 92 / 98)](https://www.esdm.go.id/id/media-center/news-archives/yuk-cerdas-pilih-bbm-berkualitas)

**Paket 2 – Sensor knalpot (detail):** ✅ selesai — lihat "Paket 2 – implementasi" di bagian 4.
- **Sensor EMAP (backpressure)** untuk mesin turbo: tekanan manifold sebelum turbin (node `turbineIn` sudah
  dihitung fisika), rasio drive pressure (EMAP ÷ boost), channel log, aturan proteksi backpressure tinggi.
- **Wideband membaca gas di pipa**: λ dihitung dari komposisi gas di collector / downpipe (bahan bakar, gas
  terbakar, udara) — misfire dan campuran yang lolos saat overlap ikut terbaca seperti sensor sungguhan. Sekarang
  λ = rata-rata silinder + jeda transport. Turbo: wideband setelah turbin.
- **Posisi EGT**: opsional EGT per silinder (header), dan EGT sebelum / sesudah turbin pada mesin turbo. Sekarang
  satu termokopel di collector (= sebelum turbin pada turbo).

**Paket 3 – Peta aliran dan kesehatan mesin, Live Dashboard › Flow map (detail):** ✅ selesai — lihat "Paket 3 –
implementasi" di bagian 4.
- **Skema jalur gas yang dibangun dari konfigurasi mesin**, bukan gambar tetap:
  - jalurnya: air filter → kompresor / supercharger → intercooler → throttle (atau ITB / karburator) → plenum /
    runner → head dan katup → header → turbin / wastegate → katalis → muffler;
  - mesin NA tanpa turbo dan intercooler; rotari dengan port;
  - **gaya (sudah diputuskan):** tema aplikasi sendiri — latar gelap dengan aksen oranye, warna status hijau /
    kuning / merah hanya untuk keadaan komponen — bukan hijau neon seperti gambar referensi, supaya orisinal dan
    menyatu dengan UI yang sekarang.
- **Aliran hidup:**
  - partikel bergerak di pipa, kecepatannya mengikuti aliran massa dan warnanya mengikuti suhu gas (biru dingin →
    oranye panas);
  - tebal garis mengikuti tekanan;
  - aliran balik (reversion, standoff di depan throttle, surge kompresor) terlihat sebagai partikel yang mundur.
- **Warna komponen dari keadaan simulasi** (hijau = normal, kuning = peringatan, merah = batas):
  - turbo: overspeed, surge, EGT sebelum turbin;
  - intercooler: heat soak;
  - throttle / DBW: dibatasi proteksi;
  - head: knock, valve float;
  - header: EGT;
  - busi: fouling, energi percikan.
  Ambang batasnya diambil dari aturan proteksi dan batas komponen yang sudah ada.
- **Panel kesehatan di bawah skema:** check engine, knock, busi, sensor, katup, rod, crank, piston, perbaikan.
  - Data dari ComponentModel (stres, damage, kegagalan), valve float, fouling, status sensor, dan aturan proteksi.
  - Klik ikon → lompat ke panel terkait (Components, Knock control, Sensor Configuration, …).
- **Hover / klik node** → nilai langsung: tekanan, suhu, aliran, efisiensi kompresor / turbin, rasio drive pressure
  (bersama sensor EMAP).
- **Mode diagnosis:** sensor yang diberi gangguan (Sensor Configuration) berkedip di posisinya pada skema; lambda dan
  EGT digambar di posisi pemasangannya (bersama update posisi sensor knalpot).
- Tidak termasuk: keausan jangka panjang (jarak tempuh, servis) — sudah diputuskan tidak dibuat.

**Catatan base map dan cache (dicek 2026-11-20; diperbaiki 2026-11-21, versi 34):**
- **Karburator tidak lagi diukur** ✅ (2026-11-21): `baseMapApplies()` (BaseMap.h) — diesel dan karburator dilewati
  (app: pesan "carburettor: no base map needed"; `makeCalibratedPreset` mengembalikan peta generik). ECU karburator
  hanya modul pengapian: peta VE tidak dipakai untuk bahan bakar (`Ecu::injectionPulse` hanya untuk EFI; karburator
  menakar dari aliran venturi, Intake.cpp); satu-satunya pemakai lain adalah estimasi torsi torque management
  (`airEstimate`) — di mesin karburator memakai peta generik. Ganti ke EFI → kunci berubah → diukur.
- **Kolom rpm diukur paralel** ✅ (2026-11-21): tiap kolom mesin sendiri (kPatm per thread), thread = inti − 2 (sisakan
  untuk simulasi / audio dan UI), pemanasan 1 s gas penuh per kolom (keadaan termal seperti urutan lama). Di CPU 16
  thread: preset 1 22 → 6 s, preset 0 25 → 5 s, preset 17 47 → 17 s. Beda peta VE rata-rata 0.7–1.5 %; selisih
  terbesar (preset 0, 9100 rpm 37 kPa, +21 %) justru kesalahan cara lama: titik gas tertutup langsung setelah gas
  penuh kolom sebelumnya belum tenang (MAP 32.7 kPa > 15.4 kPa pada gas 2 %; kini 12.7 kPa, monoton).
- **Pipa tala 2-tak (Duct)**: dulu ±0.6 s per detik simulasi; kini ±0.1 s (limiter MC, sel 40 mm, ±48 kHz — lihat
  Paket 5, "Kecepatan"). Preset 25 (karburator) tidak memakai base map.
- **Cache** (`basemaps/` di samping exe; tes tidak memakai cache kecuali `BASEMAP_CACHE` di-set):
  - kunci = hash FNV-1a 64-bit atas seluruh `EngineParams` (bagian yang tidak menentukan udara dinolkan) XOR
    `kBaseMapVersion`. Parameter baru (mis. `resonator_hz`, `muffler_ext_tubes`, jenis bahan bakar) otomatis ikut;
  - kalibrasi sebelum `stftGain` (target λ, peta pengapian, ...) ikut kunci: hasil ukur memang bergantung padanya, jadi
    mengedit peta tersebut berarti cache tidak dipakai lagi (pengukuran ulang saat mesin dimuat berikutnya);
  - file terpotong (aplikasi mati saat menulis) ditolak oleh cek ukuran `fread`; file lama tidak pernah dihapus (±2 KB
    per mesin);
  - **versi wajib dinaikkan tiap fisika yang ikut diukur berubah** — terlewat sesudah Kelompok B dan perubahan misfire
    (peta v29 tetap dipakai); diperbaiki: versi 30.

**Paket 4 – Diesel (detail):** tahap 4a, 4b dan 4c selesai, plus tunda Assanis dan injeksi pilot (lihat bagian 4). Rujukan dicek identitas dan abstraknya; persamaan dan konstanta dibaca
dari sumber aslinya saat implementasi (seperti Kelompok A).
- **Bahan bakar:** solar sebagai data bahan bakar (paket 1): AFR stoik, LHV, densitas, angka setana (bukan oktan).
- **Penyalaan:** tanpa busi; tunda penyalaan (ignition delay) dari kondisi silinder dan angka setana — korelasi
  Hardenberg & Hase (SAE 790493: rumus empiris dari banyak mesin DI, masukan kecepatan piston, rpm, angka setana; ada
  kritik bahwa daya prediksinya terbatas, jadi dikalibrasi seperti D–E di A3). Integral tunda (Livengood–Wu) dari A3
  bisa dipakai ulang.
- **Pembakaran:** dua fase — premixed (cepat, sesudah tunda) dan difusi (mengikuti laju injeksi) — sebagai jumlah dua
  fungsi Wiebe (Watson, Pilley & Marzouk, SAE 800029; Ghojel SAE 821034; Miyamoto dkk. SAE 850107). Modul pembakaran
  "bisa diganti" dari A4 menjadi tempatnya. Opsi lanjutan: model spray multizone Hiroyasu (Bull. JSME 26, 1983;
  pengembangan SAE 1999-01-2926) untuk jelaga dan NOx — besar, nanti.
- **Injeksi langsung:** pulse / laju injeksi, timing injeksi (pengganti timing busi di ECU), pilot / main / post, tekanan
  rail (common rail). Beban = jumlah bahan bakar (tanpa throttle; throttle hanya untuk EGR / mematikan mesin).
- **Turbo VGT + EGR:** model mean-value Wahlström & Eriksson (Linköping; Proc. IMechE Part D 2011,
  DOI 10.1177/0954407011398177) — VGT, EGR, smoke limiter (bahan bakar maksimum dari aliran udara dan λ minimum) dan
  pembatas kecepatan turbo; kontrol PID EGR/VGT (IFAC 2005). EMAP dari paket 2 dipakai.
- **Busi pijar:** start dingin (pemanasan, waktu tunggu); proteksi dan diagnosis.
- **Suara:** "klotok" diesel dari laju kenaikan tekanan pembakaran premixed — indikator CPI dan laju kenaikan tekanan
  orde dua (studi regresi 2017), kualitas suara dari komponen tekanan silinder (Meccanica 2009), metode numerik sumber
  bunyi pembakaran (Torregrosa, Broatch & Gil, Applied Acoustics 2018). Model getaran blok yang sudah ada digerakkan oleh
  dp/dθ pembakaran.
- **Tes:** tunda penyalaan vs angka setana, bentuk laju panas dua fase, smoke limit membatasi λ saat akselerasi, VGT
  menahan boost, start dingin dengan / tanpa busi pijar, regresi penuh.

**Paket 5 – Mesin 2-tak (detail):** tahap 5a + 5b + pengisian selesai (lihat bagian 4, "Paket 5"); diminta 2026-11-20. Rujukan dicek identitas / abstraknya.
- **Siklus dan port:** satu langkah kerja per putaran; port buang, transfer dan intake dibuka-tutup piston (luas port
  dari posisi piston), intake lewat reed valve atau port piston ke karter.
- **Kompresi karter:** karter sebagai volume gas yang dipompa piston (rasio kompresi karter), mengisi silinder lewat
  port transfer (model simulasi mesin 2-tak kompresi-karter: Benson dkk. 1975, dikutip di literatur scavenging).
- **Scavenging:** model dua zona Benson–Brandham — fase displacement, mixing dan short-circuit dengan dua parameter
  semi-empiris; dinilai layak bersama model Dang/Wallace dan Maekawa (SAE 970358; tinjauan Brunel). Hasil: efisiensi
  scavenging / trapping, campuran yang lolos langsung ke knalpot (HC, letupan).
- **Knalpot expansion chamber (tuned pipe):** kerucut divergen, perut, kerucut konvergen, stinger — dari waveguide yang
  sudah ada (kerucut sebagai deret potongan; validasi Kelompok B berlaku). Gelombang balik dari kerucut konvergen
  "menyumbat" port buang dan mendorong campuran kembali (MOC + monopol: laporan NASA 1982; perbandingan syarat batas
  SAE 950985; model quasi-1D dikalibrasi SAE 2011-01-1145).
- **Four-stroking / pembakaran tak teratur di beban ringan:** residu berlebih (SAE 830091) — model misfire umpan balik
  residu yang dibuat untuk "brap" rotari dipakai langsung.
- **Pelumasan campur (premix):** rasio oli dalam bahan bakar; efek kecil ke AFR / LHV; asap.
- **Suara:** orde pembakaran 1 per silinder per putaran, "ring-ding" dari tuned pipe; suara ditentukan hampir
  seluruhnya oleh aksi gelombang di pipa (tesis Adelaide tentang knalpot 2-tak).
- **Tes:** trapping efficiency vs rasio delivery terhadap model scavenging, efek tuned pipe pada torsi (pita rpm), four-
  stroking muncul di beban ringan, regresi penuh.

---

## 3. Arsitektur target

```
EngineParams (konfigurasi mesin, POD)     Calibration (tabel ECU, POD, disimpan/dimuat)
        │                                          │
        ▼                                          ▼
 Fisika (Engine, Intake, Exhaust, Boost,    ┌── EcuController (src/ecu/) ──────────────┐
 Vehicle, Thermal*)  ── state sebenarnya ─► │ SensorLayer → ECU loop (laju diatur)     │
        ▲                                   │  fuel · ignition · idle/DBW · boost ·    │
        │        ActuatorCommands           │  limiter · knock · lambda · protection   │
        └───────────────────────────────────┴──────────────────────────────────────────┘
```

- **`src/ecu/Sensors.*`**
  - Mengubah state sebenarnya menjadi bacaan sensor: kalibrasi tegangan, noise, lag orde 1, resolusi, mode gagal (putus/terhubung singkat/macet).
  - Mendeteksi nilai di luar rentang dan menyediakan fallback.
  - ECU **hanya** melihat struct `SensorReadings`.
- **`src/ecu/Tables.*`**
  - Tabel 1D/2D bertipe dengan sumbu yang bisa diedit dan interpolasi bilinear.
  - Validasi rentang dan flag lock.
- **`src/ecu/Calibration.*`**
  - Semua tabel dan konfigurasi ECU dalam satu POD, dipublikasikan ke thread simulasi dengan cara yang sama seperti `EngineParams`.
  - Bisa disimpan dan dimuat sebagai JSON. Tiap konfigurasi mesin punya profilnya sendiri.
- **`src/ecu/Ecu.*`**
  - Event per silinder (injeksi dan spark tetap tepat sudut) ditambah loop tetap, default 1 kHz, bisa diatur, untuk idle, boost PID, lambda, knock, dan proteksi.
  - Keluarannya `ActuatorCommands`: pulse width per silinder, sudut spark per silinder, posisi DBW/IAC, duty wastegate, dan flag cut.
- **Fisika hanya menerima aktuator.**
  - `IntakeSystem::injectEvent` menerima pulse width; massa bahan bakar = (PW − dead time) × laju alir dari tekanan bahan bakar.
  - `Engine` menerima sudut spark.
  - `Boost` menerima duty solenoid wastegate (pegas + duty).
- **`src/sim/Thermal.*` (baru)**
  - Massa termal blok, coolant, dan oli.
  - Panas masuk dari pembakaran dan friksi; panas keluar lewat radiator (tergantung kecepatan kendaraan dan kipas) dan termostat.
  - Tekanan oli dihitung dari rpm, viskositas (suhu oli), dan pompa.
  - IAT berubah dengan heat soak dan intercooler.
  - Dampaknya ke fisika: friksi berubah dengan suhu oli, penguapan bahan bakar (wall film) berubah dengan suhu, dan kecenderungan knock berubah dengan suhu dinding.

**Prinsip yang dipegang:**
- Modul yang sudah jalan (waveguide, silinder, boost, kendaraan, audio) tidak ditulis ulang.
- Logika ECU yang sudah ada dipindahkan ke `src/ecu/`. Fasenya diterima kalau perilakunya sama atau lebih baik (survey/fuzz/drive tidak mundur).

---

## 4. Fase

### Fase 1 – Fondasi

Fase 1 cukup besar, jadi dibagi menjadi 1a, 1b, dan 1c. Tiap bagian ditutup dengan tes dan build sendiri.

#### 1a – Navigasi UI baru ✅ selesai
- Ganti tab lama dengan navigasi 12 bagian:
  1. Engine Setup
  2. ECU Setup
  3. Fuel Tuning
  4. Ignition Tuning
  5. Boost Control
  6. Engine Control
  7. Sensor Configuration
  8. Engine Protection
  9. Live Dashboard
  10. Data Logging
  11. Virtual Dyno
  12. Calibration Manager
- Bentuknya sidebar kiri ditambah area kerja, dengan tema gelap yang padat.
- Panel yang sudah ada dipindahkan ke bagian yang sesuai:
  - Engine Setup: mesin, valvetrain/port, exhaust, intake fisik, kendaraan, audio;
  - Fuel Tuning: fuel;
  - Ignition Tuning: ignition;
  - Boost Control: boost;
  - Live Dashboard: dashboard dan scope;
  - Virtual Dyno: dyno.
- Bagian yang belum punya isi menampilkan status "planned (Phase N)". Tidak ada kontrol palsu.
- Kontrol keyboard, START ENGINE, dan gauge utama tetap selalu terlihat di header.

#### 1b – Katalog komponen (Engine Setup → Components) ✅ selesai
Tiap komponen dipilih dari katalog (plus opsi "custom") dan punya efek fisik yang nyata:

| Komponen | Parameter | Efek di simulasi |
|---|---|---|
| Piston | massa, tipe (cast / hypereutectic / forged), ring | massa bolak-balik → batas rpm aman, gaya inersia, friksi ring; forged lebih tahan knock |
| Connecting rod | massa, material, panjang | massa bolak-balik/berputar, rasio rod/stroke (sudah ada), batas rpm |
| Crankshaft | inersia, tipe (cast / forged / billet), crossplane / flatplane | inersia crank (flywheel), firing / throw (sudah ada), batas rpm |
| Camshaft | profil (durasi, lift, LSA, sudah ada), material lobe | lift vs pegas → valve float |
| Pegas katup | tekanan seat / open, massa retainer | **valve float** di atas rpm kritis: katup tidak menutup penuh → kebocoran, torsi turun, misfire |
| Intake manifold | plenum, runner (sudah ada), tipe (single / dual / ITB) | gelombang intake (sudah ada) |
| Exhaust manifold | header (sudah ada) | waveguide (sudah ada) |
| Throttle body | diameter (sudah ada), tipe (kabel / DBW) | aliran udara; DBW → kontrol ECU |
| Injector | laju alir, dead time vs tegangan, tekanan referensi | massa bahan bakar = (PW − dead time) × laju(ΔP) |
| Coil | waktu dwell minimum, energi | energi percikan rendah di rpm tinggi atau boost → misfire |
| Busi | heat range, gap | heat range terlalu panas → pre-ignition / knock lebih mudah; gap besar + boost → misfire |
| Pompa oli | kapasitas, relief | tekanan oli vs rpm dan suhu oli → proteksi |
| Pompa air | kapasitas | laju pendinginan → model termal |

- Efek yang butuh model termal atau tekanan oli baru aktif setelah 1c.
- Massa dan inersia langsung masuk ke dinamika crank dan friksi.

#### 1c – ECU terpisah, sensor, termal ✅ selesai
1. Buat `src/ecu/` (Sensors, Ecu, ActuatorCommands). Pindahkan logika ECU dari `Intake.cpp` dan `Engine.cpp` **tanpa mengubah perilaku**:
   - fuel: target AFR, VE, X-tau, trim, cranking/after-start, DFCO;
   - spark;
   - IAC/dashpot;
   - limiter.
2. Lapisan sensor virtual: TPS, MAP, MAF, IAT, ECT, O2 narrowband, wideband, CKP/CMP (rpm dan sinkronisasi), knock, EGT, tekanan dan suhu oli, tekanan bahan bakar, kecepatan kendaraan, posisi gigi, tegangan baterai. Tiap sensor punya noise, delay, dan kegagalan yang bisa disimulasikan.
3. Model termal (ECT, oli, IAT, tekanan oli) beserta efeknya ke fisika.
4. Injector dead time (vs tegangan baterai) dan tekanan bahan bakar (regulator, referensi MAP).
5. Preset I5 dan flat-6.
6. Pause, resume, reset simulasi; frekuensi loop ECU bisa diatur.
7. Tes:
   - unit test untuk tabel/interpolasi, sensor (kalibrasi, fallback), dan termal (energi);
   - regresi survey/fuzz/drive/silence dengan hasil yang setara.

**Catatan hasil Fase 1c:**
- ECU (`src/ecu/Ecu.*`) hanya membaca `SensorReadings`. Isinya: idle, spark, limiter, anti-lag, DFCO, film X-tau
  (model ECU sendiri), closed loop wideband (cadangan narrowband), warm-up / cranking / after-start enrichment,
  kompensasi dead time (tegangan aki) dan aliran injektor (tekanan bahan bakar). Fallback: MAP → alpha-N,
  CKP hilang → mesin mati, CMP hilang → batch fire, sensor lain → nilai pengganti.
- Masih tersisa dari model lama: peta VE "tuned ECU" dikalibrasi otomatis dari udara yang terperangkap
  (`Ecu::calibrationFeedback`). Ini sama dengan peta VE yang sudah pas dengan mesin, dan akan diganti tabel
  VE yang bisa diedit + auto-tune wideband di Fase 2/3.
- Wastegate turbo masih pneumatik (pegas + aktuator), belum dikendalikan ECU (boost control di Fase 3).
- Preset I5 2.5 dan flat-6 3.6 ditambahkan (indeks 21, 22).
- Diketahui: preset rotari 4-rotor balap (26B) tidak bisa hidup pada start dingin −10 °C.

### Fase 2 – Kalibrasi ECU ✅ selesai
- **Tabel default dibuat otomatis dari preset**, jadi preset lama langsung bisa jalan:
  - VE (rpm × MAP);
  - target λ/AFR (rpm × MAP);
  - pengapian utama (rpm × MAP);
  - pengapian cranking;
  - pengayaan cranking, warm-up (ECT), after-start, dan akselerasi (ΔTPS / ΔMAP vs ECT);
  - koreksi IAT dan ECT untuk fuel dan spark;
  - trim fuel dan spark per silinder;
  - dead time injector vs tegangan.
- **Mode beban:** speed density, alpha-N, MAF, dan hybrid (blend menurut TPS).
- **Editor tabel**, antarmuka utama:
  - grid seperti spreadsheet dengan warna;
  - sel aktif dan jejak titik operasi;
  - navigasi keyboard dan edit multi-sel (set, +/−, ×%);
  - interpolasi baris/kolom, smoothing, copy/paste, undo/redo;
  - compare dengan versi lain (selisih berwarna);
  - lock tabel;
  - tampilan permukaan 3D (ImPlot3D).
- **Manajemen kalibrasi:** baru, simpan, muat, duplikat, import/export (JSON), riwayat versi dan restore, catatan, validasi.
- **UI:** editor tabel mengisi bagian Fuel / Ignition Tuning dan Calibration Manager di navigasi dari Fase 1a.

**Catatan hasil Fase 2:**
- `src/ecu/Calibration.*`: tabel 2D (maks 16×16) dan kurva 1D (maks 10 titik), interpolasi bilinear, generator
  kalibrasi dari parameter preset. ECU (`src/ecu/Ecu.*`) sekarang sepenuhnya digerakkan tabel: VE SD / VE alpha-N,
  target λ, pengapian, power enrichment (TPS), cranking AFR, warm-up, after-start, akselerasi (laju TPS, dikali
  saat dingin), pengayaan keluar DFCO, injeksi asinkron saat tip-in, koreksi IAT/ECT, dead time, trim per silinder.
- Mode beban SD / alpha-N / MAF / hybrid. Preset ITB otomatis alpha-N.
- **Base map terukur**: dyno motoring virtual (`src/ecu/BaseMap.*`) mengukur udara yang terperangkap pada 8 rpm × 8
  bukaan gas dan menulis peta VE. Berjalan di thread latar; hasilnya di-cache di `basemaps/` di samping exe
  (kunci = hash definisi mesin), jadi preset yang sama langsung pakai peta terukur pada pemakaian berikutnya.
- Closed loop trim dan auto-tune wideband (dengan buffer transport delay). Trim dimatikan saat auto-tune aktif.
- Editor tabel (`src/ui/TableEditor.*`): grid berwarna, titik operasi + jejak, keyboard, set / tambah / ×%,
  interpolasi H/V, smoothing, copy/paste, undo/redo, edit sumbu, lock, diff terhadap referensi, permukaan 3D.
- **Calibration Manager** (`src/ui/CalManager.cpp`, `src/ecu/CalibrationIO.*`): file JSON di
  `calibrations/<mesin>/<nama>.json`, tiap simpan menambah revisi di `<nama>.history/rNNNN.json`; muat, duplikat,
  hapus, import/export, catatan, restore revisi, compare (tabel per tabel + daftar setelan yang beda; juga
  dipakai tombol Diff di editor), lock semua peta, validasi (sumbu, rentang, sel loncat, cakupan rpm, injektor,
  trim). Import toleran: field yang tidak ada mempertahankan nilai sekarang. Tes: `cal_test`.
- Perbaikan setelah Fase 2:
  - jitter waktu mulai bakar kadang "membungkus" ke 720° sehingga bahan bakar terbakar seketika saat spark
    (torsi per siklus naik-turun ±24 Nm, tenaga hilang ~10%); sekarang sudut bakar dihitung bertanda;
  - base map: VE tiap titik diiterasi (ECU memakai nilai hasil ukur lewat `Ecu::veOverride`) sampai campuran
    kena target, dan tiap titik ditunggu sampai MAP, udara terperangkap, dan λ stabil. Titik gas tertutup yang
    tidak menyala tidak dipakai. Sebelumnya VE di rpm rendah gas penuh terukur ~20% terlalu rendah. Mode MAF
    tidak dipakai karena pada mesin overlap besar banyak udara terukur yang lolos langsung ke knalpot;
  - DFCO hanya sekali per deselerasi (aktif lagi setelah gas dibuka) dan pengayaan keluar-DFCO mengikuti
    "kekeringan" dinding port yang kontinu (meluruh 1 s): setelah potong bahan bakar knalpot berisi udara yang
    tersedot balik di beban rendah;
  - pengayaan dari laju kenaikan MAP saat gas tertutup (katup idle membuka menangkap rpm yang jatuh);
  - di mode berkendara, torsi di grafik dyno = torsi kopling dirata-rata per siklus.
- Diketahui: start dingin (20 °C / −10 °C) pada beberapa preset boost dan 26B masih bisa mati saat kembali dari
  blip; bisa dituning lewat tabel enrichment (akselerasi dingin, keluar DFCO, warm-up).

### Fase 3 – Kontrol lanjutan ✅ selesai
- Lambda closed-loop: STFT dan LTFT (sel LTFT per wilayah beban), batas koreksi, kondisi learning (ECT, delay setelah transien, rentang beban), dan **Auto Tune VE** dari wideband.
- Kontrol knock: threshold dan window sensor knock, retard per silinder, laju pemulihan.
- Idle: target rpm vs ECT, PID idle, idle ignition control. DBW: peta pedal ke throttle.
- Boost: target per rpm/gigi/TPS, PID ke duty solenoid, overboost cut, boost cut.
- Proteksi dan limp mode: semua kondisi di §9, dengan threshold, delay, pemulihan, dan tingkat keparahan.
- Soft limiter (pemotongan sebagian) dan hard limiter.

**Catatan hasil Fase 3:**
- **Fuel trim** (`Ecu::fuelTrimStep`): STFT mengintegrasikan error wideband (gain, batas ±%), hanya saat syarat
  terpenuhi (ECT minimum, jeda setelah start/transien, MAP maksimum, target lebih kurus dari AFR 13.5), dan meluruh
  ke 0 di loop terbuka. LTFT = tabel 8 × 8 (rpm × MAP) yang mengambil alih koreksi STFT per sel, berlaku juga di
  loop terbuka, bisa dikunci/dihapus, ikut tersimpan di file kalibrasi. Auto-tune VE tetap opsi tersendiri.
- **Knock control** (`Ecu::knockStep`): window sudut engkol membagi sinyal knock per silinder (per rotor untuk
  rotari) per siklus pembakaran. Silinder di atas threshold di-retard satu langkah, semua pulih dengan laju
  pemulihan. Sensor knock rusak → retard pengaman setengah dari maksimum.
- **Idle / DBW**: target idle = kurva vs ECT, gain PID katup idle dan kontrol timing idle bisa diatur (default =
  kontroler lama). Drive-by-wire: peta pedal → throttle; sensor pedal rusak → throttle idle.
- **Soft limiter**: pada pita sebelum hard limit, timing di-retard dan sebagian percikan dipotong (acak).
- **Boost control** (`Ecu::boostStep`): target bar dari rpm × TPS × kurva per gigi; feed-forward dari tekanan
  pegas wastegate + PID pada sensor MAP → duty solenoid. Fisik: solenoid membuang tekanan aktuator, sehingga
  aktuator hanya melihat boost × (1 − 0.9·duty). Overboost cut (melewati target + margin terlalu lama) dan boost
  cut (batas absolut) berupa fuel cut.
- **Proteksi** (`Ecu::protectionStep`): 10 aturan (over-rev, overboost, coolant, oli, tekanan oli diskalakan
  dengan rpm, tekanan bahan bakar, kurus saat beban, knock berlebih, EGT, kegagalan sensor), masing-masing
  dengan warn, limit, delay, recovery, dan aksi: peringatan, retard, kurangi boost, batas throttle (DBW; untuk
  throttle kabel menjadi batas rpm), batas bahan bakar (batas rpm), limp mode, shutdown (terkunci sampai mesin
  berhenti). Lampu CEL dan teks LIMP/SHUTDOWN di header.
- UI: Fuel Tuning › Closed loop, Ignition Tuning › Knock control, Engine Control (Idle, Throttle, Rev limiter),
  Boost Control › ECU boost control, Engine Protection. Tes: `control_test`.
- Ikut diperbaiki: pengayaan laju-MAP kini memakai laju MAP yang difilter lambat (0.15 s), dan laju cepat hanya
  saat rpm sedang jatuh. Sebelumnya denyut MAP saat idle memicunya terus sehingga idle selalu sedikit kaya dan
  closed loop terganggu. Transfer STFT → LTFT kini mempertahankan koreksi penuh di titik operasi. Preset 26B
  memakai AFR cruise 12.5 (peripheral port dengan residu besar hanya idle bersih saat kaya).
- Rig base map kini tanpa pengayaan transien (akselerasi, keluar-DFCO, asinkron, laju-MAP) — derau sensor
  memicunya di titik ukur yang stabil dan membiaskan VE. Base map diukur ulang otomatis saat jalur udara mesin
  berubah (mis. porting rotari), selama peta VE belum diedit.
- Rotari: preset baru 13B bridge port (idle "brap brap"). Brap muncul dari fisika (overlap besar → gas buang
  balik → muatan encer misfire → muatan segar berikutnya meledak keras → letupan di knalpot); preset rotari
  memakai mix suara lebih serak (pulse pressure 0.1, punch 0.15) agar denyut tak rata itu tidak tertutup
  dentum rendah. 13B stock idle 1000 rpm (950 bisa mati setelah idle lama). Tes `idle_hold`.

### Fase 4 – Monitoring ✅ selesai
- Dashboard yang bisa diatur: gauge analog/digital per channel, tata letak tersimpan, alarm dan indikator status sensor.
- Data logging:
  - pilih channel dan laju, start/stop, marker event;
  - grafik terhadap waktu dan rpm, zoom/pan;
  - ekspor CSV;
  - bandingkan sesi, ditautkan ke versi kalibrasi.
- Dyno: ekspor CSV, satuan imperial (HP = lb-ft × rpm / 5252), perbandingan sebelum dan sesudah tuning.

Implementasi:
- **Channel log** (`src/sim/DataLog.*`): 43 channel (50 sejak Fase 5 + cam) (key, nama, satuan, grup, getter dari telemetri). Sampel
  diambil di thread simulator per blok render menurut waktu simulasi (10/20/50/100 Hz), jadi laju log tidak
  bergantung pada frame rate UI. `LogSession` menyimpan mesin, nama + revisi kalibrasi, laju, dan marker.
- **CSV**: baris header `# key: value` (sesi, mesin, kalibrasi, revisi, laju), baris `# marker: t, label`, lalu
  kolom `time` + channel yang dipilih. Impor CSV menolak file yang bukan log EngineSim. Tes: `log_test`.
- **UI Data Logging** (`src/ui/Logging.cpp`): Record `R`, marker `M`, marker otomatis saat aksi proteksi, limp
  mode, dan ganti gigi; tabel sesi; overlay sesi pembanding; 1–6 panel grafik (ImPlot subplot, sumbu X
  tertaut) terhadap waktu atau rpm; saat merekam grafik mengikuti 30 s terakhir, tombol Fit menampilkan sesi
  penuh.
- **Dashboard Custom** (`src/ui/Dashboard.cpp`): grid widget (gauge analog, digital, bar) untuk channel log
  mana pun, ambang warning/alarm bawah dan atas (warna dan kedip), daftar alarm aktif, strip status sensor
  (merah = ECU memakai nilai fallback). Tata letak disimpan ke `dashboard.cfg` di samping exe.
- **Dyno**: Nm/kW atau lb-ft/hp, ekspor CSV per run, run baseline dengan grafik delta dan delta puncak;
  label run memuat mesin dan revisi kalibrasi.
- **EGT** (diperbaiki sebelum fase ini): sensor EGT kini membaca gas setelah port buang yang melepas panas ke
  dinding port (Dittus–Boelter, faktor aliran berdenyut 1.8, panjang port 4·D, dinding = coolant + 120 K).
  Idle turun dari 800–959 °C ke ±560–740 °C. Sisa selisih ke mesin asli (±300–550 °C) berasal dari pembakaran
  idle yang lambat (CA50 ±30° ATDC); mempercepatnya membuat idle beberapa preset tidak stabil, jadi ditunda.

### Fase 5 – Motorsport ✅ selesai
- Launch control dan 2-step/3-step (pemotongan pengapian/bahan bakar + retard), flat shift (cut saat ganti gigi tanpa angkat gas).
- Traction control dari slip roda yang sudah ada di `Vehicle`.
- Rolling anti-lag (memakai ALS yang sudah ada).
- Boost by gear dan transbrake.
- Nitrous: injeksi N₂O dengan tambahan oksigen dan efek pendinginan muatan, plus pengayaan bahan bakar.

Implementasi:
- **Input digital** (`DigitalInputs` di `src/ecu/Sensors.h`): saklar kopling (pedal > 50 %), transbrake, saklar
  arming nitrous, tombol rolling anti-lag, sinyal ganti gigi, dan kecepatan roda penggerak. ECU membacanya
  apa adanya (tanpa model lag/noise).
- **`Ecu::motorsportStep`**: satu limiter aktif sekaligus, urutan 2-step → 3-step → flat shift → shift cut →
  rolling ALS. Limiter memotong spark (atau bahan bakar) dengan porsi yang naik dari 0 di limit − band ke 100 %
  di limit + band. 2-step/3-step/rolling ALS memakai timing absolut (launch timing / ALS timing); flat shift
  menahan rpm saat kopling diinjak (+ margin) dengan retard. Bahan bakar dari silinder yang dipotong terbakar
  di manifold (letupan), dan panasnya kini ikut menaikkan EGT dan memutar turbin — itulah yang membangun
  boost di 2-step. Base map diukur ulang (versi 16).
- **Traction control**: slip = (roda penggerak − kecepatan mobil) / max(kecepatan, 10 km/h); target slip berupa
  kurva atas kecepatan; PI dengan anti-windup; 40 % pertama pengurangan berupa retard, sisanya spark cut
  (maks 90 %).
- **Transbrake** (gearbox otomatis / auto-clutch): roda dikunci, mesin dibebani seperti torque converter saat
  stall (beban ∝ rpm², stall ±45 % rev limit); tombol ikut meng-arm 2-step. Lepas tombol → kopling menggigit.
- **Anti-lag**: parameter yang dulu tetap (−30°, throttle 10 %, 2 s, > 2500 rpm) kini kalibrasi.
- **Nitrous**: N₂O masuk ke port sebagai muatan setara udara ×2.2 (oksigen 1.57× udara + panas dekomposisi),
  0.32 g/s per hp shot, pendinginan muatan, kit wet (bahan bakar sendiri, ±AFR 12.5 untuk porsi N₂O) atau dry
  (ECU menambah bahan bakar menurut nilai aliran N₂O di kalibrasinya). Kontroler: arming, TPS, jendela rpm,
  ECT, kecepatan, delay, ramp progresif, retard, mati saat lean. Botol berkurang; aliran turun di 15 % terakhir.
- **UI**: Engine Control › Launch / shift dan Traction control; Boost Control › Anti-lag dan Nitrous; tombol
  `T` (transbrake), `G` (rolling ALS), `X` (arming nitrous); status aktif di kanan baris judul section; 5
  channel log baru dan marker otomatis "launch" / "nitrous on".
- **Hasil `motorsport_test`**: 2-step I4 tertahan ±4100 rpm dengan letupan; turbo besar di 2-step dengan
  timing −15° vs +15°: turbo 69k vs 59k rpm, EGT 666 vs 547 °C; flat shift: maks 5332 rpm (tanpa: 6983);
  shift cut memangkas lonjakan rpm saat ganti gigi; TC di grip 0.6: slip rata-rata 151 % → 17 % dan mobil
  lebih cepat; transbrake menahan mobil di ±2700 rpm dengan boost 1.3 bar lalu meluncur; rolling ALS menahan
  rpm dan membangun boost; nitrous 100 hp di dyno: +99 hp, AFR 12.4 (wet) / 12.3 (dry), lean → mati.
- Ikut diperbaiki: pengayaan laju-MAP (ECU menangkap idle yang turun) tidak lagi dihitung sebagai transien.
  Sebelumnya setiap turunan idle me-reset closed loop, sehingga idle yang naik-turun hampir tidak pernah masuk
  closed loop (tes baterai macet: closed loop 40 % waktu, λ 0.875 → sekarang 100 %, λ 0.999).
- Belum: kontrol VVT/VTEC oleh ECU, torque management, kontrol berbasis gigi selain boost.

### Setelah Fase 5 – K20A, VTEC / VTC, misfire dan letupan
- **Preset 0 kini K20A-style (i-VTEC)**: 86 × 86, CR 11.5, 4 katup 35/30 mm, cam low 236°/9.8 mm (overlap kecil:
  idle bersih), cam high 272°/12.0 mm mulai 5800 rpm di beban, VTC 50°, limiter 8600 rpm, flywheel 0.12, runner
  260 mm, header 4-2-1 primer 380 mm, transmisi rasio rapat DC5. Dyno: 238 Nm @ 6000, **220 PS @ 7000–7500**.
  Preset 16 (I4 turbo) tetap memakai I4 generik lama.
- **VTEC**: profil cam kedua (durasi/lift intake & exhaust). ECU memindah ke cam high di atas rpm switch-over saat
  MAP dan coolant cukup, dengan histeresis; spool valve butuh tekanan oli dan ±80 ms. Sumbu rpm tabel VE punya
  titik tepat di kiri-kanan switch-over dan rig base map mengukur keduanya (base map versi 17).
- **VTC**: phaser intake kontinu dari peta advance (rpm × MAP, tabel kalibrasi baru), ±200°/s, butuh oli.
  UI: Engine Setup › Valvetrain (hardware + grafik profil low/high) dan Engine Control › Cam control.
- **Misfire**: siklus yang di-cut (DFCO/limiter, termasuk muatan yang masuk saat cut) tidak dihitung misfire;
  penyebab misfire dicatat (lean, spark, fouled, rich, dilution) — alat `misfire_probe`.
- **Letupan (afterfire)**: perlu oksigen (gas buang campuran kaya tidak punya), perlu campuran dalam batas nyala
  (λ < ±1.7: jejak bahan bakar saat fuel cut terlalu tipis), dan muatan yang lolos dari silinder yang menyala
  (scavenging overlap, pembakaran terlambat) terbakar kontinu di port (panas, tanpa letupan). Letupan tetap ada
  dari muatan yang misfire / di-cut (2-step, rotari brap) dan saat overrun.
- **DFCO**: delay 0.25 s sebelum fuel cut (blip/angkat gas singkat tidak memotong), pengayaan keluar-DFCO 150 %
  yang meluruh 0.25 s — setelah cut, gas sisa di ruang bakar adalah udara, pada vakum tinggi hampir sebanyak
  muatan segar, sehingga siklus pertama sangat kurus. Titik resume dan antisipasinya kini kalibrasi.
- **VE generik** memperhitungkan overlap cam (cam overlap kecil menangkap lebih banyak udara di beban rendah /
  putaran rendah) — K20A tidak lagi mati sebelum base map pertama selesai diukur.
- **Hasil K20A** (`misfire_probe`): idle, cruise, WOT dan deselerasi 0–2 misfire dan 0–1 letupan; idle 860 rpm
  (simpangan ±50). Sebelumnya I4 lama: ratusan misfire saat blip/deselerasi dan letupan saat WOT dan idle.
- Preset 20 (V6 supercharger sentrifugal): gain idle lebih lembut (volume intake supercharger besar).

### Engine view 2.5D
- `src/ui/EngineView3D.*` menggantikan animasi 2D lama: setiap part (crank berbobot imbang, rod, piston dengan
  alur ring, dinding liner, head dengan port, katup bentuk T, follower, lobe cam yang berputar setengah putaran
  engkol; rotari: housing epitrochoid, rotor dengan roda gigi, poros eksentrik, port, busi) berupa bentuk datar
  cembung yang diberi ketebalan, ditempatkan per silinder sepanjang poros engkol. Proyeksi perspektif software di
  ImGui draw list, culling sisi belakang, diurutkan per irisan sepanjang poros lalu per lapisan.
- Kamera: drag = putar, klik kanan/tengah = geser, roda = zoom, klik ganda = reset; tombol Front / Side / 3/4 dan
  slider tebal potongan. Menampilkan lift katup, VTEC (lobe cam tinggi) dan VTC langsung dari telemetri.

### Fase 6 – Simulasi lanjutan ✅ selesai
- Peta efisiensi kompresor dan turbin yang bisa dimuat.
- Model valve float dari pegas katup dan massa komponen.
- Perbaikan model termal dan dyno.

Implementasi:
- **Peta turbo** (`src/sim/TurboMap.*`): peta kompresor = garis kecepatan (maks 10 × 12 titik) berisi aliran
  terkoreksi (298 K / 101.325 kPa), rasio tekanan, dan efisiensi; peta turbin = aliran tereduksi
  m·√T/p terhadap rasio ekspansi + efisiensi terhadap U/C + diameter roda. Tiap garis di-resample sepanjang
  panjangnya, diinterpolasi antar garis, dan di luar garis memakai fan law. Titik di atas puncak garis = surge,
  di bawah ujung garis = choke. Turbin dari peta dijadikan luas nosel ekuivalen (stabil seperti model lama).
  Bawaan: 6 kompresor (44–76 mm + kepala supercharger sentrifugal) dan 4 turbin (sintetis, bentuk realistis).
  Muat / simpan CSV (`speed,flow,pr,eff`; flow juga `flow_gs` / `flow_lbmin`; turbin `er,mfp` + `uc,eff`).
  Model generik (slider ukuran) tetap default; peta dipilih di Boost Control. UI: peta dengan pulau efisiensi
  (marching squares), garis surge, jejak titik operasi, kurva efisiensi turbin.
- **Valvetrain dinamis** (`src/sim/Valvetrain.*`): katup = massa pada pegas, digerakkan lewat train elastis
  (kekakuan per tipe lifter: pushrod ±5 kN/mm, bucket 12 kN/mm), mendarat di dudukan elastis (restitusi ±0.45).
  Satu event katup diintegrasi per rpm (dihitung ulang tiap rpm berubah 1.5 %), hasilnya tabel deviasi dari
  lift cam yang langsung masuk ke luas aliran katup. Penggeraknya profil pengganti (1 − x²)³(1 + 1.15x²) dengan
  kelengkungan hidung sama: profil asli tidak punya ramp sehingga train ikut bergetar. Telemetri: loft,
  bounce, terlambat menutup. Pegas default pushrod diberi margin lebih (train elastis float lebih awal).
  K20A: float ±9300 rpm (limiter 8600); pegas 60 % → float ±7400 rpm dan torsi di 7800 rpm hilang.
- **Ambient**: tekanan udara dari ketinggian (atmosfer standar), per thread simulasi (`kPatm`), dibaca ECU
  sebagai sensor baro (alpha-N, boost gauge, tekanan injektor, overboost). Base map diukur di tekanan itu.
- **Intercooler**: efektivitas terhadap suhu inti; inti menyerap panas kompresor dan membuangnya ke udara yang
  ditiup (kecepatan kendaraan atau kipas sel dyno) → heat soak saat diam / dyno tanpa kipas.
- **Dyno**: mode step test (tahan tiap rpm sampai stabil lalu dirata-rata), kipas sel (radiator + intercooler),
  faktor koreksi SAE J1349 / DIN 70020 / ISO 1585 / SAE J607 dari suhu dan tekanan saat run, data per titik
  bertambah (boost, EGT, timing, IAT, BSFC), ekspor CSV memuat semuanya. Channel log baru: efisiensi kompresor,
  suhu inti intercooler, suhu charge, valve float, loft.
- Ikut diperbaiki: lift VTEC memakai dinamika cam tinggi saja (cam rendah hanya kinematis saat terkunci).
  Sebelumnya, cam rendah yang float ikut terbawa walaupun rocker sudah dikunci ke cam tinggi. ECU kini punya
  kompensasi beban "drive": katup idle dibuka lebih dulu saat transmisi otomatis masuk gigi, dan lebih lebar
  saat transbrake ditahan. Tanpa itu idle melawan transbrake berayun 400–900 rpm dan bisa mati. Rig base map
  memakai kipas sel default (50 km/h), sama dengan dyno (base map versi 20).
- Tes: `phase6_test`, alat `valve_probe`.

### Fase 7 – Konfigurasi ECU, torque management, kontrol per gigi ✅ selesai
- **Trigger** (`Engine::triggerStep`, kalibrasi `trigger_pattern`, `cam_sensor`): roda 60-2, 36-1, 36-2-2-2,
  24-1, 12-1, atau 4 gigi + gigi cam. Kecepatan CKP diukur per gigi (roda bergigi sedikit = pembacaan lebih
  jarang). Sudut engkol baru diketahui setelah celah gigi lewat (90° sebelum TMA silinder 1, + 2 gigi untuk
  mengenali celah); sebelum itu tidak ada percikan / bahan bakar. Fase siklus diketahui setelah gigi cam lewat;
  sebelum itu (atau tanpa sensor cam) injeksi semi-sequential. K20A: 36-2-2-2 sinkron dalam 50°, 60-2 / 36-1
  ±290°, roda 4 gigi + cam 780°; semua hidup dalam 0.5–0.7 s.
- **Injeksi**: sequential, semi-sequential (tiap port dua kali per siklus, setengah), batch (semua injektor
  bersamaan di satu sudut silinder 1). Rotari tetap sequential.
- **Pengapian**: tipe coil di ECU Setup; tabel dwell vs tegangan aki (default 1.3 × waktu isi coil × 14/V) dan
  batas duty dwell. Fisika: energi = E·(1 − e^(−3·dwell/τ)), τ = waktu isi × 14/V, dwell maks = selang antar
  percikan coil − 1.2 ms. Dwell 0.25 ms pada I4 turbo: 18 mJ, 266 misfire spark, torsi 434 → 236 Nm.
- **Torque management** (`Ecu::torqueStep`): estimasi torsi = muatan udara silinder / muatan penuh NA (%),
  batas per gigi. DBW: batas throttle diintegrasikan ke batas (bersih); sisa di atas batas: retard (±15 %
  pertama) lalu spark cut. K20A gigi 1 batas 60 %: DBW torsi kopling 190 → 63 Nm (beban 58 %), throttle kabel
  179 → 117 Nm.
- **Kontrol per gigi**: limiter dan trim timing per gigi dari sensor posisi gigi (gigi 1 dibatasi 5000 rpm →
  maks 5100 rpm).
- **Mesin**: pengali friksi (×1.5 → torsi 6000 rpm 237 → 219 Nm) dan redline (zona merah tach, lampu Shift;
  default limiter − 300).
- UI: ECU Setup (Trigger, Injection, Ignition + tabel dwell, Hardware: model ECU / I/O / CAN "not supported"),
  Engine Control › Torque / gear, Engine Setup › Engine (redline, friksi). Base map versi 21. Tes:
  `phase7_test`.
- Ikut diperbaiki di tes: severity float berayun antar siklus begitu katup float (tes memakai nilai terburuk),
  auto-tune VE pada idle yang naik-turun diberi waktu belajar 20 s.
- Diketahui saat itu: tip-in dari idle kadang jatuh ke misfire kurus beruntun dan mati — penyebabnya ditemukan dan
  diperbaiki setelah Fase 7 (bahan bakar yang keluar mundur lewat throttle dihapus, lihat di bawah).

### Setelah Fase 7 – Idle lebih halus
- Gejala: idle naik-turun dan bunyi "dung" — katup idle melompat dari ±10–15 % ke 30–56 % sesaat, siklus
  berikutnya terlalu terisi dan meledak keras, rpm terlempar lalu turun lagi.
- Penyebab: kontrol idle (timing dan katup) memakai rpm mentah, yang ikut riak di antara dua pembakaran. Timing
  idle (0.04°/rpm) berganti tiap siklus mengikuti riak itu → pembakaran tidak rata; error katup ikut berkedut.
- Perbaikan: kontrol idle memakai rpm yang dirata-rata sekitar satu selang pembakaran (K20A ±35 ms, V10 ±14 ms) —
  riak hilang, penurunan rpm yang sebenarnya tidak tertunda. Pendekatan lain (katup dibuat lambat / dibatasi lajunya)
  diuji dan ditolak: mesin cam besar (V10, V12, flatplane, flat-6) butuh katup yang cepat dan bisa mati tanpa itu.
- Hasil (`idle_probe`, 12 s idle): K20A ±49 → ±24 rpm, CoV IMEP 32 → 9 %, katup maks 56 → 25 %, "dung" 1 → 0;
  I3 / I6 / V6 / I5 / flat-4 / 13B CoV 22–29 % → 10–15 %. Mesin cam besar tetap lumpy (karakter overlap).
- **Bug bahan bakar hilang saat tip-in (diperbaiki)**: di WOT rpm rendah dengan cam overlap / IVC lambat, muatan
  yang sudah masuk silinder terdorong balik ke port, runner, plenum, lalu keluar mundur lewat throttle. Gas yang
  keluar mundur itu **dihapus** (NA: dianggap hilang ke atmosfer; boost: tidak masuk ke pipa charge, dan aliran
  maju dari charge pun hanya membawa udara). Neraca bahan bakar saat blip V8 Roots: ±150–220 mg per 50 ms (60–70 %
  dari yang disemprot) hilang di throttle → λ silinder 1.5–3 → misfire kurus beruntun → mati. Inilah stall
  "acak" di survey sejak Fase 6 (V8 Roots / K20A, imperfection 0 / 1).
  Sekarang: NA — gas yang keluar mundur ditahan sebagai "standoff" di depan throttle (maks ±volume inlet) dan
  terhisap kembali lebih dulu (air box menahan semuanya, velocity stack terbuka hanya ±40 % — sisanya lepas ke
  udara; tanpa itu 26B peripheral port banjir saat cranking); boost — masuk ke pipa charge, aliran maju membawa komposisinya; perubahan suhu
  plenum mempertahankan komposisi. Karburator hanya menakar bahan bakar dari udara segar (puff standoff sudah
  membawa bahan bakarnya; menakar ulang membuat AFR ±2.7 dan mati). Base map versi 22.

### Setelah Fase 7 – EGT
- Gejala: EGT idle terlalu tinggi (single thumper 730–750 °C, mesin nyata ±350–500 °C), EGT naik tajam saat gas
  dilepas dari putaran tinggi (K20A +360 K, single carb sampai 1370 °C), padahal EGT WOT justru terlalu rendah
  (K20A ±550 °C, mesin nyata ±850–950 °C).
- Penyebab dan perbaikan:
  1. Suhu gas keluar silinder dirata-rata dengan bobot q / massa yang tersisa di silinder: gas terakhir (overlap,
     dingin di WOT; residu panas di idle) paling menentukan. Sekarang rata-rata berbobot massa per event buang.
  2. Campuran yang lolos saat overlap menyala di port bila gas blowdown (suhu saat katup buang membuka) panas, bukan
     menurut rata-rata gas yang sudah tercampur campuran dingin.
  3. Panas afterfire dibagi aliran gas buang yang sebenarnya keluar dari silinder (bukan aliran throttle yang
     langsung berhenti saat gas dilepas), dirata-rata sama; kenaikan suhu dibatasi 700 K.
  4. Sensor EGT = termokopel di header: konveksi dari gas (kuat di aliran cepat, lemah di idle / saat gas dilepas),
     radiasi ke dinding pipa yang memanas pelan. Di idle membaca jauh di bawah suhu gas, di WOT hampir sama.
  5. Port buang (didinginkan air) mengambil lebih banyak panas dari gas idle yang lambat (batas Nusselt laminar).
- Hasil (`egt_trace`): idle K20A 641 → 445 °C, single thumper 744 → 522 °C, I4 turbo 704 → 485 °C; WOT K20A
  544 → 825 °C, I4 turbo 976 °C (sebelum turbin), 13B 895 °C. Lepas gas dari redline: K20A +64 K lalu turun,
  single carb +56 K. Suhu gas di WOT ikut menentukan kecepatan gelombang di pipa → base map versi 23.
- Ikut menyesuaikan: gas WOT yang lebih panas memberi turbin lebih banyak energi — wastegate kini bisa membuang
  2.5× luas turbin (sebelumnya 1.3×: boost merayap 0.4 bar di atas pegas). Transbrake: beban converter naik dalam
  ±0.3 s (paket kopling terisi tekanan oli) dan feed-forward katup idle saat transbrake 35 %.

### Setelah Fase 7 – Bunyi "ngiing" saat mesin diam
- Gejala: di 0 rpm terdengar nada tinggi (K20A ±1.4 kHz dari intake, ±1.2 kHz dari exhaust), paling keras saat
  katup intake sebuah silinder terbuka. Nadanya tidak meredam, malah naik lalu bertahan.
- Penyebab: volume kecil (port, plenum, kolektor) disambung ke pipa gelombang memakai tekanan dari sebelum
  pertukaran massa langkah itu. Telat satu sampel pada sebuah compliance bekerja seperti resistansi negatif, jadi
  resonansi runner + port mendapat energi terus. Saat mesin jalan tertutup rugi aliran; saat diam tidak ada yang
  meredam.
- Perbaikan (`WaveNetwork::step`): tekanan node dihitung trapezoidal (tengah pertukaran) - tidak menambah atau
  membuang energi. Backward Euler juga menghentikan bunyi tetapi meredam gelombang (daya puncak K20A −4 %);
  trapezoidal −2 % (sebagian tuning gelombang sebelumnya ikut digelembungkan artefak yang sama). Base map versi 24.
- Uji: `stop_probe` (crank diparkir tiap 30°, dan mesin dimatikan dengan kunci) - semua preset diam setelah kunci
  dimatikan; yang tersisa hanya gerak pelan crank yang diparkir paksa di tengah kompresi (±50 Hz, meredam).

### Setelah Fase 7 – Preset ITB (alpha-N)
- Gejala: idle AFR ±11 (target 14.7) dengan misfire terus, mesin mati saat gas dibuka ke 30 % dari idle, dan di WOT
  rpm tinggi proteksi knock memotong throttle (sweep dyno 6500 rpm: AFR 33, torsi anjlok).
- Penyebab dan perbaikan:
  1. Pengayaan laju MAP (menangkap idle yang turun pada speed density) ikut aktif pada ITB: MAP berdenyut tiap
     langkah isap dan idle cam besar turun-naik, jadi bahan bakar +40 % hampir terus-menerus (λ 0.74). Tip-in
     menambah pengayaan akselerasi di atasnya → λ 0.4, mesin tenggelam. Sekarang hanya bila MAP memang sinyal
     beban (bukan alpha-N, bukan hybrid di TPS tinggi).
  2. Auto-tune VE mensyaratkan MAP stabil, padahal pada alpha-N MAP tidak dipakai - VE ITB tidak pernah belajar.
     Syarat MAP stabil kini hanya bila MAP ikut menentukan beban.
  3. Spark WOT 36° pada CR 12.5: knock control kehabisan retard (> 9°) → proteksi. `mechAdvance` 24 → 18 (30°
     WOT, seperti K20A); daya puncak sama (169 PS) karena sebelumnya knock control sudah memundurkan timing.
- Hasil (`egt_probe 11`): idle 554 °C AFR 14.70, 3000 rpm 30 % AFR 12.90, WOT 908 °C AFR 12.81, tanpa proteksi.
  Alat baru `op_trace <preset>`: urutan egt_probe dengan titik operasi, λ per silinder dan status proteksi.

### Setelah Fase 7 – Simpan / bagikan mesin
- **Engine Setup → Engine → Save / share this engine**: simpan mesin sendiri ke *My engines* (muncul di daftar
  preset, header dan tab Engine), **Export file...** ke satu file `.engine.json` untuk dibagikan, **Import file...**
  memuat file orang lain dan menyimpan salinannya di *My engines*, **Delete** dengan konfirmasi. Author dan notes ikut
  tersimpan (tooltip di daftar).
- Isi file (`src/ecu/EngineFile.h`, implementasi di `CalibrationIO.cpp`): format `enginesim-engine` versi 1, semua
  parameter hardware ditulis per nama (geometri, valvetrain, VTEC/VTC, intake, bahan bakar, exhaust, rotari, forced
  induction termasuk peta turbo, kendaraan, nitrous, karakter suara, komponen) plus kalibrasi ECU yang sedang
  dipakai. Kondisi bench (gas, kunci kontak, dyno, udara sekitar, sensor rusak, listener) tidak ikut, jadi tetap
  saat ganti mesin.
- Field yang tidak ada di file memakai nilai mesin yang sedang aktif; nilai di luar batas di-clamp, firing order
  rusak diganti default. File tanpa kalibrasi → kalibrasi dasar dibuat dan base map diukur seperti preset.
- Disimpan di folder `engines/` di samping exe. Uji: `engine_file_test` (24 preset round trip identik, peta turbo,
  file sebagian / rusak, clamp, simpan / daftar / muat / export / hapus, mesin hasil import bisa idle).

### Paket 1 – implementasi bahan bakar dan flex fuel ✅
- **Data bahan bakar** (`src/sim/Fuel.*`): bensin (AFR 14.7, LHV 43.5 MJ/kg, HoV 350 kJ/kg, 0.745 kg/L), etanol
  (9.0, 26.9, 920, 0.789, RON 108.5 / MON 90), metanol (6.45, 20.0, 1100, 0.792, 108.7 / 88.6). Campuran dihitung
  dari fraksi volume: AFR, LHV dan HoV menurut massa; oktan alkohol non-linear (E10 +3 RON, E20 +6, E85 ±108);
  penguapan dingin alkohol memburuk kuadratik dengan kadar alkohol. Daftar di pompa: Regular 90, Premium 92 / 95 /
  98, Race 104, E10, E20, E85, E100, M100. LHV bensin turun 44 → 43.5 MJ/kg (nilai literatur); base map versi 25.
- **Tangki dan saluran**: 50 L, mulai 30 L. Pilih bahan bakar = tangki dikuras dan diisi; tombol Refuel menambah
  liter bahan bakar lain (campur menurut volume). Saluran + rail (±1 L) disirkulasi pompa lewat return line
  (120 L/jam), jadi bahan bakar baru sampai ke injektor dalam ±30 detik.
- **Efek fisika** (konstanta `kStoich` / `kLHV` dihapus): AFR stoik dan LHV dari bahan bakar di saluran (λ, energi,
  afterfire, beban termal), densitas (injektor dan jet karburator mengalirkan volume — massa ikut densitas;
  karburator: massa ∝ √densitas), pendinginan muatan saat menguap (40 % panas laten dari udara: bensin ±9 K, E85
  ±25 K, metanol ±60 K → VE naik, knock turun), kecepatan api (alkohol lebih cepat), penguapan dingin di film port
  dan di silinder.
- **Knock dari oktan**: ambang suhu end-gas = 940 K + 10 K per angka oktan indeks di atas premium 95
  (±1.2° spark knock-limited per ON). OI = RON − K·(RON − MON), K dari +0.35 (NA) turun ke −0.35 di boost tinggi.
  Premium 95 tetap persis seperti kalibrasi sebelumnya.
- **Sensor flex fuel** (`kSnsFlex`, frekuensi, lag 0.8 s, bisa diberi gangguan): kadar alkohol di saluran. ECU:
  AFR stoik dari campuran massa (kalibrasi `stoich_gasoline` / `stoich_alcohol` — metanol perlu 6.45 karena sensor
  tidak bisa membedakan), densitas untuk massa injektor, dan empat kurva atas kadar alkohol: trim bahan bakar,
  tambahan spark, pengayaan dingin, pengali ambang knock. Tanpa sensor / sensor rusak: `flex_fallback_pct`.
  Validasi kalibrasi memberi peringatan bila AFR stoik yang dipakai ECU tidak cocok dengan bahan bakar di tangki.
- **UI**: Fuel system (Engine Setup dan Fuel Tuning): pilihan bahan bakar, tangki, isi ulang, sensor flex dipasang;
  tab Fuel Tuning › Flex fuel. Channel log baru: target lambda, flex fuel %, AFR stoik ECU. File mesin menyimpan
  `fuel_type` dan `flex_sensor`.
- **Hasil** (`fuel_test`, K20A dengan kalibrasi premium):
  - regular 90 knock lebih banyak (5500 rpm: retard 5.9° vs 2.9°), race 104 tanpa retard;
  - E85 + sensor: λ tetap di target, torsi +4 %; E85 tanpa sensor: λ 1.27 (ECU yang belajar menarik ke 0.91);
  - metanol: dengan stoik alkohol 6.45 dan injektor 2.3× torsi +11 %, VE +5.6 % (pendinginan muatan); dengan
    injektor standar duty 126 % → lean;
  - isi 20 L E85 di atas 30 L premium → E34, sensor naik bertahap (4.6 % setelah 5 s, 33.5 % setelah 2 menit);
  - start dingin −10 °C: E85 / E100 tanpa pengayaan dingin flex tidak hidup, E85 dengan pengayaan hidup;
    pengayaan penuh justru membanjiri (film alkohol terus menyuplai setelah start), jadi default ±50 % untuk E85;
  - karburator V8 dengan jet bensin pada E85: λ 1.61.

### Paket 2 – implementasi sensor knalpot ✅
- **Wideband dari gas di pipa** (`Engine::lambdaPipe`): setiap aliran keluar katup buang dicatat komposisinya —
  udara bebas, bahan bakar tak terbakar, dan produk pembakaran yang membawa λ muatan siklus itu (campuran kaya
  meninggalkan CO / H₂ yang masih kekurangan oksigen; campuran lean: kelebihan udara jadi udara bebas). Penanda
  terpisah untuk produk kaya sempat dicoba, tetapi hilang di gas buang yang balik ke intake saat idle (EGR internal)
  sehingga sensor membaca terlalu lean. Gas itu bercampur di kolektor (atau
  rumah turbin + downpipe) dengan waktu tinggal = volume / aliran volume, lalu sensor menambah jeda transport dan
  lag-nya sendiri. λ = oksigen ÷ (bahan bakar × AFR stoik). Bahan bakar tak terbakar dihitung 0.6× (berdifusi lebih
  lambat dari O₂ melalui penghalang sensor) → misfire terbaca lean. Hasil (`exhaust_sensor_test`, K20A): beban
  parsial dan WOT kaya sama dengan silinder (±0.01), 50 % spark dipotong: sensor 0.97 sementara silinder 0.81.
  Port injection: campuran yang lolos saat overlap membawa bahan bakarnya sendiri, jadi terbaca seperti muatan.
- **Posisi wideband** (turbo): kolektor sebelum turbin atau downpipe sesudahnya (default) — jeda 22 vs 53 ms di
  3500 rpm, volume campur lebih besar. ECU tahu posisi sensornya: estimasi jeda auto-tune ikut lebih panjang.
- **ECU menahan adaptasi saat misfire**: deteksi misfire dari kecepatan crank (input `misfireCount`); 0.5 s setelah
  misfire STFT dan auto-tune VE tidak belajar (bahan bakar tak terbakar membuat sensor membaca lean).
- **Fouling busi diperlambat** (0.02 → 0.0035 per detik per 50 K di bawah 450 °C): karbon menumpuk dalam hitungan
  menit, bukan detik. Sebelumnya I4 turbo dengan idle sedikit kaya (λ 0.93 di detik-detik awal) mengotori busi
  dalam ±20 s, lalu misfire → sensor lean → ECU memperkaya → mati (idle hold 30 s).
- **EMAP** (`kSnsEMAP`, 10–710 kPa): tekanan manifold sebelum turbin (NA: rata-rata port buang). Rasio drive
  pressure = EMAP ÷ MAP (telemetri, log, UI). Aturan proteksi baru **High drive pressure** (peringatan 2.0, batas
  2.6, 1 s, aksi boost reduction; hanya turbo, sensor terpasang dan di bawah boost).
- **EGT**: termokopel per primary (opsional, `egt_per_cyl`) dengan model probe yang sama (konveksi + radiasi ke
  dinding); yang terpanas ikut aturan High EGT. Termokopel sesudah turbin (`kSnsEGT2`): gas turun sebesar kerja
  turbin (daya rata-rata ÷ aliran rata-rata × cp, aliran wastegate tercampur) — I4 turbo 5000 rpm: 71 K.
- **File / UI / log**: `emap_sensor`, `wideband_pos`, `egt_per_cyl`, `egt_post_turbo` di file mesin; bagian
  Exhaust sensors di Engine Setup › Exhaust (pemasangan + bacaan, bar EGT per silinder); channel log baru: EMAP,
  rasio drive pressure, EGT sesudah turbin, EGT silinder terpanas.
- **Catatan model (belum diubah)**: EGT naik untuk campuran kaya di model (silinder +30 % bahan bakar ±20 K lebih
  panas), padahal di mesin nyata campuran kaya mendinginkan gas buang. Penyebab: panas pembakaran kaya dihitung
  seperti semua udara terbakar sempurna (tanpa CO / disosiasi) dan durasi bakar memanjang. Tes per silinder memakai
  spark yang dimundurkan (silinder itu +47 K).
- **Catatan regresi**: start 26B (rotari 4-rotor race) peka terhadap urutan noise sensor - sensor baru yang menarik
  angka acak dari generator yang sama sempat membuatnya gagal start pada satu survey (IMP 0). Noise EGT per silinder
  kini hanya diambil bila sensornya terpasang; start 26B rapuh (cenderung banjir) sudah ada sebelumnya.

### Paket 3 – implementasi peta aliran dan kesehatan mesin ✅
- **Data aliran dari fisika** (`src/sim/FlowStats.h`, `Engine::flowStep`): untuk tiap bagian jalur gas — inlet
  (kompresor pada mesin boost), blow-off / bypass, throttle, katup intake, katup buang, turbin, wastegate, knalpot —
  aliran maju dan aliran mundur dicatat **terpisah** setiap langkah simulasi lalu dirata-rata ±0.15 s. Aliran yang
  bolak-balik dalam satu siklus jadi terlihat dua arah: reversion ke port, standoff di depan throttle, gas buang yang
  tertarik balik saat overlap, surge kompresor. Ditambah tekanan dan suhu tiap volume (udara luar, keluaran kompresor
  sebelum / sesudah intercooler, plenum, port intake, port buang, gas keluar silinder, kolektor, sebelum / sesudah
  turbin). Hanya pencatatan: tidak ada state fisika yang diubah.
- **Kesehatan** (`src/sim/Health.*`, tanpa UI sehingga bisa dites): tiap komponen dan bagian dalam mesin diberi level
  hijau / kuning / merah dengan alasan yang bisa dibaca. Ambangnya:
  - dari aturan proteksi kalibrasi (peringatan / batas, ditambah status aturan dari ECU): EGT (header, turbin),
    overboost (plenum), drive pressure (turbin, hanya di bawah boost), knock;
  - dari batas komponen (`ComponentModel`): beban inersia per part (piston, rod, crank — `partSafeRpm` baru; kuning
    85 %, merah 100 %), valve float (kuning 5 %, merah 50 % = ambang kerusakan);
  - dari fisika langsung: knock retard terhadap otoritas knock control (kuning 40 %, merah 90 % = kehabisan retard),
    busi (pre-ignition dari 850 °C, fouling kuning 15 % / merah 40 %, energi percikan < 1× kebutuhan), turbo (kuning
    95 % / merah 100 % kecepatan puncak, surge), intercooler heat soak (inti 20 / 40 K di atas udara luar), throttle
    dibatasi proteksi (merah) atau torque management (kuning).
  - Panel: check engine, knock, busi, sensor (rusak terdeteksi = merah; gangguan yang tidak terdeteksi ECU, mis.
    sensor macet = kuning), katup, rod, crank, piston, perbaikan.
- **Live Dashboard › Flow map** (`src/ui/FlowMap.cpp`):
  - skema dibangun dari konfigurasi: filter → kompresor turbo / supercharger (Roots / screw / sentrifugal, dengan belt
    ke crank) → intercooler → blow-off / bypass → throttle, karburator atau ITB per runner → plenum / air box → runner
    + fuel rail → silinder (rotari: rotor) → primary → kolektor → turbin + wastegate (poros ke kompresor) → katalis →
    muffler → ujung knalpot. Komponen yang tidak dipasang tidak digambar.
  - partikel: kecepatan mengikuti kecepatan gas (aliran massa ÷ densitas ÷ luas pipa dari diameter yang dikonfigurasi),
    warna mengikuti suhu gas (biru dingin → oranye panas), partikel berongga = gas yang bergerak mundur. Tebal pipa
    mengikuti tekanan. Silinder diwarnai knock retard-nya, titik busi dan tanda katup diwarnai keadaannya.
  - hover node / pipa → tekanan, suhu, aliran maju / mundur, kecepatan gas; kompresor: efisiensi, aliran terkoreksi,
    surge margin; turbin: rasio ekspansi, efisiensi, U/C, drive pressure. Klik → panel terkait (Boost Control ›
    Hardware, Engine Control › Throttle, Ignition Tuning › Knock control, Engine Setup › Exhaust / Components,
    Fuel Tuning › Fuel system, Sensor Configuration, Engine Protection). Tile Repair memperbaiki mesin yang rusak.
  - sensor knalpot (lambda, EGT, EGT2, EMAP, EGT per primary) selalu digambar di posisi pasangnya; **mode diagnosis**
    menggambar semua sensor di posisinya dengan bacaan ECU, yang diberi gangguan atau ditolak ECU berkedip merah;
    sensor di luar jalur gas (VSS, gigi, aki) didaftar di bawah peta.
  - gaya: tema aplikasi (gelap, aksen oranye); hijau / kuning / merah hanya untuk keadaan komponen.
  - opsi baris perintah baru `--tab KEY` (mis. `--section 9 --tab flowmap`) dan `--start` (menyalakan mesin), dipakai
    untuk tangkapan layar otomatis.
- **Hasil `flow_test`**:
  - K20A 3000 rpm gas 10 %: throttle 17.9 g/s + bahan bakar 1.2 = katup intake 19.3 g/s, katup buang 19.0, plenum 38 kPa;
    WOT 5500 rpm: 109.1 + 8.4 = 117.5 g/s;
  - ITB 2500 rpm WOT (overlap besar): reversion 6.7 dari 44.8 g/s, standoff 22.9 g/s mundur lewat stack (58.0 maju),
    gas buang tertarik balik 4.4 g/s;
  - I4 turbo 4500 rpm WOT (1.10 bar): kompresor = throttle 183 g/s, keluar kompresor 128 °C → sesudah intercooler 62 °C,
    EMAP 222 → downpipe 104 kPa, gas 1026 → 956 °C melewati turbin; lepas gas: blow-off membuang 86 g/s; tanpa
    blow-off: surge 20 g/s mundur dan kompresor merah;
  - level kesehatan per ambang (knock, busi, EGT, sensor, proteksi, throttle, rod / piston / crank, intercooler, turbo,
    drive pressure, rotari tanpa katup / rod): semua lolos.
- **Catatan model (belum diubah)**:
  - pipa knalpot adalah waveguide akustik: fluks massa rata-ratanya mengikuti densitas pipa masing-masing, jadi tidak
    terbawa persis antar pipa dengan suhu berbeda — pada I4 turbo turbin + wastegate melihat ±13 % lebih banyak gas
    daripada yang keluar katup buang (224 vs 198 g/s). Peta aliran menampilkan apa adanya;
  - K20A sempat knock di beban ringan (sudah ada sebelum paket 1–3, dicek pada commit 7355803) — diperbaiki, lihat di bawah.

### Pembaruan peta aliran – diesel dan 2-tak (2026-11-21)
- **Diesel**: tanpa throttle dan blow-off valve; turbin VGT dengan cincin vane (sudut mengikuti bukaan, tanpa wastegate);
  jalur EGR dari manifold buang (sebelum turbin) naik di kiri mesin lewat pendingin (bila ada) dan katup ke plenum —
  partikel dari aliran EGR terukur, warna dari suhu gas sebelum / sesudah pendingin; common rail di atas silinder dengan
  pompa tekanan tinggi (tebal garis mengikuti tekanan rail) atau pompa injeksi dengan satu pipa per silinder; injektor
  dan busi pijar (oranye saat panas) di tiap silinder; asap hitam di ujung knalpot mengikuti FSN, NOx / FSN di sebelahnya;
  katalis disebut oxidation catalyst. Tooltip: EGR (bukaan, g/s, porsi, suhu), pompa (rail, kuantitas, pilot / post),
  knalpot (NOx, jelaga).
- **2-tak**: air box → reed valve (kelopak membuka sesuai sensor reed) → karter (tekanan) → saluran transfer (kiri-kanan)
  → silinder dengan port (transfer biru, buang oranye, tanpa katup) → expansion chamber berbentuk diffuser / belly /
  baffle; DR / TE / SE siklus terakhir di bawah silinder. Kotak header tidak digambar.
- **Kesehatan**: diesel — kartu "Glow plugs" (suhu ujung, pre-heat / post-heat) menggantikan "Spark plugs"; 2-tak dan
  rotari — kartu "Ports".
- **Sensor wideband** (temuan): rentang linear 0.6–1.6 λ membuat setiap diesel (λ 1.5–8) terbaca sensor rusak (ECU memakai
  fallback 1.0, kartu Sensors "1 fault"). Kini fungsi transfer seperti sensor LSU: tegangan linear terhadap (1 − 1/λ),
  dari λ 0.6 sampai udara bebas; resolusi di λ 1 ±0.002 dengan ADC 10-bit.

### Setelah Paket 3 – Knock di beban ringan
- Gejala: K20A dengan kalibrasi bawaan knock di beban ringan — 3000 rpm MAP 34 kPa indeks 1.0–1.4 dan retard 2–6°;
  4500 / 6000 rpm gas 15 % sampai retard penuh 10°. Lampu Knock di header dan panel kesehatan ikut menyala saat cruise.
- Penyebab: kriteria knock hanya membandingkan suhu end gas (pemampatan isentropik dari kondisi IVC) dengan ambang
  ±940 K; tekanan baru diperhitungkan di atas 90 bar (boost). Di beban ringan residu panas dan advance besar membuat end
  gas justru paling panas di seluruh peta (1060–1130 K), tetapi hanya pada 12–24 bar. Di mesin nyata waktu tunda
  autoignition naik tajam saat tekanan turun (Douaud–Eyzat, SAE 780080: τ ∝ p^-1.7 · exp(3800 / T)), jadi beban ringan
  tidak knock.
- Perbaikan (`knockEquivalentK`, `src/sim/Fuel.h`): di bawah tekanan end gas beban penuh mesin NA (60 bar — K20A WOT
  58–75 bar), end gas dinilai dengan suhu yang memberi waktu tunda sama pada 60 bar: 1/T_eq = 1/T + (1.7 / 3800) ·
  ln(60 / p). Di atas 60 bar tidak berubah (kalibrasi beban penuh dan suku tekanan boost tetap). Base map versi 26.
  Referensi 50 bar dicoba dulu: siklus gas 15 % dengan advance 30–42° masih mencapai 47–52 bar dan tetap knock.
- Hasil (`knock_probe 0`, alat baru: suhu / tekanan end gas, indeks dan retard per titik operasi):
  - MAP sampai 58 kPa: tanpa retard di 2000–6000 rpm (sebelumnya 1.5–10°);
  - WOT: retard 1.8–4.4° (sebelumnya 2.6–4.0°); 6000 rpm MAP 71 kPa: 5.4° (sebelumnya 7–9°);
  - I4 turbo: end gas 670–900 K di bawah boost, tidak knock (sama seperti sebelumnya);
  - `fuel_test` beban penuh tidak berubah (5500 rpm: regular 5.9° vs premium 2.9°), `control_test`: peta +12° tetap
    knock (indeks 1.87) dan knock control menurunkannya (1.03, retard 6.3°). `flow_test` kini juga memeriksa knock /
    kepala silinder hijau saat cruise. Regresi penuh lolos.
- Diganti oleh integral Livengood–Wu di Kelompok A3 (di bawah); `knockEquivalentK` dihapus. Hasil beban ringan tetap.

### Setelah Paket 3 – Presisi fisika, Kelompok A (A1–A4)
Rujukan dicek ke sumbernya sebelum dipakai; konstanta yang tidak bisa diverifikasi tidak dipakai.
- **A1 – Sifat gas tergantung suhu dan komposisi** (`src/sim/Thermo.*`):
  - data spesies N2, O2, CO2, H2O, CO, H2: polinomial NASA-7 GRI-Mech 3.0 (salinan Cantera `data/gri30.yaml`). Dicek:
    entalpi pembentukan CO2 −393.51, H2O −241.82, CO −110.53 kJ/mol; cp kontinu di 1000 K; LHV CO 10.10 MJ/kg dan H2
    120.0 MJ/kg; γ udara 1.399 (300 K) → 1.334 (1000 K);
  - isi silinder = udara (+ uap bahan bakar, dihitung sebagai udara) dan gas terbakar dengan komposisi yang dilacak
    (residu bercampur produk baru). Energi dalam sensibel u(T), suhu dicari dari U (tabel 2 K, monoton);
  - pembakaran: semua bahan bakar yang menguap ikut terbakar. λ ≥ 1 sempurna (udara lebih tetap udara); λ < 1 seluruh
    oksigen terpakai dan sisa CO / H2 mengikuti water-gas shift K = [CO][H2O]/([CO2][H2]) = 3.5 (beku ±1740 K; dari data
    GRI dihitung 3.58 di 1740 K). Energi kimia CO / H2 tidak dilepas, jadi campuran kaya lebih dingin. Disosiasi belum;
  - komposisi atom bahan bakar: bensin CH2.0 (AFR stoik 14.70, sama dengan model), etanol C2H6O, metanol CH4O;
  - efisiensi pembakaran 0.92 → 0.97: 0.92 lama ikut menanggung kerugian campuran kaya yang kini dihitung sendiri; Heywood
    memberi 95–98 % untuk λ ≥ 1 (sisa: HC dari crevice / quench);
  - aliran entalpi di katup, kebocoran apex rotari, dan inisialisasi silinder memakai h(T) / u(T) yang sama.
- **A2 – Woschni lengkap**: w = C1·Sp + C2·(Vd·Tr)/(pr·Vr)·(p − pm); C1 6.18 saat katup terbuka, 2.28 saat tertutup;
  C2 3.24·10⁻³ m/(s·K) dari pembakaran sampai katup buang membuka; pm tekanan motoring dari IVC (n = 1.32).
  Sebelumnya: w = 2.28·Sp + 3 m/s saat terbakar.
- **A3 – Knock Livengood–Wu**: τ = s·17.68 ms·(ON/100)^3.402·(p/atm)^−1.7·exp(3800/T) (Douaud–Eyzat, SAE 780080),
  knock saat ∫dt/τ = 1. ON = indeks oktan Kalghatgi seperti sebelumnya. End gas dimampatkan isentropik dari IVC dengan
  cp variabel (entropi udara NASA), ditambah suku busi panas dan coolant panas yang lama. Indeks ke sensor / ECU:
  1 + ln(I)/0.377 (1 = mulai knock; skala sama dengan indeks suhu lama). Integral dibuka di IVC dan ditutup saat 90 %
  terbakar (atau katup buang membuka bila tidak terbakar). Sebelumnya indeks dihitung tepat di TMA, sehingga end gas
  sesudah TMA (puncak tekanan) tidak pernah dinilai. Suku tekanan boost ad hoc (1.3e-5·(p − 90 bar)) dihapus: D–E sudah
  memuat p^−1.7.
  - Prefaktor dikalibrasi ke model (praktik umum: konstanta D–E disetel ulang per mesin): s = 3.2. Dengan 17.68 ms
    murni, K20A kalibrasi bawaan bensin 95 knock berat di seluruh WOT (indeks ±3, retard 10°) karena end gas model
    isentropik (tanpa rugi panas ke dinding, tanpa suku pengenceran residu — D–E diketahui gagal dengan EGR; suku EGR
    Hoepke dkk. SAE 2012-01-0707 tidak bisa diverifikasi, jadi tidak dipakai). s = 3.2 menaruhnya kembali di batas
    knock, seperti kalibrasi sebelumnya.
- **Hasil** (`knock_probe 0`, `dyno_sweep`, `egt_probe`, `fuel_test`):
  - K20A beban parsial (MAP ≤ 60 kPa): tanpa retard di 2000–6000 rpm; WOT retard 3.4–5.5°;
  - oktan: retard regular / premium / race 7.3 / 4.3 / 0° (3000 rpm) dan 5.8 / 1.5 / 0° (5500 rpm);
  - torsi puncak K20A 240 → 187 Nm, I4 turbo 487 → 373 Nm. Efisiensi brake K20A WOT dulu ±37 % (BMEP 15.1 bar pada
    λ 0.86 — terlalu tinggi; K20A asli 206 Nm / BMEP 12.9 bar, ±30 %) karena γ tetap 1.35 untuk gas panas. Preset belum
    dikalibrasi ulang (menunggu A4);
  - EGT WOT K20A 834 → 858 °C, I4 turbo (λ 0.80) 960 → 914 °C: campuran kaya kini mendinginkan;
  - base map versi 27 (A1), 28 (A2, A3). Regresi penuh lolos.
- **A4 – Pembakaran "hybrid"** (`src/sim/Flame.h`, `Engine::burnDuration`): bentuk Wiebe tetap, durasinya dari fisika
  nyala. Model entrainment penuh (Blizard–Keck / Tabaczynski, persamaan dari model LUSIE, Int. J. Engine Research 2018)
  tidak dipakai: ia butuh data turbulensi dari CFD dan konstanta yang menurut paper itu sendiri harus disetel per mesin.
  - kecepatan nyala laminar Metghalchi & Keck 1982 (Combustion and Flame 48, Tabel 3A, dibaca dari teks paper):
    S_u = S_u0 (Tu/298)^α (p/atm)^β (1 − 2.1 f), S_u0 = B_M + B_2 (φ − φ_M)², α = 2.18 − 0.8(φ − 1),
    β = −0.16 + 0.22(φ − 1); indolene (bensin): φ_M 1.13, B_M 27.58, B_2 −78.34 cm/s. Masukan ditahan di rentang yang
    diukur (φ 0.8–1.5, f ≤ 0.2, Tu ≤ 700 K, p 0.4–50 atm): tidak diekstrapolasi. Di luar itu batas kurus dan
    pengenceran tetap urusan model misfire. (Ekstrapolasi sempat dicoba: V8 karburator dan rotari bridge-port tidak
    hidup, 6 cek regresi gagal.)
  - rasio antar bahan bakar dari satu studi (Gülder 1982: puncak 0.455 / 0.47 / 0.50 m/s iso-oktana / etanol / metanol);
    data M–K sendiri memberi metanol 1.34× bensin, tidak sejalan dengan Gülder dan data modern. Menggantikan faktor
    nyala paket 1 (etanol 0.90, metanol 0.86 — perkiraan);
  - durasi = dasar(rpm, skala turbulensi lama × 1.12) × [0.28 r + 0.72 √r (α/α_ref)^¼], r = S_L,ref / S_L. Kernel
    (0–10 % Wiebe) tumbuh laminar ∝ 1/S_L; nyala turbulen Zimont u_t ∝ u′ Da^¼ ∝ S_L^½ α^−¼ (tebal nyala δ = α/S_L;
    difusivitas α ∝ T^1.75 / p). Referensi: K20A 4500 rpm WOT saat spark (752 K, 18.3 bar). Varian dengan ν juga di
    kernel (λ_T ∝ ν^½) dicoba: beban ringan / WOT ±2× (terlalu kuat; mesin nyata ±1.5×); tanpa α: ±1.15× (terlalu lemah).
    Faktor buatan lama dihapus: λ kuadrat, residu ×(1 + 2.2 f), beban rendah ×1.45, faktor nyala bahan bakar;
  - hasil K20A: durasi WOT 53–73°, beban ringan 74–101° (±1.4–1.5×); beban parsial tetap tanpa knock; torsi puncak 184 Nm.
- **Tuning idle sesudah A4**: pembakaran idle kini lebih cepat dari faktor empiris lama (CA50 ±20–29° ATDC, dulu 36–44°),
  sehingga mesin overlap besar menyala lebih keras di antara misfire pengenceran dan idle lebih kasar (CoV rata-rata
  35 → 51 %). Seperti kalibrator: rpm idle sedikit naik (MAP naik, residu turun) dan / atau advance idle turun (base
  advance −X, mekanis +X: timing WOT putaran atas tetap). Dipilih dari grid idle (+0 / 100 / 200 rpm × 0 / 4 / 8°)
  sebagai perubahan terkecil yang idle setidaknya sehalus sebelumnya (tabel `kRetune` di `Presets.cpp`):
  I3, flat-4 −4°; V8 flatplane +100 rpm −4°; V10, V12, flat-6, I6 turbo besar +100 rpm −8°; V8 Roots +200 rpm; 20B
  +200 rpm −8°; I4 turbo +100 rpm. Thumper: pompa akselerator 1.8 → 1.3 (satu tekanan penuh = ±3× bahan bakar satu
  siklus WOT: λ ±0.5, misfire kaya dan mati saat tip-in).
  - `idle_probe` (CoV IMEP, model lama → sekarang): V12 34 → 13 %, V10 52 → 46 %, 20B 104 → 99 %, V8 Roots 33 → 28 %,
    I6 8 → 5 %, V6 8 → 5 %, I5 8 → 5 %, K20A 3.1 → 2.7 %; rotari bridge-port yang dulu mati kini idle ±1260 rpm.
    ITB race (±100 %) dan 26B (135 → 186 %) tidak membaik dengan rpm / timing idle — 26B sudah tercatat rapuh.
  - base map versi 29.

### Setelah Paket 3 – Akustik knalpot, Kelompok B
Rumus dicek ke sumbernya; tiap bagian diuji terhadap teorinya di `sound_test`.
- **B5 – Ujung pipa terbuka** (`OpenEnd`, `Waveguide.*`): dulu −0.985 × lowpass 3500 Hz yang sama untuk semua diameter,
  tanpa koreksi panjang. Sekarang model kausal Silva, Guillemain, Kergomard, Mallaroni & Norris (arXiv 0811.3625, eq. 16,
  tabel 1) untuk pipa tanpa flange: R = −(1 + n1 τs)/(1 + d1 τs + d2 τ²s²), τ = a/c, n1 0.167, d1 1.393, d2 0.457 —
  |R| = 1 − (ka)²/2 dan koreksi ujung 0.6133 a (Levine & Schwinger) di frekuensi rendah, pipa besar memancarkan lebih
  banyak nada tinggi. Biquad per ujung (bilinear), dihitung ulang saat jari-jari / suhu gas berubah. Faktor 0.985
  tetap: rugi aliran rata-rata (vortex shedding) yang tidak ada di teori tanpa aliran.
  Uji (pipa 60 mm, gas 700 K): |R| dalam 3.5 % dari Levine & Schwinger sampai ka = 2, koreksi ujung dalam 8.4 % (paper:
  ≤ 8 % untuk model kausal ini).
- **B6 – Muffler dan resonator**:
  - ruang ekspansi yang sudah ada diuji terhadap TL = 10 log[1 + ¼(m − 1/m)² sin² kL]: selisih 0.07 dB (m = 6.5) —
    model muffler lama sudah benar untuk gelombang bidang;
  - **resonator Helmholtz** (pilihan Resonator: None / Inline chamber / Helmholtz): leher (½ luas pipa, 0.25 m) ke volume
    tertutup di samping mid pipe, disetel ke `resonator_hz` (0 = otomatis: frekuensi pembakaran di 2000 rpm, "drone"
    cruise). Uji: resonansi 149 Hz untuk target 150 Hz, TL dalam 0.96 dB dari teori lumped (0.5–2 f_r); di mesin
    berjalan (K20A, 2000 rpm, gas 25 %) orde pembakaran turun 27 dB (resonator inline lama −0.2 dB);
  - **tabung extended** pada muffler chambered (`muffler_ext_tubes`): tabung masuk L/2 dan keluar L/4 di dalam tiap
    ruang, ruang anulus di sekitarnya = resonator seperempat gelombang tertutup (Munjal). Uji: cabang samping tertutup
    sesuai TL = 10 log[1 + (S_b/2S)² tan² kl] (0.04 dB); lembah TL ruang di kL = π dan 2π naik dari 0 ke 42 / 37 dB;
  - UI Engine Setup › Exhaust, file mesin, skema knalpot ("HELM").
- **B7 – Alat pembanding** `tools/compare_wav.py a.wav b.wav t0 t1 rpm cyl`: level, pita 1/3 oktaf dan level per orde
  mesin dari dua render. K20A sebelum / sesudah Kelompok B: idle berubah ≤ 1.2 dB (sedikit turun di 300 Hz–1.3 kHz).
- **Temuan (belum diubah)**: volume gas model (port, plenum, kolektor, turbin) isotermal — p = mRT/V dengan T tetap —
  jadi kekakuan akustiknya RT, bukan γRT: resonansi Helmholtz plenum / port ±14 % (√γ) terlalu rendah. Resonator baru
  diukur untuk kekakuan yang sebenarnya dipakai node sehingga beresonansi tepat di frekuensi tuning.
- **Regresi**: semua lolos kecuali `idle_hold` untuk dua rotari paling ekstrem — 26B (tidak hidup) dan bridge port (mati
  setelah ±3 s). Keduanya sudah rapuh sebelumnya (bridge port: ±55 % pembakaran misfire acak saat idle, residu 0.42–0.59);
  perubahan gelombang balik dari ujung pipa B5 cukup untuk menjatuhkannya. Dibereskan dengan misfire dilusi
  deterministik (bagian berikut).
  `ecu_test`: cek auto-tune kini memakai λ rata-rata 2 s (sama seperti cek closed loop di atasnya) — satu sampel di idle
  yang naik-turun sempat memberi 1.054; rata-ratanya 1.020 (toleransi 4 %).

### Setelah Kelompok B – "Brap" rotari: misfire dilusi deterministik
- **Masalah**: bridge port idle dengan ±55 % misfire *acak* (residu 0.42–0.59). Misfire karena dilusi dulu peluang yang naik
  linear dari residu 0.35 ke 0.60 dan diundi per siklus — hasilnya batuk acak, bukan irama "brap".
- **Model sekarang** (`Engine.cpp`, blok busi): ambang dengan sebaran kecil — misfire bila residu + 0.03·N(0,1) > 0.475
  (titik tengah ramp lama, jadi toleransi dilusi rata-rata tidak berubah). Siklus saling terkait lewat residu: misfire
  meninggalkan campuran segar (siklus berikutnya terbakar kuat), pembakaran kuat meninggalkan residu panas (berikutnya
  misfire). Umpan balik deterministik dengan sedikit noise ini mekanisme variasi siklus di dekat batas dilusi (Daw, Finney
  dkk., ORNL) dan sama dengan "four-stroking" mesin 2-tak (SAE 830091).
- **Hasil**: `idle_hold` 0 mati mesin (26B dan bridge port kembali hidup); CoV idle mesin cam besar turun banyak (V10 46 →
  9 %, flat-6 51 → 10 %, V8 flatplane 58 → 17 %); I3 / I6 / flat-4 naik 5 → 12–16 % tanpa misfire sama sekali (urutan
  noise lain). Metrik irama `tools/lope_wav.py` hanya naik sedikit (konsentrasi modulasi bridge port 0.20 → 0.24, 26B 0.22
  → 0.28) — iramanya lebih teratur, tapi belum "brap" yang tegas. Target idle bridge port tetap 1450 rpm (1050 mati).
  Base map versi 30.
- **Regresi**: dua cek sempat gagal — `control_test` (knock control) dan `phase7_test` (batas torsi dengan throttle kabel).
  Sapuan seed RNG (salinan sementara) menunjukkan keduanya noise pengukuran, bukan perubahan fisika: perubahan ini
  memakai RNG mesin di tiap busi, jadi urutan acak lainnya bergeser.
  - knock: rata-rata 2 s tepat setelah hold menangkap kontrol knock yang masih konvergen (1.38–1.77 antar seed, batas
    1.69) → rata-rata 6 s: 1.35–1.47 untuk tujuh seed (tanpa kontrol 2.12);
  - batas torsi: torsi kopling sesaat setelah kopling mengunci di gigi 1 berayun 20–180 Nm (shuffle driveline), dan
    rata-rata 0.6 s pemotongan busi acak terlalu sedikit sampelnya (72–98 Nm antar seed) → torsi mesin rata-rata 1.5 s:
    rasio 0.51–0.68 untuk tujuh seed (batas 0.8).
  Regresi penuh lolos.

### Setelah Kelompok B – "Brap" tahap 2: letupan kantong misfire, pembakaran parsial (Daw)
- **Diagnosis** (bridge port idle, 8 s, per kejadian buang): 60 % misfire, datang berderet (±4 Hz). Saat port buang
  terbuka: menyala 2.6 bar / 1090 K, misfire 0.9 bar / 363 K. Tapi RMS suara misfire tetap ±60 % siklus menyala
  (aliran yang didorong rotor, bukan sisa dengung: tetap sama 7 kejadian setelah nyala terakhir); kompresor di Listener
  bukan penyebabnya (rasio puncak 2.17 vs 2.10 tanpa kompresor). Campuran dari deretan misfire terbakar **diam-diam** di
  port begitu siklus menyala lagi (cabang "nyala terus-menerus" afterfire) — hanya 22 letupan dalam 8 s.
- **Letupan kantong** (`Cylinder::pocketFuel/pocketAir`, blok afterfire): campuran yang keluar dari muatan misfire / cut
  dicatat sebagai kantong premix. Blowdown panas berikutnya ke port yang sama (rotari: tiga muka rotor berbagi port)
  menyalakannya sekaligus → letupan, memakai rumus letupan yang sudah ada (syarat bisa terbakar λ < 1.7). Slip
  scavenging tetap terbakar sebagai nyala terus-menerus. Ini penalaran fisika; paper khusus afterfire rotari tidak
  ditemukan. Bridge port: 22 → ±200 letupan per 8 s.
- **Efisiensi pembakaran Daw–Finney — dicoba, lalu dikeluarkan** (keputusan 2026-11-20: "pops only" setelah membandingkan
  WAV sebelum / letupan saja / letupan + Daw). Yang dicoba (SAE 962086, teks lengkap OSTI 390645, pers. 7–9): misfire dilusi biner diganti
  C = 1/(1 + 100^((d − 0.475)/w)) dengan d = dilusi + 0.03·N(0,1); C < 0.1 dihitung misfire, di atasnya pembakaran
  parsial (bahan bakar terbakar = C × muatan; sisanya tinggal di muatan dan ikut residu — pers. 8–9 paper, di model ini
  otomatis lewat neraca massa). Paper memakai rasio ekuivalen sebagai masukan; dilusi sebagai masukan adalah perluasan
  model ini. w = 0.02 dipilih (4 % dari d_m; tepi paper 1–12 % dari φm), bukan diukur.
- **Hasil, jujur**: per ruang bakar siklus lemah diikuti siklus kuat — autokorelasi lag-6 (muka yang sama, siklus
  berikut) −0.64, sesuai Daw dkk. (−0.65 s/d −0.7). Tapi modulasi pelan 2–6 Hz (irama "brap") **tidak menguat**: dengan
  bobot A, kedalaman pita 2–6 Hz bridge port 0.43 → 0.29, 26B 0.26 → 0.18 (seed bawaan); antar seed hasilnya tersebar
  0.23–0.40, lebih besar dari beda antar pilihan w (0 / 0.02 / 0.05). Deretan misfire panjang berkurang (misfire setelah
  misfire 78 vs ±110), rpm lebih jarang berayun, dan modulasi pindah ke pola per kejadian yang teratur (±8 Hz).
  Kesimpulan: "brap" pelan yang lama sebagian besar adalah ayunan rpm (hunting) akibat deretan misfire panjang.
  Keputusan akhir 2026-11-20: setelah mendengar ketiga WAV, suara sebelum tahap 2 (`bp_new`) yang paling disukai —
  letupan kantong dan pembakaran parsial **dua-duanya dikeluarkan**; kode kembali ke tahap 1 (render idle bridge port
  identik byte-per-byte dengan `bp_new.wav`). Base map versi 33.
  Bila nanti irama "brap" mau dipertegas lagi, tuasnya ada di deretan misfire panjang dan ayunan rpm (kontrol idle),
  bukan di bentuk kurva pembakaran.
- Alat ukur scratch: probe per kejadian (RMS per transisi, autokorelasi bagian terbakar), analisis pita envelope dengan
  bobot A. Base map versi 31 (letupan + Daw), 32 (Daw dikeluarkan), 33 (letupan juga dikeluarkan).

### Target "brap" dari rekaman asli (2-rotor RX-7, idle; rekaman dari user, 67 s)
Diukur dengan cara yang sama untuk rekaman dan render (envelope RMS 1 ms, loudness maksimum per kejadian):
| | rekaman | sim bridge port (`bp_new`) |
|---|---|---|
| laju kejadian | 56–57 Hz (≈1700 rpm) | 41 Hz (≈1240 rpm) |
| irama envelope | 4.5–4.7 Hz, 78–85 % energi modulasi di 2–6 Hz | 40–46 % di 2–6 Hz |
| keras / pelan (q90/q10) | 3.8–6.8× | 2.4× |
| autokorelasi lag 1 / lag 12 | +0.64…+0.74 / +0.79…+0.85 | +0.01 / +0.05 |
| bentuk satu siklus (12 kejadian) | 6 keras rata (0 dB), lalu memudar −4, −6, −7, −9, −9, −8 dB, lalu langsung keras lagi | datar (−2 s/d −5 dB) |
Artinya: siklus relaksasi 12 kejadian — semua muka kedua rotor menyala 3 putaran poros, lalu melemah dan misfire 3
putaran; per ruang bakar nyala / misfire bergantian, dan keenam ruang bakar sefase. Sefase berarti ada keadaan
*bersama* yang menumpuk saat menyala dan pulih saat misfire. Temuan di model (probe per kejadian): pipa memang
membawa komposisinya sendiri (`cm/cmf/cmb` per pipa, `Waveguide.cpp`; `burned_` / `inflowSource` tidak dipakai — dugaan
awal saya salah). Keadaan bersama itu ada: runner intake tiap rotor berisi 30–41 % gas terbakar hasil reversi lewat
overlap, naik saat deretan nyala dan turun saat deretan misfire, rpm ikut berayun 980–1310. Yang merusak pengelompokan
"6 nyala / 6 misfire" adalah kopling antar-muka lewat node port buang kecil (40 cm³ = gas kejadian terakhir): sesudah
nyala, muka berikutnya menarik gas hampir 100 % terbakar (0.87–0.94) dan misfire; sesudah misfire menarik campuran segar
(0.50–0.58) dan menyala — pola `X.X` per rotor, sedangkan di rekaman muka berurutan sefase.
Eksperimen (salinan scratch, belum dipasang): volume port buang ×3 dan sebaran misfire 0.01 memunculkan siklus pelan
10 kejadian (±4.2 Hz, pita 2–6 Hz sampai 0.80 seperti rekaman), tapi bistabil — tergantung seed jatuh ke siklus pelan
atau ke selang-seling cepat ±17 Hz. Idle tidak bisa naik ke ±1700 rpm (MAP idle sudah 88–91 kPa).

**Dibuat robust (2026-11-20).** Log 1500–2500 kejadian per run (rotor, muka, nyala, dilusi, komposisi port / runner /
primary, rpm, MAP) + regresi dilusi tiap kejadian terhadap nyala 1–12 kejadian sebelumnya (R² 0.90–0.97):
- per rotor, nyala menaikkan dilusi muka ke-2/3/4 berikutnya (+0.07 / +0.09 / +0.04) plus keadaan runner bersama;
  urutan nyala/misfire per rotor ternyata **sudah stabil** (siklus 10 kejadian di semua seed, autokorelasi 0.83–0.94).
  Yang berubah antar seed adalah **fase antar rotor**: kedua rotor berlawanan fase (lag 1 −0.4…−0.6), sehingga nyala
  tersebar rata (`X..X.X..X.`) dan envelope bergetar ±17 Hz — bukan brap. Di rekaman kedua rotor sefase (lag 1 +0.68).
- yang tidak membuat sefase: batas dilusi 0.49–0.52 (porsi nyala terkunci 40 %), flywheel, tipe header, panjang
  primary 350–1600 mm, volume port intake / buang, plenum 1–9 L, ITB (mati).
- yang membuat sefase: **intake pendek bersama** — plenum 0.3–0.5 L dengan runner 50–100 mm. Gas yang di-revert satu
  rotor saat idle sampai ke rotor lain di langkah hisap berikutnya, jadi kedua rotor berbagi dilusi yang menumpuk
  pelan dan menyala / misfire bersama. Semua seed: lag 1 +0.35…+0.65, siklus 11–12 kejadian, nyala 45–47 %.
- **Dipasang**: preset bridge port (23) `plenum_L` 3.0 → 0.3, `runnerLen_mm` → 50 (satu throttle, ruang kecil bersama).
  Fisika tidak diubah (ambang dilusi 0.475 dan sebaran 0.03 tetap — dengan geometri ini 0.03 pun robust).
  Hasil (render project, bandingkan dengan rekaman; keduanya high-pass 80 Hz karena rekaman tidak punya frekuensi
  rendah):
  | | rekaman | sebelum (`bp_new`) | sekarang |
  |---|---|---|---|
  | pita 2–6 Hz | 0.85 | 0.58 | 0.83 |
  | keras / pelan | 5.1× | 4.8× | 3.9× |
  | lag 1 / siklus terkuat | +0.67 / 12 (+0.86) | +0.12 / 10 (+0.27) | +0.62 / 11 (+0.67) |
  | bentuk siklus | 6 keras, −4…−9 dB | datar | 5 keras, −2…−6 dB |
  | irama | 4.7 Hz | 3.7 Hz | 3.7–4.0 Hz |
- Sisa selisih: idle ±1250–1300 rpm (rekaman ±1700), jadi irama sedikit lebih pelan; katup idle sudah 100 % dan target
  1450 tidak tercapai. Dicoba "throttle stop" EFI (parameter baru, prototipe di scratch): 4 % → ±1600 rpm, irama
  4.7–4.8 Hz, tapi kontras turun ke 2.9× (misfire dengan muatan lebih besar lebih berisik). Belum dipasang.
- **Keputusan 2026-11-20**: setelah mendengar `brap_final` / `bp_new` / opsi idle tinggi — versi intake pendek
  bersama dipertahankan; throttle stop tidak dipasang.
(Spektrum rekaman puncak di 100–125 Hz dan turun tajam di atas 400 Hz, tapi rantai rekam ponsel / kamera memotong
frekuensi rendah — belum dipakai sebagai target.)

### Paket 4 – Diesel, tahap 4a: bahan bakar, injeksi langsung, tunda penyalaan, pembakaran, ECU ✅
Konstanta dicek ke sumber yang dibuka (teks lengkap / tabel), bukan dari ingatan:
- **Bahan bakar** (`Fuel.h/.cpp`): solar EN 590 (cetane 51) dan solar cetane 40 (minimum ASTM D975-24, kelas 1-D/2-D).
  LHV 42.79 MJ/kg dan 0.837 kg/L (tabel GREET 1.8d.1, U.S. conventional diesel); AFR 14.5 (MIT 2.61 kuliah 15;
  Colorado State C12.5H22.2 AFR 14.5 — komposisi itu dipakai untuk produk pembakaran); kalor penguapan 250 kJ/kg
  (rentang IEA-AMF 225–280); densitas EN 590 0.820–0.845. Solar tidak dicampur dengan bensin / alkohol.
- **Tunda penyalaan**: Hardenberg & Hase (SAE 790493) seperti Heywood pers. 10.37 (dicek di slide MIT 2.61 kuliah 16):
  τ (°CA) = (0.36 + 0.22 Sp) exp[E_A (1/(R T) − 1/17190) (21.2/(p − 12.4))^0.63], E_A = 618840/(CN + 25).
  Diintegralkan dt/τ atas keadaan muatan dari awal injeksi (seperti integral knock A3); di bawah 12.4 bar tidak
  menyala. Uji: 3.721° untuk 10 m/s, 900 K, 60 bar, CN 50 (hitungan tangan 3.72).
- **Pembakaran** (`Engine::dieselStep`): bentuk Watson tipe WAVE (Clean Energy 8(5):73, 2024, pers. 1–7, dicek oleh
  agen riset): premixed 1−[1−(0.75t)²]^5000, difusi 1−[1−(cd3 t)^1.75]^5000, ekor 1−[1−(ct3 t)^2.5]^5000,
  t = Δθ/125°, cd3 = 0.055/(1+0.5φ), ct3 = 3.7cd3/(1+1.12φ), porsi ekor 0.6φ² (φ ≤ 0.85). Faktor (rpm/BRPM)^0.3 tidak
  dipakai (BRPM tidak terverifikasi). Porsi premixed **bukan** korelasi Watson (SAE 800029 tidak bisa dibuka): bahan
  bakar yang sudah disuntikkan selama tunda (gambaran Heywood). Pembakaran tidak boleh mendahului injeksi. Muatan yang
  belum menyala saat katup buang terbuka keluar tidak terbakar (misfire).
- **Injeksi langsung**: kuantitas ECU (mg/langkah) dari awal injeksi (SOI) dengan laju injektor (mg/ms); penguapan
  mengambil kalor laten dari muatan. Tanpa throttle (intake selalu terbuka).
- **ECU diesel**: peta permintaan bahan bakar (rpm × pedal), governor idle (PI), governor kecepatan maksimum (bahan
  bakar → 0 di pita sebelum batas putaran), **pembatas asap** λ 1.38 (MIT 2.61 kuliah 16: "smoke-limit A/F ~ 20"),
  bahan bakar start selama starter jalan, peta SOI (rpm × bahan bakar; dibuat dari timing statis + speed advance
  seperti pompa mekanis). Mode beban MAF (diesel mengukur udaranya). Batas putaran = potong bahan bakar.
- **Starter**: torsi starter diskalakan dengan rasio kompresi (tekanan kompresi ~CR^1.3): starter diesel jauh lebih
  kuat — tanpa itu mesin 19.5:1 tidak bisa diputar.
- **Preset 24 "I4 1.9 turbo diesel (TDI-style)"**: 79.5 × 95.5 mm, CR 19.5, turbo wastegate 0.8 bar, 45 mg/langkah,
  SOI 2° + 5° speed advance. Timing / boost / bahan bakar adalah pilihan kalibrasi (bukan konstanta bersumber), diatur
  agar tekanan puncak ±105–150 bar: ±230 Nm di 2000 rpm, ±210 Nm di 4000 rpm, idle ±900 rpm, λ asap 1.31–1.46.
- **UI**: sistem bahan bakar "Diesel (direct injection)", slider laju injeksi / bahan bakar penuh / timing / speed
  advance, rasio kompresi sampai 25:1 untuk diesel; tab Engine Control › Diesel (pembatas asap, governor, peta
  permintaan dan SOI).
- **Tes** `diesel_test`: korelasi vs hitungan tangan, start hangat, idle dipegang governor, MAP idle ≈ ambien (tanpa
  throttle), kunci OFF = mati, torsi mengikuti kuantitas bahan bakar, pembatas asap aktif, cetane 40 menyala lebih
  lambat di idle (efek cetane di HH mengecil pada muatan panas: di beban penuh hanya beberapa persen).
- **Catatan / batas**:
  - pembatas asap mendarat di λ ±1.30–1.34 pada sebagian titik (target 1.38): estimasi udara ECU sedikit optimis;
  - HH tetap memprediksi penyalaan pada CR rendah (mis. 9.5:1 dengan ±20 bar di TDC) — batas korelasinya;
  - bensin / alkohol di mesin diesel di luar cakupan model (cetane 0 di luar rentang korelasi) — hanya diberi
    peringatan di UI;
  - **suara**: idle diesel masih terlalu "bersih" (orde pembakaran dominan, di atas 300 Hz 50–70 dB lebih rendah,
    tanpa klotok). Getaran blok ada, tapi dari belakang mobil dicampur ×0.05 lewat lowpass, dan kenaikan tekanan
    premixed di idle (±2.8°) hampir tidak berisi energi di atas 2 kHz. Dikerjakan di tahap suara (4c) bersama sumber
    combustion noise (ringing intensity Eng; kurva atenuasi struktur).
- Sisa Paket 4: **4b** turbo VGT + EGR (model Wahlström & Eriksson, persamaan sudah dicek di LiTH-ISY-R-2882),
  **4c** busi pijar / start dingin dan suara klotok diesel.

### Paket 4 – Diesel, tahap 4c: suara klotok dan busi pijar ✅
- **Diagnosis**: laju kenaikan tekanan puncak diesel 7.5 bar/° di idle, 14–18 bar/° beban penuh (K20A 0.4 / 1–2.6);
  eksitasinya ada, tapi resonator blok bereaksi lemah ke ramp ±0.5 ms dan ringing ruang bakar tidak ada di model 0-D.
  `Cylinder::dpMaxCycle` baru; puncak tekanan / laju kini diambil di jendela yang berpusat di TDC pembakaran (diesel
  bisa memuncak sebelum TDC).
- **Ringing** (`CombustionNoise.h`): amplitudo puncak-ke-puncak = β (dP/dt)maks, β = 0.05 ms (Eng SAE 2002-01-2859,
  seperti dipakai Dernotte, Dec & Ji, OSTI 1123537 pers. 2 — dibaca dari halaman yang dirender; ditetapkan untuk HCCI,
  di sini dipakai untuk pembakaran premixed diesel). Frekuensi mode tangensial pertama f = 1.841 c/(πB) (Draper; via
  US 10443535; contoh paten 4.7 kHz, model 4.78 kHz dengan γ 1.3). Dieksitasi saat laju kenaikan tekanan tertinggi
  sejak awal pembakaran turun ke separuhnya; peluruhan 1 ms **dipilih** (tidak bersumber). Hanya untuk suara.
- **Atenuasi struktur**: kurva AVL generik (OSTI 1123537 Gbr. 2, dibaca dari plot ±2 dB: −150 dB 200 Hz … −90 dB 2 kHz
  … −132 dB 10 kHz), difit 3× high-pass 600 Hz + 3× low-pass 4800 Hz (Q 0.85) + −93.25 dB: 1.1 dB rms (uji: selisih
  terbesar 2.3 dB). Tekanan semua silinder (+ ringing) → filter → tekanan bunyi (Pa) → kanal mekanis. **Hanya diesel**:
  mesin bensin tetap memakai jalur resonator blok lama (suaranya tidak berubah).
- **Hasil** (idle preset 24): di ruang mesin diesel 30–44 dB di atas K20A pada 500 Hz–1.3 kHz dan +15 dB di ±5 kHz
  (ringing), crest factor 6.4 (impulsif); dari belakang mobil +17…+27 dB (500–1260 Hz) dan +23 dB di 5 kHz dibanding
  4a, tapi level total tetap didominasi orde pembakaran knalpot (campuran mekanis dari belakang ×0.05 lewat lowpass
  2.5 kHz — tidak diubah).
- **Busi pijar**: tipe None / Metal / Ceramic (`glow_plugs`). Ujung: orde satu ke 1150 °C (metal) / 1300 °C
  (keramik) dengan konstanta waktu dari brosur Bosch (850 °C < 5 s, 1000 °C < 2 s). ECU: pre-heat sejak kunci ON
  menurut suhu pendingin (BorgWarner/BERU: 0 °C 2 s, −5 °C ±5 s, −10 °C ±7 s; lebih dingin tetap 7 s — tidak di sumber;
  2 s sampai 20 °C, 0 s mesin hangat), lampu glow menyala selama pre-heat (lampu "Glow" di bar atas menggantikan
  "Knock" untuk diesel), memanas selama cranking, post-heat sampai pendingin 70 °C atau maks 180 s (BERU).
- **Start dingin**: korelasi HH hampir tidak peka suhu (E_A/R ±980 K — tunda 1.5° bahkan pada 600 K), dan model tidak
  punya blow-by ring (paten Bosch US 7900599 menyebut blow-by + rugi panas di kecepatan starter sebagai penyebab
  kompresi dingin rendah): suhu akhir kompresi saat cranking −20 °C masih 807 K. Karena itu batas penyalaan tanpa
  bantuan **dikalibrasi ke perilaku yang bersumber**, bukan diukur: integral tunda hanya berjalan bila muatan ≥ 815 K
  atau ujung busi pijar ≥ 850 °C (Bosch). 815 K dipilih agar preset start tanpa busi sampai −7.5 °C dan gagal di
  −10 °C (Bosch: DI start tanpa busi di atas −5 °C — brosur; di atas −10 °C — paten).
- **Torsi starter** kini ikut rasio kompresi (sudah di 4a); flag diesel juga di-set di konstruktor Engine.
- **Tes** (`diesel_test`): filter vs kurva AVL (≤3 dB), frekuensi resonansi vs contoh paten, amplitudo ringing di
  idle vs relasi Eng (0.90 vs 1.01 bar), +10 °C tanpa busi start, −15 °C tanpa busi tidak start, −15 °C dengan busi
  start setelah lampu padam, pre-heat −5 °C ±5 s. (Perbaikan tes: bagian beban kini memakai salinan parameter — hold
  dyno sebelumnya terbawa ke bagian cetane / ringing.)
- **Batas**: β dari HCCI; peluruhan ringing dipilih; batas start dingin dikalibrasi; post-heat belum memendekkan tunda
  (BERU: post-heat mengurangi asap putih dan ketukan start dingin — di model hanya menjamin penyalaan).

### Paket 4 – Diesel, tahap 4b: turbo VGT dan EGR ✅
Bentuk persamaan dari Wahlström & Eriksson (LiTH-ISY-R-2882, laporan teknis yang diperluas di Proc. IMechE D 2011;
persamaan dicek oleh agen riset); konstanta hasil fit mereka milik mesin mereka (Scania) — tidak dipakai.
- **VGT** (`vgt`, `vgtMinArea`; `Boost.cpp`): tanpa wastegate; luas aliran turbin = luas terbuka (dari A/R) × f_vgt,
  f_vgt = c_f2 + c_f1 √(1 − ((u − c_vgt2)/c_vgt1)²) (busur elips, pers. 53–55) dipusatkan di ujung terbuka
  (c_vgt1 = c_vgt2 = 1), dari `vgtMinArea` (tertutup) sampai 1. Aktuator orde satu 0.15 s (dipilih). Efisiensi turbin
  tetap model yang ada (bukan BSR pers. 48 — belum).
- **ECU VGT**: PID boost (gain kalibrasi wastegate) dari titik setengah tertutup, integral tanpa wind-up; duty =
  menutup vane; batas duty 1.0 (vane boleh menutup penuh). VGT selalu dikontrol ECU. **Diesel: target boost dibaca
  di atas pedal** (tanpa throttle), naik dengan beban, penuh dari ±1800 rpm (titik awal, bukan bersumber).
- **EGR** (`egr_valve_dia_mm`; `Engine.cpp`): katup dari manifold buang (sebelum turbin) ke plenum. Aliran orifis
  kompresibel model yang sama dengan port lain; satu arah (W&E pers. 31–34 menjepit rasio tekanan di 1 → tanpa aliran
  balik); gas membawa fraksi terbakarnya (mengencerkan muatan, menggantikan udara segar yang tidak terlihat MAF).
  Tanpa pendingin: plenum menuju campuran berbobot aliran antara muatan segar dan gas pada suhu buang. Aktuator 0.1 s.
  ECU: peta EGR (% atas rpm × bahan bakar) — terbuka di idle / beban ringan, tertutup ke beban penuh dan putaran
  tinggi (titik awal, bukan bersumber); hanya mesin hangat (≥60 °C), tidak di limp mode.
- **Preset 24**: VGT (A/R terbuka 0.8, tertutup 12 %), katup EGR 25 mm, target boost maks 0.8 bar.
  Hasil (dyno, pedal penuh): boost 0.31 / 0.67 / 0.80 / 0.79 / 0.83 bar di 1000 / 1500 / 2000 / 3000 / 4000 rpm
  (semua di target), torsi 156 / 217 / 234 / 230 / 220 Nm — kurva datar khas diesel VGT (versi wastegate 4a: 120 /
  164 / 233 / 220 / 212); tekanan puncak ≤150 bar. Pedal 30 %: EGR 28–39 % muatan di 1500 rpm, ±10 % di 2500 rpm,
  λ turun (3.00 → 1.83), suhu intake naik (tanpa pendingin, ±144 °C); boost sedikit di bawah target karena EGR
  mengambil energi buang dari turbin (kopling VGT–EGR).
- **Perbaikan sampingan**: aliran EGR untuk telemetri dirata-rata (0.1 s) — aliran per langkah nol di antara pulsa.
- **UI**: Boost hardware › "Variable geometry (VGT)", luas vane tertutup, persentase bukaan vane; Intake / fuel ›
  katup EGR (mm) + aliran / persentase; tab Diesel › peta EGR dan batas suhu pendingin.
- **Tes** (`diesel_test`): VGT memegang target di 1500 rpm (0.63 vs 0.63) dan 3500 rpm (0.80 vs 0.80); turbin yang
  sama dengan vane terbuka hanya 0.04 bar di 1500; EGR beban sebagian > 10 % muatan, udara segar dan λ turun, intake
  lebih panas; beban penuh katup tertutup.
- **Batas**: konstanta f_vgt dan peta EGR / target boost adalah kalibrasi; efisiensi turbin tidak bergantung posisi
  vane; tanpa pendingin EGR (suhu intake tinggi); NOx / jelaga tidak dimodelkan (EGR di sini hanya mengencerkan dan
  memanaskan).

### Paket 4 lanjutan – tunda Assanis dan injeksi pilot ✅
- **Tunda penyalaan**: korelasi Assanis et al. (J. Eng. Gas Turbines Power 125, 2003) τ = 2.4 φ^−0.2 p^−1.02
  exp(2100/T) ms menggantikan HH di mesin (HH tetap ada sebagai fungsi dan di tes). Assanis peka suhu dan tekanan
  muatan (HH hampir tidak peka suhu — lihat 4c); efek cetane tidak ada di Assanis, jadi faktor cetane HH (E_A =
  618840/(CN+25)) dipakai **relatif terhadap CN 51** di atas 12.9 bar. φ = bahan bakar siklus itu / udara.
- **Injeksi pilot**: Busch et al. (Sandia, SAND2015-2001 / SAE 2015-01-0796): pilot 1.5 mg di 1500 rpm, IMEPg 9 bar,
  bising pembakaran turun ±6 dB untuk dwell > ±200 µs. ECU: `pilot_mg` 1.5, dwell 300 µs dari 1500 rpm, **1000 µs di
  idle** (dipilih: tunda pilot sendiri ±0.5 ms di idle — dengan 300 µs pilot belum menyala saat main mulai), sampai
  3000 rpm dengan histeresis 200 rpm. Kuantitas main = permintaan − pilot.
- **Mesin**: pilot dan main punya jam pembakaran sendiri. Pilot yang sudah menyala saat main mulai: main mendapat
  tunda sendiri (integral yang sama, dari keadaan muatan yang sudah dipanaskan pilot), **dibagi `kPilotMainDelayDiv` =
  2.2** — kalibrasi: efek suhu saja hanya memberi −2.8 dB (dan +2…3 dB di beban lebih tinggi); dengan 2.2 hasilnya
  ±6 dB seperti Busch. Bahan bakar main yang disuntikkan selama tundanya → premixed main; sisanya difusi + ekor dari
  saat main menyala. Pilot yang belum menyala saat main mulai: satu pembakaran biasa (premixed = semua yang sudah
  disuntikkan).
- **Perbaikan**: (1) pilot menyala / mati bolak-balik di batas rpm (3000) — siklus yang pilotnya dinyalakan ECU
  setelah sudut pilot lewat tidak pernah mulai injeksi: torsi WOT 3000 jatuh ke 162 Nm. Kini histeresis 200 rpm, dan
  siklus yang belum mulai injeksi mulai di sudut main tanpa pilot. (2) **Pangsa EGR** (telemetri dan campuran suhu
  plenum) memakai aliran EGR rata-rata 0.1 s dibagi aliran udara **sesaat** — di antara pulsa intake udara berhenti,
  pangsa terbaca 100 %: tes melaporkan 63 % dan plenum terlalu panas. Kini udara dirata-rata dengan cara yang sama:
  37 % di 1500 rpm pedal 30 %, intake ±135 °C (sebelumnya ±155 °C).
- **Hasil** (preset 24): bising pembakaran (level teratenuasi struktur) 1500 rpm pedal 50 % 102.8 dB dengan pilot vs
  108.4 dB tanpa (−5.5 dB), idle −6.1 dB. Pedal penuh 149 / 210 / 233 / 230 / 219 Nm di 1000 / 1500 / 2000 / 3000 /
  4000 rpm (4b: 156 / 217 / 234 / 230 / 220), tekanan puncak 100–150 bar.
- **Tes** (`diesel_test`): Assanis vs hitungan tangan, efek cetane, pilot −6 dB di 1500 rpm beban menengah (±1.5 dB)
  dan lebih pelan di idle. Bising diukur dari RMS laju penuh (`combNoiseRms`) — sampling 1 ms ter-alias dengan ledakan
  pembakaran.
- **Batas**: pembagi tunda main 2.2 dan dwell idle adalah kalibrasi; satu pilot (tanpa post-injection); laju injeksi
  konstan (tanpa bentuk laju / tekanan rail).

### Paket 4 lanjutan 2 – item diesel D1–D11 ✅ (2026-11-21)
Sumber dibaca agen riset (teks, bukan ingatan); yang tidak terverifikasi disebut "dipilih".
- **D6 pembatas asap** — penyebabnya bukan MAF yang salah, tetapi cara membaginya: ECU membagi aliran MAF sesaat dengan
  rpm sesaat, dan di putaran rendah beban penuh kecepatan engkol berayun ±5 % dalam satu siklus — bahan bakar diputuskan
  di dekat titik terendahnya, udara terbaca ±8 % terlalu tinggi. Kini udara per langkah = aliran MAF diintegralkan per
  segmen engkol (satu interval penyalaan sudut engkol), seperti ECU sungguhan. Hasil λ 1.388–1.397 (target 1.38),
  sebelumnya 1.29–1.34. Sensor MAF kini dua arah (hot-film modern membaca aliran balik; rentang −100…800 g/s).
- **D7** — sudah ditangani batas suhu dingin 815 K dari 4c; dikunci dengan tes (CR 12 tidak hidup, CR 16 hidup).
  Konteks: Broatch dkk. (Energy 35, 2010) mengukur ambang suhu silinder ±415 °C (±688 K) untuk start dingin — model ini
  tanpa blow-by sehingga kompresinya lebih panas; 815 K tetap kalibrasi.
- **D2 common rail** (`Injector.h`, `dieselInjSystem`, `railMaxBar`, `nozzleHoles`, `nozzleHoleDia_mm`): laju injeksi
  ṁ = Cd A √(2ρΔp) (Payri dkk., IJER 17(10) 2016, pers. 4–5), Cd 0.86 (ECN Spray A, Sandia); jarum naik selama
  dienergisasi dan turun dengan laju yang sama, angkat penuh setelah 0.15 ms (**dipilih** — tidak ada angka bersumber);
  pulsa kecil balistik (tidak sampai angkat penuh). ECU menghitung waktu energisasi dari kuantitas, tekanan rail
  terukur (sensor baru "Rail pressure") dan tekanan ruang bakar asumsi 60 bar (dipilih); mesin mengalirkan sesuai tekanan
  sebenarnya. Tekanan rail mengikuti peta ECU (rpm × bahan bakar; ±300 bar idle → maksimum di beban penuh — **dipilih**,
  peta tidak ditemukan; EA189 230–1800 bar menurut SSP 826803), orde satu 0.05 s (dipilih), pompa hanya membangun
  tekanan sambil berputar. Daya pompa = daya hidrolik (bahan bakar × 1.3 untuk bocor/spill, dipilih) / efisiensi 0.6
  (dipilih) — ±3 kW beban penuh (kfz-tech: pompa tiga piston ±1600 bar "sampai 5 kW").
- **D1 multi-pulsa** (common rail): pilot kedua (1 mg, dwell 400 µs — dipilih) dan post-injection close-coupled
  (2 mg, 200 µs setelah main, sampai 3000 rpm; O'Connor & Musculus, Sandia ICEF2013-19037: post sampai ±20 % bahan bakar,
  dalam beberapa derajat setelah main, terbakar penuh, jelaga turun 16–55 %). Mesin: tiap pulsa punya awal dan
  kuantitas; pulsa yang mulai sebelum ada bahan bakar menyala berbagi satu tunda (grup), pulsa yang masuk ke ruang yang
  sedang terbakar mendapat tunda sendiri yang lebih pendek. Refaktor ini mempertahankan hasil lama persis (pilot −5.5 /
  −6.1 dB). **Batas**: post terbakar penuh, tetapi efeknya ke jelaga hampir nol (model 0-D tidak menyelesaikan
  pencampuran yang mengoksidasi jelaga).
- **D3 emisi** (readout, termodinamika tidak berubah): NO — laju awal Zeldovich Heywood 6·10¹⁶/T^½ exp(−69090/T)
  [O₂]^½[N₂] (dicek via US 9243576 + konsistensi dengan tetapan laju NPTEL) dalam gas terbakar siklus itu sebagai satu
  zona: λ lokal 1.1 (dipilih), suhu nyala adiabatik di atas muatan tak terbakar (isentropik dari IVC), cp efektif 1600
  (dipilih, menggantikan disosiasi). Jelaga — Hiroyasu seperti Tao dkk. (JSME 48(4) 2005, pers. 2–3), E_f 80 kJ/mol,
  E_o 120 kJ/mol, keduanya pada suhu rata-rata silinder (praktik 0-D); A_f 150, A_o 1e4 **dikalibrasi** agar FSN ±2.8 di
  batas asap beban penuh (jangkar dipilih). FSN dari relasi AVL (Lauer, MAN/ICCT 2017: mg/m³ = 1/0.405 · 4.95 FSN e^0.38FSN).
  Hasil EA189 2000 rpm: NOx tanpa EGR ±885 ppm; FSN 1.4 / 1.95 / 2.8 di pedal 30 / 60 / 100 %. **Batas**: EGR memotong NOx
  jauh lebih kuat dari mesin nyata (suhu satu zona); korelasi Plee dkk. tidak bisa diverifikasi.
- **D4 pendingin EGR** (`egrCooler`, `egrCoolerEff` 0.85): T_out = T_in − ε(T_in − T_coolant) (definisi US 8725386
  pers. 2; cooler bersih 0.87–0.97 — US 7281529, fouling −20–30 % — SAE 2008-01-2475). **Temuan**: node port intake
  isotermal dan tetap di ambien + 15 K — suhu plenum (EGR, boost, intercooler) tidak pernah sampai ke silinder. Untuk
  diesel port kini mengikuti suhu plenum (+15 K, τ 0.05 s); **mesin bensin belum** (base map dan kalibrasinya dibuat dengan
  perilaku lama — perlu dikerjakan terpisah). Akibatnya EGR panas kini benar-benar mengurangi udara: ECU memakai batas
  bawah λ untuk EGR (`egr_min_lambda` 1.6, dipilih) seperti kontrol EGR berbasis massa udara. Peta EGR dibaca dari
  permintaan pengemudi (dibaca setelah pembatas asap ia membuat lingkaran yang mencekik mesin).
- **D5** — W&E pers. 48 **tidak** punya suku posisi vane (dikoreksi): η = η_max − c_m(BSR − BSR_opt)², BSR = R_t ω_t /
  √(2 c_p T (1 − Π^(1−1/γ))). Untuk turbin VGT generik: η_max 0.68 (konstanta lama), BSR_opt 0.58 (dalam rentang gbr. 9
  W&E), c_m 2.5 dan radius dari kecepatan ujung 500 m/s (dipilih). Turbin wastegate bensin tetap 0.68.
- **D8** — busi pijar sebagai jalur penyalaan paralel: tunda pada suhu ujung (dibatasi 1200 K), tidak pernah di bawah
  1.5 ms (Pastor dkk., CMT-UPV); BERU: post-heat mengurangi opasitas asap sampai 40 %. Efek di model kecil
  (tunda −5 °C: 5.05° → 4.82°).
- **D9** — pembagi tunda main 2.2 kini didukung pengukuran Sandia (SAND2013-3498P: tunda post 3.4–5.5° vs main
  9.1–9.6°, rasio ±2.1); batas dingin 815 K, peluruhan ringing, dwell idle, f_vgt, peta EGR / boost tetap kalibrasi.
- **D11 preset** (spesifikasi dari sumber; panjang rod, nosel, kuantitas bahan bakar, timing, boost dipilih):
  26 EA189 2.0 CR (81 × 95.5, 16.5:1, DOHC 4V belt, 1800 bar, VTG, EGR berpendingin) — 312 Nm @ 2250 (rating 320 Nm);
  27 Cummins 6BT 5.9 pompa P7100 (102 × 120, 17:1, OHV, wastegate) — 613 Nm @ 1750 (597 Nm @ 1600);
  28 Duramax L5P 6.6 V8 (103 × 99, 16:1, OHV 4V, 2000 bar, VGT) — 1148 Nm, ±460 hp @ 2900 (1234 Nm / 445 hp);
  29 Hatz 1B40 1 silinder berpendingin udara (88 × 76, 20.5:1) — 19–22 Nm (±19–22 Nm dari datasheet). Timing statis
  pompa-pipa-nosel bukan awal injeksi di nosel (tunda saluran): Hatz memakai SOI dinamis 6° + 6° (dipilih).
- **Tes** `diesel_test` (bagian D1–D11) dan probe `diesel_probe`, `diesel_emis_probe`, `diesel_start_probe`.

### Paket 5 – Mesin 2-tak (tahap 5a + 5b + pengisian): port, karter, reed, scavenging, expansion chamber ✅
Rujukan dicek (teks dibaca kecuali disebut lain); yang tidak terverifikasi disebut "dipilih". Rujukan utama pengisian:
Blair, *Design and Simulation of Two-Stroke Engines* (SAE R-161, 1996) — dibaca dari salinan pindaian (teks OCR +
gambar halaman; angka dari grafik ±3–5 %).
- **Tipe mesin** `EngineType::TwoStroke`: siklus 360°, satu langkah kerja per putaran (`revsPerFiring` = 1 seperti
  rotari: ECU, injeksi sekuensial, koil, frekuensi pengapian, fase silinder 360/N). Tanpa katup / noken (tanpa float,
  tanpa sync cam).
- **Port** (`CylGeom::portArea`): luas = lebar × tinggi yang sudah dibuka mahkota piston (kinematika engkol), simetris
  terhadap BDC, penuh di BDC. Parameter: buang terbuka (°ATDC), transfer terbuka, lebar buang / transfer (× bore).
  **Cd port buang terukur** (Blair App. A2.3, Gbr. A2.4–A2.7, port buang mesin GP 125 cc, Cd "aktual" untuk simulasi):
  fungsi rasio luas port / pipa k dan rasio tekanan — keluar 0.82–0.96 (k 0.13) … 0.59–0.64 (k 0.82), balik 0.64–0.81.
  Cd transfer 0.75 (koefisien inflow terukur yang sama pada k ±0.44, dipinjam — saluran transfer tidak dimodelkan).
- **Karter** (`Engine::crankcaseStep`): volume di bawah piston, terbesar di TDC; volume minimum dari rasio kompresi
  primer (Vmin + Vd) / Vmin. Energi eksplisit (U = m cv T): kerja kompresi, entalpi masuk / keluar, kalor ke dinding
  (h 100 W/m²K, dipilih). Tekanan karter bekerja di bawah piston (kerja pompa karter ada di torsi).
- **Reed valve**: pegas-massa-redaman (Dave dkk., SAE 2004-01-1455: memadai terhadap CFD — abstrak), mode pertama
  150 Hz (Collins, MPhil Oxford Brookes 1994, mesin uji 125 cc: 120–183 Hz; petal glass-fibre mesin GP 125 Blair: 160 Hz,
  dihitung dari E 21.5 GPa, ρ 1850 — cocok), gaya ∝ Δp × (15 − angkat mm)/15 (Collins: 1/3 pada 10 mm), stopper 10 mm
  (dipilih), satu arah. Kekakuan statis (12 kPa untuk angkat penuh) dan redaman 0.3 **dikalibrasi**: angkat puncak
  6.9 mm di 5500 rpm gas penuh versi 125 cc (Collins: 6.3–8.2 mm di 5000 rpm). Uji: kekakuan petal Blair (±5 kPa),
  luas 2× atau redaman ½ hampir tidak mengubah delivery ratio — reed bukan pembatas.
- **Scavenging: model Blair** (`sim/Scavenge.h`, sec. 3.3), menggantikan Benson–Brandham (BB tidak bisa meniru silinder
  loop yang bagus: kemiringan ln(1−SE) vs SR terukur −1…−2, BB hanya 0…−1 — Blair Gbr. 3.14 / SAE 881265). Kurva
  SE–SR terukur 10 silinder nyata dari rig scavenging QUB (Gbr. 3.16: ln(1−SEv) = K0 + K1 SRv + K2 SRv²); kemurnian gas
  di port buang = kemiringan kurva (pers. 3.3.12); suhu udara / gas buang di silinder dari Ctemp = 0.65 Kse Kcp
  (pers. 3.3.13–3.3.15, fit Blair); SE massa → volume (3.3.16), suhu keluar (3.3.18). Parameter `ts_scavenge` = silinder
  (preset: YAM14, loop 5 port yang bagus). Telemetri per siklus: delivery ratio dan trapping efficiency **atas udara**
  (definisi Blair / MIT), scavenging efficiency, charging efficiency (udara segar terperangkap / Vd pada densitas
  ambien).
- **Expansion chamber — desain empiris Blair** (`tunedPipeGeometry`, sec. 6.2.5): panjang tala port → tail pipe
  LT = 83.3 a0 θep / rpm (a0 pada 500 °C enduro … 600 °C GP), L1…L7 = 0.1 / 0.275 / 0.183 / 0.092 / 0.11 / 0.24 / 0.24 LT,
  d1 = k1 d0 (1.125 → 1.05), d4 = k2 d0 (2.125 → 3.25), tail pipe 0.7 / 0.65 / 0.6 d0, diffuser horn kh 1.5 (d2, d3 dari
  rumus horn — diperiksa: contoh buku 56 / 89 mm, hasil 56.4 / 88.7). `ts_pipe_class` 0 enduro … 0.5 motocross … 1
  road race: konstanta di antara ujung-ujung Blair diinterpolasi (dipilih). Tab Ports menampilkan semua dimensi.
- **Dinamika gas 1D di pipa tala** (`sim/Duct.h`): gelombang di expansion chamber berukuran ±tekanan ambien (Blair Gbr.
  5.34: pulsa ±2 atm, hisapan menarik silinder ke 0.7 atm, plugging menaikkan 1 → 2+ atm) — akustik kecil-sinyal
  (waveguide) hanya memberi ±⅓ hisapan / plugging (linear: pulsa 0.4 ms memantul dari horn 0.46 m dengan ±−0.22 —
  persis yang terukur di model lama; kecepatan gelombang tergantung amplitudo tidak menolong). Kini: persamaan Euler
  kuasi-1D (luas berubah), volume hingga ±20 mm, MUSCL-Hancock + HLLC (Toro), dua skalar (bahan bakar, gas terbakar)
  ikut aliran — muatan segar yang lolos ke pipa didorong kembali oleh plugging. Dinding: gesek Cf 0.005 dan kalor
  analogi Reynolds (dipilih); suhu dinding mengikuti gas (dipilih agar ±350 °C asumsi Blair). Ujung port: orifice + karakteristik
  dari pipa (diselesaikan implisit tiap langkah); ujung belakang: karakteristik keluar ↔ waveguide silencer (suara
  tetap dari waveguide). Port 2-tak tanpa pipa tala: port langsung ke pipa akustik (tanpa volume port), sama implisit.
- **Perbaikan lain yang ditemukan**: (1) muatan segar yang short-circuit dihitung sebagai afterfire yang terbakar di pipa
  (+700 K) — pada 2-tak bersilinder-karter ia keluar tak terbakar (emisi HC tinggi); kini hanya muatan misfire;
  (2) gesekan 2-tak kini Blair pers. 5.4.2 (bantalan gelinding, sepeda motor): fmep = 105 Lst N Pa — tanpa aksesori;
  (3) DR / TE atas udara.
- **Validasi — mesin balap 125 Blair** (sec. 5.5.2: 56 × 50.6, CR terperangkap 9, karter 1.35, EPO 81° / TPO 115°,
  pipa tala 11 750 rpm; terukur Gbr. 5.29): TE 0.45 / 0.66 (terukur 0.50 / 0.69) di 8780 / 11 740 rpm — sesuai;
  CE 0.36 / 0.58 (0.63 / 0.79); DR 0.81 / 0.89 (1.26 / 1.15). Sebelum paket pengisian: DR 0.66, TE 0.55, CE 0.37 di
  11 740 dan tanpa puncak tala. Dengan pembakaran 50° (uji): pmax 80 bar (terukur ±87), bmep 6.8 bar (10.5).
- **Inersia saluran transfer** (2026-11-21, `Engine::transferFlow`, `ts_transfer_len`): aliran transfer bukan lagi
  orifice kuasi-tunak — kolom gas di saluran (panjang L = 1.5 × langkah, dipilih; luas = luas port transfer penuh)
  dm/dt = (A/L)(Δp − m|m|/(2ρ CdA²)), implisit, dibatasi aliran tercekik. Momentum kolom tetap mendorong muatan saat
  tekanan silinder naik lagi (plugging) — Blair memodelkan saluran sebagai pipa. Cek 125 Blair: DR 0.86–0.91 tanpa
  inersia → 1.10 / 1.13 / 1.03 di 8780 / 9600 / 11 740 rpm (terukur 1.26 / 1.20 / 1.15; simulasi Blair sendiri ±1.1),
  CE 0.45 / 0.57 / 0.65 (0.63 / 0.65 / 0.79), TE 0.41 / 0.51 / 0.64 (0.50 / 0.54 / 0.69). Panjang 1 / 2 × langkah
  memberi DR 1.01 / 1.04 di 11 740 — sensitif, jadi parameter (tab Ports).
- **Kecepatan (2026-11-21)**: sim load di rig (render penuh dengan suara) preset 25 1 / 2 / 3 silinder: 77 / 141 / 207 %
  (commit 2732411) → 31–33 / 54–55 / 75–90 % (diukur berulang; app idle preset 25: 27 %). Caranya: limiter MC (lebih tajam dari minmod: 40 mm ≈ minmod 20 mm), sel ±40 mm,
  duct melangkah ±48 kHz (aliran port dirata-rata antar langkah — massa / energi tetap kekal), geometri dihitung sekali,
  solver batas mulai dari solusi sebelumnya, loop digabung. Harga: CE 125 Blair 0.65 vs 0.67 pada sel 20–30 mm (−3 %).
  Bug yang ditemukan sesudahnya: langkah duct adaptif (menunggu sampai batas Courant, di 0 rpm sampai 4 langkah mesin)
  membuat kopling batas terlambat → pipa berdengung sendiri ±530 Hz saat mesin diam. Kini ritme tetap ±48 kHz dan ujung
  keluar diselesaikan tiap langkah mesin; tes `[rest]` di twostroke_test (rms < 1e-3 saat diam / sesudah dimatikan).
- **Pembakaran 2-tak — Blair** (sec. 4.3.6; `Engine::burnDuration`): tunda nyala lalu kurva Vibe
  x = 1 − exp(−a (θ/b)^(m+1)) dengan a 5.25, m 1.25 (fit Blair untuk mesin GP 125 terukur, Cartwright). Data terukur:
  GP 125 10 350 rpm SE 0.96 — tunda 12°, b 41°; LS400 3000 rpm WOT — tunda 10°, b 60°; Reid 3000 rpm gas 100 / 25 /
  10 % (SE 0.80 / 0.75 / 0.65) — tunda 13 / 14 / 23°, b 49 / 43 / 45°; chainsaw 9600 rpm — b 64° (campuran "sedikit
  berpengaruh"). Blair: b "jarang < 45° atau > 65°, tak tergantung putaran dan beban" → **b = parameter ruang bakar**
  `ts_burn_deg` (squish), tanpa suku rpm / beban / campuran; preset 25: 41° (ruang balap seperti GP 125), default 50°.
  Pengenceran dan tekanan rendah beban ringan masuk ke **tunda**: mengikuti faktor kernel api (∝ 1/S_L, Flame.h),
  diskalakan agar GP 125 di rig-nya memberi 12° (faktor kernel 1.00 di 10 350 rpm — kalibrasi satu titik). Cek mesin
  ukuran LS400 (85 × 70, CR terperangkap 6.6) 3000 rpm: tunda 10.3° gas penuh / 22.4° gas ringan (SE 0.66, DR 0.23)
  vs Reid 13 / 23° (SR 0.24) dan Kee 10° — cocok. Hasil GP 125: 50 % terbakar 8.7° ATDC (terukur 9°), pmax 72 bar pada
  CE 0.59 (terukur ±87 bar pada CE 0.79). Model durasi 4-tak (A4) tidak lagi dipakai untuk 2-tak. Batas: hanya satu
  titik kalibrasi untuk tunda; data b tersebar 41–64° antar mesin (squish / bentuk ruang bakar belum dimodelkan).
- **Start / idle**: karter awal berisi campuran λ 0.8 (sisa bahan bakar dari jalan terakhir, dipilih) — dekoder
  trigger memotong percikan ±2 putaran pertama. Start hangat 0.44 s, idle ±1700 rpm (udara idle 1.0, four-stroking).
- **Four-stroking**: muncul sendiri dari model misfire umpan balik residu (Daw/ORNL, sama dengan "brap" rotari): di
  3000 rpm gas 4.5 % ±46–55 % siklus misfire (2 %: 81 %), hampir semua karena residu; batasnya bergeser karena scavenging Blair
  menyisakan lebih sedikit residu — SAE 830091 (Tsuchiya dkk., Yamaha; abstrak), Lu & Lee SAE 960746 (abstrak).
  Gas penuh: 0 % misfire.
- **Preset 25 "1-cyl 250 two-stroke (MX-style)"**: bore × stroke dan CR dari Honda CR250R 2002 (factbook Honda:
  66.4 × 72, 8.5:1 — diambil sebagai CR terperangkap → geometris 16), buang 82° / transfer 116° ATDC, lebar 0.70 / 1.10
  × bore, karter 1.40:1, reed 20 cm², karburator 38 mm, YAM14, expansion chamber motocross tala 8000 rpm. Timing port /
  lebar MX **tidak terverifikasi** (sumber: Yamaha MT-110 EPO 104°, TPO 128° — Zhang 1995; Piaggio 50 EPO 105°,
  TPO 123° — snippet). Pengapian 14° idle naik ke 22° pada 6000 rpm: terbaik di rig dengan pembakaran Blair (seperti
  20° mesin GP terukur; sebelumnya butuh 32–38° karena pembakaran lambat).
- **UI**: Engine › tipe mesin "Two-stroke"; tab Ports: port, karter, reed, silinder scavenging (Blair), DR / TE / SE /
  tekanan karter / bukaan reed langsung, expansion chamber (tala rpm, desain enduro…road race, dimensi L1–L7 / d0–d7).
- **Tes** (`twostroke_test`): geometri port; karter dipompa, reed tertutup saat tekanan karter puncak, angkat reed vs
  Collins; kemurnian keluar Blair (gas buang dulu, segar kemudian), YAM14 > YAM12 (TE, SE); validasi 125 Blair (DR ±0.2 dan TE ±0.1
  dari terukur di dua putaran, tala menaikkan TE / CE, CE > 0.6); pembakaran (tunda GP 125 ±1.5° dari 12°, 50 %
  terbakar 5–11° ATDC, tunda bertambah > 6° di beban ringan seperti Reid); pipa tala > pipa biasa, puncak torsi pindah
  dengan tala; four-stroking di gas 4.5 %; start dan idle.
- **Batas (penting)**: preset 25 kini ±31 N·m di 8000–9000 rpm (awal paket: ±12–15) vs CR250R 51 N·m @ 8000
  (spesifikasi Honda) / YZ250 41.5 N·m (dyno MXA). Sisa: (a) DR masih ±0.1–0.15 di bawah terukur dan TE di putaran
  rendah lebih kecil (0.41 vs 0.50): intake (karburator + reed) belum gas-dinamika 1D, panjang saluran transfer
  dipilih; (b) pipa tala sedikit terlalu "tinggi" (tala 8000 → puncak 9000); (c) b per mesin (squish) dipilih dari
  data Blair. Preset 25 (karburator) tidak memakai base map. Belum: oli campur (premix), port intake piston / rotary
  valve, power valve, tampilan 3D 2-tak.

---

### Paket 5 lanjutan – item 2-tak T1–T13 ✅ (2026-11-21)
Atas permintaan ("Yang bagian 2-tak kerjain semua"). Rujukan utama tetap Blair, *Design and Simulation of Two-Stroke
Engines* (SAE 1996); probe: `tests/ts_probe.cpp` (mode 0–8), tes: `twostroke_test`.

- **Mesin 125 Blair dengan data aslinya** (sec. 5.5.2): rig uji kini memakai pipa "A2" terukur (L1–L7 83 / 189 / 209 /
  65 / 78 / 205 / 250 mm, d1–d7 37.5 / 48.5 / 100 / 116 / 116 / 21 / 21 mm — sebelumnya pipa empiris Blair) dan power
  valve-nya (turun = tutup 95° BTDC, terangkat penuh 9500 rpm). Parameter baru `ts_pipe_custom`, `ts_pipe_len_mm`,
  `ts_pipe_dia_mm` (tab Ports, tombol salin dari desain empiris). Titik 8780 rpm tidak dibandingkan (posisi katupnya
  tidak diketahui — Blair juga melewatinya).
- **T1 intake 1D**: saluran dari reed / port inlet ke airbox kini persamaan Euler kuasi-1D (`Duct`, sel ±40 mm — 20 mm
  memberi DR / CE yang sama ±0.01 dengan biaya dua kali),
  satu per silinder (`IntakeSystem::ductPorts`). Ujung port = reed / port karter (orifis + karakteristik, dua arah;
  reed digerakkan beda tekanan sel pertama vs karter), ujung lain = plenum (tekanan p = p0 + 2·in, impedansi 0).
  Bahan bakar karburator datang dari plenum, injektor EFI masuk ke sel ujung reed. Sensitivitas (125 Blair 11 750 rpm):
  runner 40 mm DR 0.84, 250 mm 1.03, airbox besar 1.09 — dinamika intake kini nyata (dulu waveguide linear, ±0.04).
  Dengan corong terbuka + 200 mm (dipilih; Blair tidak memberi dimensi intake): DR 1.25 / 1.19 / 1.15 / 1.10 di
  9600 / 11 200 / 11 750 / 12 300 rpm (terukur 1.20 / 1.15 / 1.15 / 1.10; simulasi Blair 1.10 / 1.11 / 1.09 / 1.03),
  TE 0.52–0.69 (0.54–0.72), CE 0.66 / 0.74 / 0.75 / 0.76 (0.66 / 0.76 / 0.79 / 0.80), bmep 7.7 / 8.8 / 9.0 / 9.0 bar
  (8.6 / 10.2 / 10.4 / 9.9: −10…−14 %).
- **T3 suhu gas pipa**: tengah pipa A2 di 11 750 rpm 603 °C vs termokopel 517 °C (Blair Gbr. 5.30; simulasinya ±540) —
  gas terlalu panas → gelombang terlalu cepat → puncak bergeser naik. Gesek dan kalor dinding duct kini cara Blair:
  Cf Blasius 0.0791 Re^-0.25 (laminar 0.01; pers. 2.3.13), Nu = Cf Re / 2 (pers. 2.4.1) → h = Cf ρ|u| cp / (2 Pr),
  Pr 0.7, μ Sutherland. Hasil 582 °C (−21 K); sisa +55…70 K (tiap putaran), puncak bmep pipa A2 ±500 rpm di atas
  terukur. Belum ditemukan sebab sisanya (suhu gas keluar port, kalor dinding saluran buang di silinder?).
- **T6 power valve** (`ts_power_valve`, `ts_pv_low_open`, `ts_pv_rpm_low/high`; Blair sec. 5.2.2, Gbr. 5.2): tepi
  katup menggantikan tepi atas port buang (`CylGeom::exhaustArea`), celah bocor 5 % lebar port (dipilih — Blair: katup
  "tidak pernah menyegel seperti piston"); rasio kompresi terperangkap naik dengan sendirinya (pers. 5.2.7 implisit di
  geometri). Servo linear antara dua rpm, τ 0.12 s (dipilih). Uji: 125 Blair 8500 rpm, katup ditahan turun pada
  81…110° ATDC → optimum 100° (Blair Gbr. 5.31: ±100°), +51 % torsi vs katup naik. YPVS: tertutup < 6000, terbuka
  penuh 8000 rpm, durasi buang 180 / 200° (kutipan manual servis, rd350lc.net).
- **T8 inlet** (`ts_inlet` 0 reed / 1 port piston / 2 disc valve, `ts_inlet_open/close`, `ts_inlet_area_cm2`): port
  piston dibuka rok piston di sekitar TDC (simetris, tinggi = langkah dari titik buka ke TDC); disc valve: luas naik
  linear selama sudut port 56° (contoh desain Blair Gbr. 6.29 untuk GP 125, dipakai untuk semua — dipilih), penuh, lalu
  turun (pers. 5.2.8–5.2.10). Keduanya dua arah: karter menyembur balik ke intake saat port masih terbuka (tes: ±9 %
  waktu di 7000 rpm). Cd 0.7 (sama dengan reed, dipilih). Timing tipikal Blair Gbr. 1.9.
- **T7 oli campur** (`ts_oil_ratio`, 0 = pompa oli): cairan premix — karburator mengukur volume, jadi oli menggeser
  bensin (lebih banyak oli = lebih kurus; 20:1 vs 50:1 → λ 0.897 vs 0.884). Oli: ρ 0.87, LHV 42 MJ/kg, CH1.9 (nilai
  tipikal, dipilih); porsi yang terbakar 0.5 (dipilih — tidak ditemukan angka terukur, sumber yang ada forum / Wikipedia).
  Readout asap oli (g/jam), peringatan kesehatan di atas 100:1.
- **T5 squish** (`sim/Squish.h`, `ts_squish_area`, `ts_squish_clear_mm`, `ts_burn_from_squish`): kecepatan squish
  ruang bakar sentral Blair pers. 4.5.1–4.5.8 (murni geometri, ∝ rpm). Cek Prog.4.1 (Gbr. 4.14): 21.0 m/s di 10.9° BTDC,
  7.06 mJ vs 20.9 / 10 / 6.94. Opsi periode bakar dari squish: kecepatan nyala = bagian ∝ kecepatan piston (1.84 Up) +
  kecepatan squish (Blair pers. 4.3.1, nyala Kee 24.5 / 50 m/s), menempuh 0.96 bore — dua konstanta dikalibrasi pada
  LS400 Kee (b 60°). GP 125 memberi 47–60° dengan squish wajar vs 41° terukur: hanya panduan kasar, default mati.
- **T10 CPU**: intake 1D menambah beban (1 / 2 / 3 silinder 42 / 68 / 98 % di 96 kHz). 2-tak ≥ 2 silinder kini jalan
  di 48 kHz (`Simulator::rebuild`): rig 125 Blair di 48 vs 96 kHz sama ±0.01 (DR / CE / bmep). Lalu dilaporkan user:
  2–3 silinder ke atas kena batas simulasi saat gas penuh / lepas berulang. Diukur (ts_probe 9, blip 1.5 s penuh /
  1.5 s lepas, jendela 0.25 s): 4 silinder 105–114 %, profil (rdtsc): sel duct knalpot 47 %, silinder (solver batas
  duct, `pow`) 22 %, intake 18 %, sub-langkah selalu 1 — biayanya murni per sel (MUSCL-Hancock + HLLC, ±70 ns).
  Perbaikan: (1) sel intake 40 mm (hasil sama); (2) Cf Blasius di-cache, disegarkan tiap 16 langkah duct; (3) orifice
  duct dengan satu `pow` (identik secara matematis); (4) `DuctPool` — duct knalpot + intake semua silinder melangkah
  paralel di 1–3 thread pekerja (silinder − 1, maks 3, sisakan core untuk UI / audio); urutan pre (solusi batas) /
  langkah / post membuat hasilnya identik dengan serial (tes `[parallel]`: 0 dari 144 001 langkah berbeda). Pekerja
  berputar ±100 µs, lalu tidur di condition variable dan dibangunkan langsung oleh langkah berikutnya. Sel knalpot
  50 mm dicoba dan ditolak (CE −0.02…0.03, bmep −3…5 %). Hasil blip: 2 / 3 / 4 silinder 43 / 52 / 63 %, triple H1 47 %.
- **T11 / T13 preset baru** (data dari sumber yang disebut; port, rod, luas reed / port, pipa, pengapian dipilih):
  30 "2-cyl 350 two-stroke YPVS (RD350-style)" 64 × 54, YPVS 6000→8000 rpm, 59 hp @ 9000 / 40.2 N·m @ 8000 (spesifikasi
  RD350F2) — sim 35.3 N·m @ 8000; 31 "3-cyl 500 piston-port (H1-style)" 60 × 58.8, 6.8:1, port piston, berpendingin
  udara, 60 hp @ 7500 / 56 N·m @ 7000 (Moto-Data) — sim 51.3 N·m; timing H1 sendiri tidak ditemukan → tipikal Blair
  (97 / 120 / 75); 32 "1-cyl 300 two-stroke EFI (300 TPI-style)" 72 × 72, throttle body 39 mm, pompa oli, power valve
  (KTM MY22) — saudara 300 SX: 43.7 N·m @ 7500 di roda (dyno Dirt Rider) — sim 32.6 N·m (−25 %). Injeksi port transfer
  KTM diwakili injeksi di ujung reed (bahan bakar ke karter). Base map EFI 2-tak ±17 s.
- **UI**: tab Ports — power valve, jenis inlet, squish (readout kecepatan / energi + panduan Blair 15–20 m/s), oli,
  dimensi pipa terukur. Peta aliran: komponen inlet mengikuti jenisnya (jendela port / disc), tooltip pipa menunjukkan
  posisi power valve dan asap oli. Kesehatan "Ports": posisi power valve, premix / pompa oli.
- **Batas yang tersisa**: bmep 2-tak masih −8…−25 % (125 Blair −10…−14 %; imep/CE ±7 % di bawah — AFR 11.5 avgas
  Blair vs λ 0.88 kita, gesek); gas pipa +55…70 K; panjang saluran intake dan transfer dipilih; periode bakar dari squish
  hanya panduan.

### Suara turbo: surge Greitzer, sumber bunyi kompresor, BOV ✅ (2026-11-22)
Atas permintaan ("sounding turbonya kurang realistis, flutter gak dapet"). Diukur dulu (`tests/turbo_sound_probe.cpp`,
preset 16, 4500 rpm, gas penuh lalu dilepas tanpa BOV): flutter ±30× lebih pelan dari whine dan tanpa irama (status
surge berkedip ±29 000× dalam 1,8 s — aturan on/off "throttle < 8 % dan aliran kecil" yang mengubah alirannya sendiri),
energi < 200 Hz hanya 1,4 %; whine = satu sinus pada 1,6× putaran poros (angka pilihan).
- **Surge dari fisika (Greitzer 1976; model yang dipakai Galindo dkk. untuk kompresor turbo mobil, Exp. Therm. Fluid
  Sci. 32, 2008)**: aliran kompresor kini *state* dengan inersia, dm/dt = (A_c / L_c)(Δp_kompresor(m) − Δp_plenum −
  rugi saluran); plenum = node charge (pipa boost + intercooler). Garis kecepatan: cabang kanan dari peta (atau bentuk
  generik) sebagai tabel 24 titik yang dibangun ulang saat kecepatan berubah 0,2 %; kiri puncak bentuk kubik
  Moore–Greitzer (smoothstep), shut-off 0,80 × kenaikan puncak, aliran balik ditahan kuadratik (1,0 × kenaikan puncak
  pada −aliran puncak) — dipilih. Saluran: L_c 0,5 m, luas inducer (0,7 × diameter exducer; ujung 500 m/s pada putaran
  puncak), rugi 0,5 tekanan dinamis — dipilih. Generik: titik surge pada 0,25 × aliran pompa garis itu.
  Hasil (turbo_test): gas penuh tetap (boost 1,13–1,15 bar, tanpa surge); dilepas tanpa BOV → aliran berbalik, irama
  ±22 Hz pada volume 3 L, ±39 Hz pada 1,2 L (literatur: deep surge 3–10 Hz di rig berplenum besar, periode memendek
  dengan plenum kecil). Flutter kini ±3 dB dari whine gas penuh, energi didominasi 20–40 Hz.
- **Sumber bunyi kompresor** (Raitor & Neise, JSV 2008; ulasan MDPI Machines 13:948, 2025; SAE 2009-01-2053,
  2005-01-2485, 2020-01-5090, 2017-01-1051): orde poros 1× (siulan turbo: ketidakseimbangan ∝ putaran² + gaya sudu
  — 2,98 kHz pada 179 000 rpm), orde 2×, blade-pass (jumlah sudu × putaran; memudar di atas ±15 kHz — hanya terdengar
  saat spool), buzz-saw (orde poros 2..Z bersama saat Mach ujung inducer 0,85–1,05), tip-clearance noise (pita sempit
  ±½ blade-pass), whoosh 1–4 kHz dekat garis surge, dan pada surge: denyut monopol dari inlet p = (dm/dt)/(4πr) plus
  bising stall aliran balik. Level-level = pilihan (skala whine lama); nada dan irama dari fisika. Parameter baru
  `comp_blades` (12 = 6 + 6).
- **BOV**: piston pegas-massa-redaman (±45 Hz, ζ 0,08, angkat penuh 0,15 bar di atas tekanan buka — dipilih) antara
  tekanan charge dan manifold, memantul di dudukan dan stopper (bunyi "thump" dari kecepatan tumbukan). Desis = jet:
  puncak Strouhal 0,2 U/D (U isentropik / sonik dari rasio tekanan, D dari bukaan). `bov_type` 0 buang ke udara,
  1 resirkulasi (×0,08, dipilih); `bov_spring_bar` (0,25 = ambang lama).
- **Batas**: konstanta saluran / bentuk garis kiri dipilih; level relatif antar sumber dipilih; paper Loughborough
  (Walsh, ICSV22 — surge mesin bensin) tidak bisa diunduh otomatis; sisi turbin (siulan turbin, wastegate) belum.

### Twin turbo, manifold turbo, knalpot tambahan ✅ (2026-11-22)
Atas permintaan ("tambah konfigurasi knalpot, header turbo beda, dua turbo kanan-kiri, sekuensial dan paralel, X/H
pipe V8 belum ter-render").
- **Twin turbo** (`turbo_count`, `twin_mode`, `seq_rpm`): ForcedInduction kini per unit (poros, state aliran Greitzer,
  garis kecepatan, fase bunyi). Dua turbo masing-masing separuh luas turbin untuk A/R yang sama; ukuran per turbo
  0,55× kompresor / 0,45× inersia (paralel) atau 0,70× / 0,63× (sekuensial: turbo pertama memikul mesin sendirian sampai
  change-over) — dipilih.
  - Paralel: V / boxer satu turbo per bank; inline depan / belakang (manifold terbelah, ala RB26). Dua downpipe:
    true dual = dua sistem, selain itu menyatu (Y).
  - Sekuensial (Tashima dkk., SAE 941030 – 13B-REW; SAE 910624; katup 2JZ-GTE: ICV / ECV / EBV, manual Supra 1997):
    satu manifold; 1200 rpm sebelum change-over katup bypass (EBV) memutar turbo kedua — diregulasi ke ±92 % putaran
    turbo pertama; di change-over katup buang (ECV, 0,15 s) membuka; katup isap (ICV) baru membuka setelah turbo kedua
    mencapai 85 % putaran turbo pertama dan berayun ±0,3 s (urutan katup turbin dulu, kompresor belakangan: Galindo,
    Climent, Guardiola, Domenech, Int. J. Automot. Technol. 10:141, 2009). Kompresor kedua di balik ICV tertutup
    berputar di jalur relief (5 % kenaikan tekanannya). Hasil (twin_turbo_test, 13B 4500 rpm): boost 0,97 → 0,81 bar
    sesaat di change-over, pulih ±0,3 s (13B-REW memang dikenal ada "dip" transisi).
    Catatan: tanpa regulasi EBV turbo kedua overspeed tanpa beban, ICV yang membuka seketika membuang udaranya sekaligus
    → boost 1,4 bar lalu wastegate membuka penuh → dip ke 0,6 bar.
- **Manifold turbo**: log cor, tubular, **twin-scroll / divided** — silinder dibagi dua per urutan pengapian (I4
  1-3-4-2: 1+4 / 3+2, pulsa 360° terpisah; I6: 240°), tiap kelompok ke scroll sendiri (Watson & Janota,
  Turbocharging the I.C. Engine, bab 8: sistem pulsa paling efektif dengan tiga silinder per masuk turbin; paten
  pairing twin-scroll). Hasil (I4 turbo, 1300 rpm, gas penuh, wastegate tertutup): log 0,22 bar / turbo 60 000 rpm, twin-scroll 0,56 bar / 94 000 rpm; pada putaran yang boost-nya sudah di target, wastegate menyamakan keduanya.
- **Screamer pipe** (`wg_screamer`): wastegate eksternal ke udara lewat pipa pendek sendiri — aliran wastegate tidak
  lewat peredam.
- **Knalpot (sebelumnya hari ini)**: open stacks, glasspack, reverse-flow 3-pass (Munjal), muffler bercelah aktif
  (flap pengalih), cat high-flow, split dual / quad.
- **3D**: X-pipe (dua pipa bertemu di tengah lalu berpisah, peredam di belakangnya), H-pipe (pipa penyeimbang),
  Y (menyatu jadi satu); twin turbo per bank / depan-belakang / bertumpuk (sekuensial dengan pipa ECV); twin-scroll dua
  kerucut kolektor dengan sekat; wastegate eksternal + screamer.
- **Batas**: X / H pipe tidak punya sumber akademik (hanya praktisi) — fisikanya sambungan waveguide yang sudah ada;
  konstanta katup sekuensial dipilih; paper SAE 941030 / 910624 berbayar (abstrak saja).

### Rencana ECU standalone + jenis bahan bakar (disetujui 2026-11-29)
Permintaan: "lebih banyak jenis sistem injeksi dan karburator" + "kaya ECU standalone (Link, Haltech), apa yang kurang?".
Urutan: **S1 + S2** ✅ → **E1** ✅ (katalog + sirkuit karbu) → **S7** ✅ (EVAP purge + PCV) → **S3** ✅ (knock ala standalone) → **S4** ✅ (output
tambahan: kipas, pompa bensin PWM, water/meth, intercooler spray, A/C, shift light, pit limiter) → **E2** ✅ (injeksi mekanis:
K/KE-Jetronic, Hilborn, Kugelfischer) → E3 (GDI + dual port/DI) → S5 (map switching, tabel bebas, GP output, virtual aux)
→ S6 (triggerscope, kode fault, delay lambda per bank). Tiap paket dites dan dilaporkan sebelum lanjut. Rencana lengkap
dengan referensi per paket: rencana sesi 2026-11-29 (Zhao/Lai/Harrington 1999; Kasseris & Heywood SAE 2012-01-1275;
Ikoma SAE 2006-01-1259; Bosch K-Jetronic; Hilborn; Holley; Quadrajet; Weber DCOE; SU; Mikuni VM; carb icing CASA/FAA).

### S1 + S2 – model bahan bakar dan data injektor ala ECU standalone ✅ (2026-11-29)
Dibanding Link G4X (mode "Modelled": charge temp estimation, short pulse adder, timing injeksi start/centre/end) dan
Haltech: kompensasi tekanan bahan bakar diferensial **sudah ada**; yang kurang dan sekarang ditambahkan:
- **Fisika: udara isap dipanaskan dinding runner + port** (sebelumnya port bensin terkunci di suhu lingkungan + 15 K —
  IAT, boost/intercooler, dan suhu mesin tidak pernah sampai ke silinder). Efektivitas penukar panas 1 − e^(−NTU),
  h dari Dittus–Boelter (Incropera & DeWitt pers. 8.60), Nu minimum 12 (dipilih: aliran berdenyut), luas dinding =
  runner + ±80 mm port (dipilih), dinding = suhu coolant. Plenum NA kini mengikuti IAT (heat soak ikut). I4 K20:
  idle +17,8 K di atas plenum, gas penuh 6000 rpm +7,6 K (dulu tetap +15 K).
- **ECU: estimasi suhu muatan** (Link "charge temp estimate", Adaptronic "heat soak %"): IAT + bias% × (ECT − IAT),
  bias = kurva atas aliran udara yang dihitung ECU sendiri; base map mengisi kurva dari fisika mesin itu. Mode lama
  (IAT + offset tetap) tetap ada; kalibrasi lama yang dimuat otomatis tetap di mode lama (VE-nya disetel begitu).
  Hasil: +20 °C suhu lingkungan menggeser campuran idle 0,5 % (estimasi) vs 2,5 % (IAT + 15 K).
- **Suhu bahan bakar** (sensor baru): rail/bowl menghangat dengan mesin (returnless lebih panas, hot soak saat mati;
  porsi dan τ 90 s dipilih); koefisien muai 0,95e-3/K bensin, 1,1e-3 etanol, 1,2e-3 metanol (CRC Handbook; ASTM
  D1250); massa lewat orifis ∝ √ρ. ECU: kurva koreksi (base map = fisika: +1,97 % pada 60 °C).
- **Injektor nonlinear pulsa pendek** (istilah SAE J1832: opening/closing time, offset, linear flow range): jarum
  naik selama 0,5 ms setelah delay listrik, tetap 0,4 ms setelah drive mati, menutup 0,3 ms (dipilih); pulsa terlalu
  pendek berbalik sebelum angkat penuh. ECU: **short pulse adder** (base map = data flow-bench injektor terpasang).
  Hasil: 2600 cc/min di K20 idle (0,31 ms efektif): tanpa adder lambda ×1,133, dengan adder ×0,981.
- **Dead time ∝ tekanan** (+0,03 ms/bar sekitar 3 bar, dipilih) + kurva ECU "dead time by fuel pressure".
- **Tabel timing injeksi** rpm × MAP, acuan start / centre / end of pulse (dulu satu sudut di parameter mesin yang
  sebenarnya menandai *awal* pulsa walau labelnya "End of injection"). Penjadwalan: sekali per periode, boleh telat ¼
  periode bila titik mulai bergeser mundur, dipersenjatai lagi setengah periode setelah injeksi terakhir (versi
  pertama mempersenjatai dari titik mulai yang bergeser → dua injeksi per siklus dengan acuan "end").
- Base map v35 (diukur ulang otomatis). Tes: `fuel_model_test`.
- **Efek samping ke preset boost, diperbaiki di kalibrasinya**: muatan intercooler 45–70 °C kini benar-benar sampai ke
  silinder, jadi preset yang retard boost-nya 4–5°/bar knock di gas penuh (75 % rev limit, kipas dyno 50 km/h):
  16 I4 turbo retard knock 3,8°, 18 13B-REW 5,2°, 19 I6 drag 9,9° (proteksi knock aktif), 20 V6 centrifugal 5,1°.
  Sweep retard tambahan per bar → retard boost baru = batas knock dikurangi margin (dipilih; aturan praktis tuner
  ±1°/psi ≈ 14°/bar): 16 → 9°/bar, 18 → 13°/bar, 20 → 11°/bar; 19 (1,9 bar pada 8,8:1) memakai race fuel RON 104
  (dengan RON 95 batas knock-nya di sekitar TDC) dan 8°/bar. Hasil: tanpa retard knock, KI maksimum 0,71–0,81;
  torsi 16: 308, 18: 280, 19: 618, 20: 554 Nm. Preset 17 / 33 / 34 / 35 sudah aman (KI ≤ 0,42) dan tidak diubah.
  Catatan untuk S3: sensor knock rotary di 6000 rpm sudah memicu retard pada KI ±0,8 (noise floor naik dengan rpm).

### E1 – jenis karburator dan sirkuitnya ✅ (2026-11-30)
Karbu lama = satu rumus campuran (AFR 12.8 / mainJet di sinyal penuh, 13 / idleMixture saat idle, blend di antaranya).
Sekarang dibangun dari sirkuitnya (`src/sim/Carburetor.h/.cpp`, dipanggil dari `IntakeSystem::stepAir`):
- **Fisika karbu elementer** (Heywood ch. 7; persamaan sama di NACA Report 49 dan catatan AMIE): depresi venturi dari
  aliran udara (Cd 0.9, ekspansibilitas gas di throat ISO 5167-4), jet utama ~ √(Δp_nozzle − ρ_f g h). Booster venturi
  ×2.5 (side-draft auxiliary venturi ×3 – dipilih). Tinggi bahan bakar di bawah nozzle 10 mm (Heywood "orde 10 mm",
  contoh buku 4 mm – dipilih): main baru mengalir setelah sinyal mengangkatnya → kurus di aliran rendah. **Air bleed /
  air corrector** (1 = terkompensasi): tanpa bleed campuran makin kaya di aliran tinggi (gas throat memuai, 1/Y), nilai
  > 1 lebih kurus di aliran tinggi. **Ketinggian / udara panas**: jet tetap → F/A ∝ 1/√ρ_udara (AMIE; Holley: satu
  nomor jet per 2000 ft). Jet dianggap disetel di permukaan laut, 25 °C.
- **Sirkuit idle + progression**: idle port di bawah pelat + slot transfer di tepi pelat, diberi bahan bakar oleh
  vakum manifold; mengukur udara yang lewat celah pelat. Slot transfer aktif sampai 3.5 % luas bore primer, lalu
  berada di atas pelat. Meredup saat main nozzle mengalir (manual Holley 2300C/4160: idle diberi dari main well) –
  komplementer terhadap aliran main (dipilih). Lift 1 kPa (dipilih).
- **Power valve**: terbuka di bawah vakum (rating Holley dalam inHg: "65" = 6.5 inHg = 22 kPa; aturan: setengah vakum
  idle – blog Holley), +15 % (5–8 ukuran jet, EngineLabs; buku: F/A 0.064 → 0.08). Jet utama tipe yang memakai power
  valve dirancang kurus (12.8 × 1.15): **tanpa / power valve buntu → WOT kurus** (λ ×1.12 di test).
- **Pompa akselerasi**: model lama (dipertahankan); double pumper: pompa kedua di linkage sekunder.
- **Tipe** (`carbType`, `applyCarbType` memberi setelan khas):
  - *Fixed venturi*: semua barrel bersama (default, juga untuk file lama: kini dengan power valve 22 kPa).
  - *Progressive 2-barrel*: sekunder mulai di 2/3 langkah primer, penuh bersama (US Army OD1620; CARB EO D-133 ±68 %);
    tanpa power valve: primer di-jet ekonomis (14.2), sekunder kaya (11.65) – dipilih.
  - *4-barrel vacuum secondaries*: diafragma dibuka sinyal venturi primer + sekunder (port di kedua bore), check ball
    memperlambat buka (τ 0.35 s), menutup cepat; mulai di `secondaryOpen` kPa, penuh di ~13× (dari tabel pegas Holley
    20-13: pegas standar mulai ±2240, penuh ±8160 rpm di 350 CID – sinyal ∝ rpm²). Lockout: sekunder tidak buka sebelum
    primer ±0.45–0.85.
  - *4-barrel mechanical secondaries*: linkage progresif (mulai di 0.4 pedal – dipilih), pompa kedua; di rpm rendah
    sinyal primer runtuh (test: 0.40 vs 1.32 kPa di 1500 rpm) – bog (lembar Holley: bog 2000–3000 rpm).
  - *Side-draft twin-choke* (Weber DCOE): satu choke per silinder (memaksa ITB), tanpa power valve, air corrector.
  - *CV / SU*: piston naik sampai depresi rata-rata di atasnya (inersia ±30 ms) = berat + pegas (`cvDepression_kPa`,
    1.5 kPa – dipilih; angka bersumber tidak ditemukan, forum: ±1.1 kPa untuk piston SU 250 g tanpa pegas). Celah
    piston = hambatan seri dengan throttle; dekat lift penuh hilang (pemulihan tekanan venturi). Damper oli menahan
    naik, tidak menahan turun (calverst.com). Jarum: campuran tengah 13.8, ke main jet di lift penuh.
  - *Slide* (Mikuni VM / Amal / Keihin): slide = throttle (luas segmen lingkaran), depresi dari celah slide; pilot
    0–1/4, cutaway 1/8–1/4 (±8–10 % fuel, Mikuni VM Super Tuning Manual gbr. 17 → 10 %/mm), jarum 1/4–3/4, main jet
    3/4–penuh.
- **Icing**: udara venturi didinginkan penguapan bahan bakar (50 % menguap di venturi) + ekspansi (venturi, dan pelat
  dengan recovery 0.7) → hingga ±35 K di bawah ambient (UK CAA Safety Sense 14: hingga 35 °C; CASA: hingga 39 K;
  paling parah di throttle tertutup); logam karbu mengikuti dengan τ 20 s + 10 % panas manifold; di bawah 0 °C uap air
  di atas jenuh-es membeku (5 % tertangkap) → menutup luas throttle (± 1 mm es di tepi bore 5 mm = hampir menutup) dan
  menyempitkan venturi (lebih kaya – CAA: es memperkaya). **Carb heat** (+40 K, dipilih) mencegah/mencairkan.
  Parameter baru lingkungan: kelembapan relatif. Test: 5 °C / 90 % → es 14 % dalam 60 s; 30 °C / 30 % → tidak ada.
- **Percolation (hot soak)**: mesin mati, bowl > 55 °C (+0.15 K per % alkohol; forum: ±60 °C "pasti", ASTM D4814
  T(V/L=20) kelas 47–60 °C) → bahan bakar menetes ke intake ±2 mL/menit per 10 K (dipilih) → start panas kaya.
- **Slosh**: jet ±25 mm di depan pusat bowl (dipilih): akselerasi kendaraan a menurunkan level di jet sebesar
  25 mm × a/g → kurus di aliran rendah (sumber tidak memberi angka; bentuk: permukaan miring atan(a/g)).
- **Preset**: 4 V8 → 4-barrel vacuum secondaries (pegas ringan 0.6 kPa: mulai ±2000 rpm), 9 V-twin → CV 40 mm + pompa,
  10 thumper → flat slide + pompa, 25/30/31 dua-tak → slide, **baru 36: I4 1.6 twin Weber DCOE (Lotus Twin Cam-style)**.
  Builder: ≥6 silinder 4-barrel vacuum, 2–5 progressive 2-barrel, 1 silinder / dua-tak slide.
- UI: Engine Setup → Fuel: tipe + parameter relevan per tipe + pembacaan (sinyal nozzle, sekunder, piston/slide,
  power valve, porsi sirkuit idle, suhu udara venturi / logam, es, percolation); Environment: kelembapan. Peta aliran
  menamai tipe; tampilan 3D: body karbu + float bowl per choke (side-draft / slide / CV), dome CV, menara slide.
- Hasil (preset lama vs model lama): idle λ 0.89–0.96 (lama 0.89–0.94), WOT 0.87–0.91 (sama), part throttle 0.9–1.0;
  CV: depresi 1.50–1.59 kPa di part load, torsi WOT dalam 3 % fixed venturi.
- **Batasan**: efek damper CV hanya dari kompresibilitas + hambatan celah piston (dalam model orifis yang konsisten,
  udara dan bahan bakar sama-sama mengikuti depresi celah → tidak ada pengayaan besar tanpa profil jarum khusus);
  test hanya memastikan piston tertahan, depresi naik (19.7 vs 12.2 kPa) dan tidak lebih kurus. Model Quadrajet (air
  valve, metering rod) tidak terpisah – masuk "vacuum secondaries". Ukuran venturi primer/sekunder sama.
- Tes: `carb_test`.

### S7 – blow-by, ventilasi bak oli (PCV) dan EVAP purge ✅ (2026-11-30)
Sebelumnya mesin 4-tak tidak punya blow-by sama sekali (lihat catatan di `Fuel.h`), jadi paket ini dimulai dari bocoran
ring. Modul baru `src/sim/Breathing.h/.cpp`, dipanggil dari `Engine::step` setelah silinder; gasnya masuk ke intake lewat
`IntakeSystem::addManifoldGas / addUpstreamGas`.
- **Blow-by**: tiap silinder bocor ke bak oli lewat satu orifis (celah ring efektif ∝ bore, 1.8e-6 m²/m → ±0.15 mm² di
  bore 86 mm), membawa komposisi muatan saat itu (udara, bahan bakar belum terbakar, gas buang) dan entalpinya. Kalibrasi di
  antara dua patokan: DieselNet "Crankcase ventilation" (blow-by maksimum mesin baru = kW/180 dm³/s; aus = kW/90) – preset
  bensin keluar ±0.7–0.8 dari patokan itu di 85 % rev limit, diesel (tekanan silinder lebih tinggi) ±1.5–2×; dan "jauh di
  bawah 1 % aliran udara" (bensin ±0.35 %). `ringWear` 0 baru / 1 aus (blow-by ×2, test: ×1.98) / 2 ring patah. Celah ring
  dan volume antar-ring (Namazian & Heywood SAE 820088) tidak dimodelkan – satu orifis, tanpa tunda. 2-tak (karter = pompa
  bilas) dan rotary (apex leak sudah ada) tidak memakai model ini.
- **Bak oli**: node gas (1 L per liter kapasitas + 1 L, dipilih) bersuhu oli. **Katup PCV**: plunger tirus – tanpa vakum
  pegas menekannya ke dudukan (check valve backfire), terbuka antara 1–5 inHg (dipilih), luas buka maksimum di ±5 inHg,
  1/4-nya di atas 15 inHg (versi pertama terbuka penuh di vakum rendah: 1.6 g/s udara PCV saat cranking membuat V8 karbu
  preset 4 gagal hidup di parts_test) (bentuk kurva dari deskripsi industri: aliran kecil di 18–20 inHg,
  terbesar dekat 5–10, turun saat beda tekanan hilang; pita toleransi US 4056085); ±1.5 cfm saat idle untuk V8 5.2 L →
  diskalakan per liter (0.33 g/s di 2 L). Satu arah (check valve tutup saat boost). **Breather** dua arah ke intake di belakang
  filter/MAF (udara segar masuk saat idle → dibaca MAF; saat beban penuh / boost blow-by keluar ke intake sebelum throttle /
  kompresor); road draft tube (buang ke udara); breather tanpa katup (diesel CCV, motor ≤2 silinder <1.3 L – aturan dipilih).
  Test: PCV 8 % udara idle, bak oli −0.19 kPa saat idle; turbo saat boost PCV 0, breather +0.89 g/s, bak oli +1.6 kPa.
- **Gangguan**: katup PCV macet terbuka; **selang PCV retak** (1 mm² udara tak terukur ke manifold, ±7 % udara idle – test:
  STFT mesin MAF +10 %, speed density hampir tidak berubah karena MAP melihatnya; bocor 2 mm² membuat mesin MAF misfire
  kurus lalu mati); breather buntu (test: bak oli +33 vs +0.5 kPa di WOT – katup PCV hampir tertutup di vakum rendah, blow-by tidak punya jalan keluar; di mesin asli seal / dipstick yang mengalah, tidak dimodelkan).
- **Bahan bakar di oli**: bahan bakar blow-by mengembun di oli dingin (50 % di bawah 40 °C, 0 di atas 90 °C – dipilih) +
  dinding silinder mesin dingin (1 % bahan bakar terperangkap saat dingin total – dipilih); menguap kembali dengan τ 30 menit
  di 95 °C, ×e per 10 K lebih dingin (dipilih) → lewat PCV → campuran kaya (buletin Mazda / NHTSA: P0172 setelah banyak
  perjalanan pendek). Test: 3 % bahan bakar di oli panas → 0.02 g/s menguap, STFT idle −4.9 %. Tombol bench: set % / ganti oli.
- **EVAP**: kanister karbon (BWC 11 g/dL = 110 g per liter; US 8864877: 8–15 g/dL), default 1.5 L untuk EFI bensin, 0 untuk
  karbu/2-tak/diesel. Tangki menghangat ke ambient + 8 K saat pompa jalan (τ 30 menit, dipilih) → uap (Reddy SAE 892089:
  VG = 0.00817·e^(0.2357·RVP)·(e^(0.0409·T2) − e^(0.0409·T1)) g per galon ruang uap, °F, psi); isi bensin → uap terdorong ke
  kanister (persamaan AP-42 / MOBILE: 264.2·(−5.909 − 0.0949·ΔT + 0.0884·Td + 0.485·RVP) mg/L; test 1.39 g/L); kanister
  penuh → bocor ke udara (dihitung). RVP dari kandungan alkohol (dipilih: 9 psi, E10 10, E85 6).
- **Katup purge**: PWM, luas efektif 3 mm² (±0.7 g/s tercekik – dipilih, data katup Bosch tidak ditemukan), dead band 15 %
  duty (US 5353770: di bawah ±20 % belum benar-benar terbuka). Uap per kg udara purge = muatan / (100 × volume kanister
  udara) – kanister biasa bersih dalam 300–400 bed volume (US 10323553) → τ ±100 BV; maks 1 kg/kg (dipilih). Karbu: port di
  atas pelat (ported vacuum), setengah aliran katup (dipilih).
- **ECU** (`purgeStep`, tab Fuel Tuning > EVAP purge): tabel duty rpm × MAP (titik awal: 25 % idle, 80 % part load, 0 di
  atas 90 kPa), hanya di closed loop + ECT ≥ 70 °C + setelah `purgeDelay` + ada vakum; ramp `purgeRamp` %/s, ditarik turun
  0.5/s saat |STFT| > `purgeTrimLimit` (US 5351193 / US 5682862). Estimasi udara purge = `purgeFlowGs` × bentuk katup yang
  sama; **belajar konsentrasi uap** dari STFT (diserahkan dari STFT seperti LTFT) → bahan bakar injektor dikurangi lebih
  dulu; LTFT tidak belajar selama purge. Test (2500 rpm part load, kanister penuh): open loop duty 0; tanpa learning STFT
  −11.8 %, dengan learning ±0 % (0.98 g uap per g udara); kanister turun saat purge.
- **Gangguan EVAP**: katup purge macet terbuka (idle kaya kasar setelah isi bensin) / macet tertutup (kanister penuh).
- UI: Engine Setup → Intake and fuel: "Crankcase ventilation" + "Evaporative emissions (EVAP)" (tipe, keausan ring,
  gangguan, pembacaan, tombol bench); peta aliran: katup PCV (selang ke ujung plenum) dan kanister + jalur purge; log:
  purge_duty, purge_hc, canister, pcv_flow, blowby, crankcase, oil_fuel. Versi base map 36 (blow-by + PCV mengubah VE).
- Belum: tampilan 3D tidak menggambar PCV / kanister; uap purge memakai sifat bahan bakar cair (butana / pentana lebih
  ringan, stoich ±15.4 – diabaikan); purge sebelum turbo (ejector venturi) tidak ada – di boost purge berhenti.
- `ringWear < 0` = ring kedap (hanya untuk test rig, tidak ada di UI): `sim_tests` "motored closed cylinder" memeriksa
  keseimbangan massa silinder sendiri.
- Tes: `evap_pcv_test`.

### S3 – knock control ala ECU standalone ✅ (2026-11-30)
Sebelumnya "sensor knock" langsung memberi ECU indeks knock per silinder dari fisika (Livengood-Wu) – tanpa sinyal,
frekuensi, jendela, gain atau noise. Sekarang (`src/sim/KnockSensor.h/.cpp`, `Ecu::knockStep`):
- **Sinyal**: saat integral Livengood-Wu melewati 1 (end gas menyala sendiri) ruang bakar berdering di mode Draper –
  keliling pertama 1.841·c/(π·B) + mode 3.054 dan radial 3.832 (bobot 1 / 0.45 / 0.3 – dipilih), c dari suhu gas (γ 1.3).
  Rumus ECU f = 900/(π·r) (ECUMaster, Silicon Chip 1995) = mode pertama dengan c ±980 m/s. Amplitudo MAPO = 0.17 × sisa end
  gas × tekanan silinder (dipilih; knock batas ±1–1.4 bar; literatur: ringan < 1 bar, berat > 10 bar), meluruh τ 1 ms
  (dipilih). Blok: 5 g per bar di silinder terdekat (dipilih), −3 dB per jarak silinder (dipilih). Noise mesin: dering mode
  blok (1.4× frekuensi knock, Q 12) dari dudukan katup (±1 g di 3000 rpm), + pita lebar 2 g × (0.15 + (rpm/6000)²) rms
  (dipilih; paten US 4899711 / US 6591660: noise naik ±10× dari idle ke rpm maks). Sensor Bosch KS4 26 mV/g. Sensor: auto
  satu per bank (V/boxer), dua pada inline ≥5 silinder, satu selain itu; atau 0–2 (Engine Setup > Parts).
- **Chip** (meniru TI TPIC8101): per kanal sensor band-pass (Q 3 – dipilih) di frekuensi kalibrasi → gain silinder yang
  jendelanya terbuka → disearahkan → dirata-rata selama jendela (derajat setelah TDC pembakaran silinder itu, kurva start /
  lebar per rpm) → **knock level** per pembakaran (×50 – skala dipilih: noise ±0.2–1, knock ±1–5).
- **ECU**: threshold dari tabel rpm × silinder (× pengali `knock_threshold` lama – file kalibrasi lama tetap jalan) atau
  **noise yang dipelajari** × faktor (rata-rata pembakaran bersih per silinder per kolom rpm; dibatasi 1.3 × median
  silinder lain – silinder yang knock sejak awal tidak "mempelajari" knock-nya sendiri; yang belum punya 20 sampel bersih
  memakai median itu). Retard = langkah + `knockRetardProp` per 100 % di atas threshold. **Knock learning** (opsional):
  sebagian retard disimpan di tabel rpm × MAP, dikembalikan pelan saat sel bersih. **Diagnosa**: di atas 2000 rpm rata-rata
  level < `knockMinNoise` selama 1 s → sensor dianggap rusak → retard pengaman (setengah maks). Diesel: tidak ada knock
  control.
- Kalibrasi dasar: frekuensi dari bore, gain 1, jendela 10–60° ATDC, threshold 2 × noise model (3× terlalu tinggi: knock
  di 6000 rpm hilang), `knockMinNoise` 0.3 × noise di 2000 rpm.
- UI: Ignition Tuning > Knock control (frekuensi + "From bore", gain per silinder dengan path gain, kurva jendela, tabel
  threshold / mode noise, retard, learning + tabelnya); **Live Dashboard > Knock scope** (sinyal mentah + band-pass per
  derajat dengan jendela diarsir, batang level vs threshold vs noise, plot level vs rpm dengan garis threshold); log
  knock_level, knock_margin, knock_learn.
- Hasil (`knock_test`, K20 86 mm): dering 6400 Hz (rumus 6662); noise 0.15 / 0.29 / 0.83 di 1500 / 3000 / 6000 rpm (×5.5);
  +12° di 3000 rpm level 3.06 = 10.7× noise, filter salah (15 kHz) hanya 2.7×; silinder ujung terdengar 0.72×, gain 1.40
  menyamakannya; cuma silinder 3 yang +12° yang di-retard (10°, lain < 1°); threshold ×10: tabel gagal, mode noise 9.9°;
  tanpa sensor → fault + 5°; learning 6.4° di sel itu.
- Batasan: suara "ping" di audio masih jalur lama (belum memakai osilasi ini); sensor kedua tidak mendengar bank lain
  (crosstalk tidak dimodelkan); noise pita lebar sama untuk semua silinder (di mesin asli noise lokal katup/piston berbeda per
  silinder – di sini hanya lewat dudukan katup).
- Tes: `knock_test`.

### S4 – output tambahan yang berinteraksi dengan simulasi ✅ (2026-12-01)
Yang sudah ada: kipas radiator on/off bawaan model termal (98 / 93 °C, `Thermal.cpp`), pompa bensin selalu penuh
(`FuelRail`, kurva pompa linier), intercooler dengan suhu inti (`Boost.cpp`), beban aksesori tetap 4 N·m, idle PID, limiter
launch / flat shift / shift cut. Belum ada: beban listrik, A/C, water/meth, spray, shift light, pit limiter.
- **Beban listrik → alternator** (dasar untuk kipas, pompa, A/C): beban di atas dasar (kipas, pompa, pompa WMI, blower A/C)
  → torsi alternator = P_listrik / (η·ω), η 0.55 (dipilih; Delco Remy: efisiensi alternator ±50–60 %); output idle maks ±50 %
  rating (Delco Remy) → lebih dari itu aki yang menanggung, tegangan turun. 4 N·m lama tetap untuk beban dasar.
- **Kipas radiator dari ECU**: mode 0 = saklar termal (seperti sekarang), 1 = ECU on/off (ECT on / off), 2 = ECU PWM (kurva
  duty per ECT, minimum saat A/C nyala, run-on setelah mati). Aliran udara ∝ duty, daya listrik ∝ duty³ (hukum kipas),
  nominal 300 W per kipas (dipilih; kipas 12" ±80–150 W, kit ganda ±50 A). Idle-up saat kipas nyala.
- **Pompa bensin PWM**: mode 0 relay penuh, 1 tabel duty (rpm × duty injektor), 2 closed loop tekanan rail (PID pada
  sensor tekanan, untuk returnless – seperti paten US 6622707 / 5237975). Hukum afinitas pompa turbin: aliran ∝ kecepatan,
  tekanan dead-head ∝ kecepatan², kecepatan ∝ duty × tegangan aki. Pompa pelan → beban listrik turun; sistem return: aliran
  balik kecil → bensin lebih panas (share suhu bahan bakar ikut aliran balik).
- **Water/methanol injection (WMI)**: tangki (L), campuran (% metanol, maks 50 % – AEM), pompa ±10 bar, nozzle (cc/min,
  aliran ∝ √Δp), posisi setelah intercooler. Duty dari tabel rpm × MAP (start / full boost seperti kontroler AEM).
  Fisika: sebagian menguap di pipa (dibatasi saturasi uap pada suhu udara) – sisanya terbawa ke silinder dan menguap di sana
  (share seperti bahan bakar port); air = gas inert (masuk sebagai fraksi "terbakar"/dilusi → nyala lebih lambat), hvap
  2257 kJ/kg; metanol = bahan bakar tambahan (hvap 1100 kJ/kg, ekuivalen bensin 0.45 × massanya menurut kebutuhan O₂ /
  energi: 19.9 / 6.45 vs 43 / 14.7). Efek ke knock lewat suhu end gas + dilusi di Livengood-Wu yang ada. ECU: koreksi
  pengapian (+deg per % rasio WMI/bahan bakar) dan pengurangan bahan bakar untuk metanol; **proteksi**: tangki kosong /
  aliran kurang (sensor aliran) → aksi proteksi yang ada (retard / kurangi boost).
- **Intercooler spray**: tangki, nozzle di depan inti, ECU menyalakan per IAT / boost / TPS dengan durasi maks. Air yang
  menguap di sirip menarik inti ke **suhu wet-bulb** (dari suhu + kelembapan lingkungan yang ada; rumus Stull 2011), bukan ke
  suhu udara – laporan uji: efektivitas naik besar tetapi definisinya beda-beda (IOP 2020, INTI), jadi koefisien dipilih
  sehingga suhu charge turun ±10 K di beban penuh (dipilih; uji forum: 18–20 °F).
- **A/C**: kompresor = torsi di crank 14 N·m (rencana awal 20) di bawah ±1500 rpm, daya dibatasi 4 kW di atas (dipilih; NREL: puncak
  3.89 kW, turun ke 2.10 kW setelah ±10 menit – kabin dingin, τ 300 s dipilih; naik dengan suhu lingkungan); lonjakan saat
  kopling masuk. Kondensor di depan radiator: panas = daya kompresor × (1 + COP≈2) memanaskan udara radiator → kipas
  dipaksa minimum. ECU: permintaan A/C → idle-up (target +X rpm, langkah katup idle) → kopling setelah tunda; A/C putus saat
  WOT, rpm tinggi, ECT tinggi, rpm rendah.
- **Shift light**: rpm per gigi (kurva), 5 tahap LED + kedip di titik shift; widget di dashboard. Tanpa fisika.
- **Pit lane limiter** (Haltech: ignition / fuel cut sampai di bawah batas kecepatan, retard + koreksi bahan bakar, batas
  bukaan DBW, tidak aktif di atas kecepatan tertentu): saklar di Live controls / tombol gamepad, batas km/h, band potong
  halus memakai mesin potong launch yang ada.
- UI: Engine Setup > Parts (kipas, pompa, WMI, spray, A/C); ECU: tab "Aux outputs" (kipas, pompa, WMI, spray, A/C, shift
  light) + pit limiter di tab Motorsport; Live: saklar A/C / spray / pit limiter, lampu shift; peta aliran: nozzle WMI,
  spray IC, kompresor A/C, kipas berputar sesuai duty; log channel baru.
- Tes rencana `aux_test`: kipas PWM menahan ECT dekat target dengan daya lebih kecil dari on/off; beban kipas / A/C
  menurunkan idle tanpa idle-up, dengan idle-up tetap; pompa PWM closed loop menahan tekanan + arus lebih kecil di idle; WMI
  menurunkan suhu charge dan knock (margin pengapian naik), tangki kosong → proteksi; spray menurunkan IAT setelah heat soak;
  pit limiter menahan kecepatan di batas (±2 km/h); shift light menyala di rpm per gigi.
- **Implementasi** (`src/sim/Auxiliary.h/.cpp`, `Ecu::auxStep`, pit limiter di `Ecu::motorsportStep`): sesuai rencana, dengan
  catatan: torsi A/C dibatasi 14 N·m, lonjakan ×1.3 selama 0.3 s (20 N·m / ×1.5 membuat idle anjlok di bawah 450 rpm
  bahkan dengan idle-up); idle-up default +100 rpm, langkah katup 0.10, kopling setelah 0.5 s; putus karena rpm rendah
  (rata-rata idle < 450 rpm) ditahan selama waktu putus – kalau langsung masuk lagi, kopling bolak-balik. Mesin 2-tak
  tanpa torsi alternator / A/C (magneto, seperti beban aksesori yang 0); torsi alternator tidak pernah negatif dan nol saat
  kunci mati (sebelumnya pompa mati memberi beban "negatif" yang memutar mesin 2-tak setelah mati); pompa di relay
  termasuk beban dasar (hanya pompa yang diperlambat ECU mengubah beban). `evap_pcv_test` (selang PCV retak): STFT idle MAF
  sekarang dirata-rata 12 s, bukan 3 s – idle closed loop berayun, dan perubahan beban sekecil 0.02 N·m membalik hasil
  rata-rata 3 s; hasil 12 s +8.3 % (S7: +10 %). Lainnya: beban dasar 250 W + pompa bensin penuh ditanggung 4 N·m lama, torsi alternator hanya untuk beban di atasnya
  (pompa yang diperlambat memberi beban negatif); tegangan turun 0.5 V per kW kekurangan (dipilih). Kipas default
  120 W + 90 W/L (150–600 W). Tabel pompa default tidak di bawah 65 % (pompa turbin perlu ±√(1/2.2) = 67 % kecepatan untuk
  mencapai tekanan regulator sama sekali). Tabel WMI default naik dengan rpm (rasio WMI/bahan bakar ±tetap); nozzle default
  20 % aliran bahan bakar rated; kurva spark +4° dan fuel −5 % di duty penuh (metanol ±4.8 % ekuivalen bahan bakar). Proteksi
  baru `wmi_flow` (% aliran yang diharapkan, aktif hanya saat kit menyemprot > 20 %). Pendinginan WMI memakai jalur
  pendinginan port yang sama dengan nitrous (dijumlah). Mode pompa 0 (relay) tidak berubah dari sebelumnya.
- UI: Engine Setup > Parts > "Electrical and accessories"; Engine Control > **Aux outputs** dan **Pit limiter**; lampu
  dashboard (shift light 5 LED, Fan / A/C / Pit / WMI / Spray); tombol A (A/C), P (pit limiter), K (spray, tahan); peta
  aliran: tangki + nozzle WMI di pipa charge, tetesan spray di intercooler; log fan_duty, elec_load, pump_duty, fuel_dp,
  ac_kw, wmi_ccmin, wmi_level, shift_stage, pit_active.
- Hasil (`aux_test`, K20 kecuali disebut): kipas di 97 °C – saklar termal mati, ECU on/off 330 W, PWM duty 0.81 = 173 W
  (52 %), +2.3 N·m di crank saat penuh; model termal 1 jam di 35 °C: on/off 91–96 °C rata-rata 95 W, PWM datar 92.1 °C
  28 W. Alternator 120 A di idle: 14.19 V; 40 A (maks 313 W vs beban 395 W): 12.20 V. A/C di idle: kompresor 1.34 kW
  (dibatasi torsi), tanpa idle-up turun ke 328 rpm, A/C diputus pengaman mogok, lalu 813 rpm (target 850); dengan idle-up
  turun ke 677 rpm lalu 900 rpm. Pompa:
  relay 75 W; tabel 33 W di idle; closed loop 3.00 bar di idle (25 W, duty 0.58) dan 3.01 bar di 6000 rpm WOT. WMI (turbo
  I4, 3500 rpm WOT, +6°): charge port −27.5 K, knock 1.79 → 1.50, torsi 320 → 356 N·m, 196 cc/min (nozzle 345, melawan
  boost); tangki kering → proteksi aktif (kurangi boost). Spray (heat soak, 30 °C 40 %): inti 55.8 → 43.1 °C, charge
  73.2 → 63.8 °C. Shift light 0 / 3 / 5 / kedip. Pit limiter 60 km/h di gigi 2: 59.8–60.9 km/h; dilepas → 92 km/h dalam 3 s.
- Batasan: kompresor A/C tidak digambar di peta aliran (tidak ada aksesori depan di sana); kipas run-on hanya di mode ECU;
  air WMI yang belum menguap tidak dimodelkan sebagai tetesan (hanya pembagian penguapan tetap); efek oktan metanol di luar
  pendinginan tidak dimodelkan; jumlah beban listrik dasar (250 W) tetap.
- Tes: `aux_test`.

### E2 – injeksi mekanis ✅ (2026-12-01)
`FuelSystem::Mechanical` + `mechType`: K-Jetronic, K-Jetronic Lambda, KE-Jetronic, Hilborn, Kugelfischer
(`src/sim/MechInjection.h/.cpp`). Bahan bakar diukur oleh perangkat keras; ECU hanya pengapian, kecuali Lambda-K
(frequency valve) dan KE (arus EHA + katup udara idle).

**Sumber**
- Bosch, *K-Jetronic technical instruction*: plat sensor "suspended body", lift linear, 0.1 bar di celah, sistem ±5 bar,
  control pressure ±0.5 bar dingin / ±3.7 bar panas, injektor buka ±3.5 bar, thermo-time switch (mati di atas +35 °C,
  7.5 s di −20 °C), auxiliary air device, plat melewati posisinya saat gas dibuka mendadak.
- Manual bengkel VW Golf Mk1: control pressure dingin menurut suhu (20 °C 1.0–1.7 bar), panas 3.4–3.8 bar, 1.3–2.5 menit
  sampai panas dengan pemanas.
- isham-research (Audi): diafragma beban penuh 3.45–3.75 → 2.75–3.05 bar. Uji tekanan K-Jet: tekanan sisa ≥ 2.6 bar
  setelah 10 menit.
- automotivetechinfo.com 1988 ("K-Lambda watchdog", "KE-Jetronic strategies"): duty 50 % pusat, batas ±15–90 %; EHA
  ±−60..+120 mA, 7–10 mA panas open loop, 4–16 mA closed loop, 0 mA ±0.2 bar (limp kurus), arus negatif = decel cut;
  k-jet.biz (uji bangku): −10 mbar per mA.
- Katalog Hilborn: pompa ½ putaran crank, ukuran PG150, pill 0.020–0.250 in (lebih besar = lebih kurus), bypass
  sekunder mati di ≥ 25°, lean-out "biasanya sekitar 6500 rpm"; Engine Labs: pompa 25–50 % di atas kebutuhan;
  racecarbook: daftar nozzle (#4 0.016 in .. #20 0.035 in, d ≈ 0.0079·√N in); Kinsler "Orifice theory": tekanan ∝ aliran².
- Spesifikasi BMW E12 520i: nozzle Kugelfischer PL 04 buka 30–38 kg/cm²; bimmerlife: elemen lilin −20..+80 °C.

**Model**
- **K / Lambda-K / KE:**
  - Plat: lift ∝ udara / √(ρ_udara · gaya balik) — dari keseimbangan gaya prinsip suspended body; udara = udara segar
    lewat throttle (dirata-rata per tick ECU).
  - Dinamika plat: massa-pegas-peredam 12 Hz, ζ 0.7, restriktor peredam 25 ms (dipilih).
  - Corong: +8 % idle, −3 % beban parsial, +4 % beban penuh (bentuk dari Bosch, angka dipilih).
  - Bahan bakar ∝ lift × bentuk corong × sekrup CO × √(ρ_bahan bakar) (lewat celah, bensin per volume).
  - Control pressure (K, Lambda-K): dingin 1.35 bar di 20 °C, +0.04 bar/K, minimum 0.5; pemanas τ 45 s; diafragma −0.7 bar
    di vakum < 2–8 kPa; gaya balik plunger = Pc + 0.6 bar (dipilih).
  - Sistem 5.0 bar (KE 5.4); pompa jalan saat mesin berputar atau 1 s setelah kunci ON; akumulator τ 2400 s (bocor:
    30 s); injektor buka di 3.5 bar.
  - Uap: titik didih 50 °C + 12 K per bar absolut (dipilih) → start panas kurus sampai pompa membilasnya.
  - Cold start valve: 6 % bahan bakar rated (dipilih) ke plenum.
  - Start panas: kaya ×1.5 saat cranking (seperti model karbu) dan +30 % yang meluruh 1.5 s setelah hidup (bahan bakar yang
    tertinggal di port selama cranking; dipilih). Plat hanya mengukur udara lewat throttle, sedangkan setelah hidup silinder
    juga mengosongkan plenum. Hanya saat mesin panas.
  - Mesin panas yang baru mati: akumulator masih ±3 bar.
  - Auxiliary air device (juga fast idle Kugelfischer): τ 100 s panas / 900 s dingin.
  - Lambda-K: bahan bakar ×(1 + 0.5·(duty − 0.5)); ECU = STFT → duty 0.5 + STFT/50 (15–90 %).
  - KE: Δp celah = 0.2 + 0.01·mA bar, aliran ∝ √Δp; ECU menghitung faktor (1/λ target × ½ warm-up × ⅓ akselerasi EFI ×
    STFT × √(baro/101.3)) → mA; potong (rev limit, proteksi, decel) = −60 mA. (Kurva warm-up / akselerasi EFI penuh
    membanjiri start dingin dan buka gas: plat sudah mengukur massa udara dan berayun sendiri.)
- **Hilborn:**
  - Tekanan pompa diselesaikan (biseksi) dari Σ Cd·A·√(2ρΔp) = aliran pompa, lewat:
    - nozzle (di stack di atas butterfly: tekanan atmosfer, hanya boost yang melawan – Kinsler);
    - barrel valve: 8 × luas nozzle × (1 − f)^1.5, f = bagian udara WOT yang dilewatkan throttle pada sudut itu (luas
      butterfly terhadap orifice ekuivalen mesin di 40 % rpm rated, Δp 20 kPa) – bentuk dan ukuran dipilih;
    - poppet bypass utama 0.14 bar + pill (dipilih: pegas 0.016 in lebih ringan dari 0.020 in Holley ±3 psi);
    - bypass sekunder 0.7 bar di bawah ±25°;
    - lean-out: tekanan set = tekanan di rpm lean-out WOT; area 0.6 × pill sampai +50 % tekanan (dipilih).
  - Auto-size (nilai 0): pompa 1.35 × kebutuhan di 0.88 × rev limit (VE 0.95, dipilih); nozzle untuk ±3.45 bar (50 psi);
    pill untuk AFR WOT. Lean-out bawaan mati.
  - Primer: 5 % bahan bakar rated ke stack selama 1.5 s pertama cranking (kru menyemprot bahan bakar ke stack; dipilih).
- **Kugelfischer:**
  - Cam 3D = tabel `mech_cam` (mm³/langkah, rpm × throttle) di file kalibrasi.
  - Digerinda dari peta VE alpha-N (`mechCamFromVe`): udara = VE × baro × Vd / (R × T_charge taksiran ECU untuk mesin
    panas – VE peta relatif terhadap suhu itu), AFR cruise → WOT dengan smoothstep 55–90 % throttle. Throttle tertutup di
    atas idle: udara per langkah ∝ 1/rpm (bukaan idle tercekik; peta hanya menyimpan nilai firing terendah di sana).
  - Sekrup idle preset 2002tii 3.5: setara bukaan katup idle rig base map – zona idle cam digerinda untuk udara itu.
  - Base map diukur untuk tipe ini (rig memakai EFI port, udaranya sama).
  - Governor τ 0.1 s; elemen lilin +30 % di −20 °C → 0 di +80 °C (dipilih dalam rentangnya); aneroid × baro/101.3.
  - Fast idle dingin: perangkat warm-up menahan throttle sedikit terbuka (udara idle × (1 + 1.2 × buka)) dan memutar cam:
    delivery di zona throttle tertutup ikut × (1 + 1.2 × buka) (dipilih).
  - Satu penyaluran per siklus mulai di `injectionAngle`, selama 60° crank (dipilih).

**ECU**
- Tipe tanpa kontrol bahan bakar: rev limit / proteksi lewat spark cut, seperti karbu.
- KE: kontrol idle (katup + spark) seperti EFI.
- Closed loop Lambda-K / KE berjalan walau auto-tune aktif (auto-tune hanya untuk peta VE EFI).

**UI**
- Engine Setup > Fuel system > "Mechanical injection" berisi tipe, sekrup CO, sekrup idle, kebocoran akumulator,
  ukuran Hilborn (dengan tombol auto) dan "Grind the cam".
- Engine Control > **Mechanical injection**: frequency valve, arus EHA, decel cut KE, dan tabel cam Kugelfischer.
- Builder: Fuel > "Mechanical injection (K-Jetronic)".
- Peta aliran: distributor / pompa Hilborn / pompa inline di kanan mesin, satu saluran per silinder.
- Log: mech_system, mech_control, mech_plate, mech_eha, mech_fv_duty, mech_stroke.
- **Preset baru:** I4 1.8 K-Jetronic (Golf GTI Mk1), I4 2.3 16v KE-Jetronic (190E 2.3-16), I4 2.0 Kugelfischer
  (2002tii), V8 5.7 Hilborn bermetanol (sprint, semua angka dipilih).

**Temuan:** base map preset I4 2.0 terlalu tinggi ±12 % di WOT 4000 rpm.
- veTps 101.5 %, padahal udara yang terjebak setara 0.85.
- Selama ini auto-tune EFI yang menutupinya: setelah 10 s VE turun ke 89 dan λ 0.87.
- Cam Kugelfischer yang digerinda dari peta itu ikut kaya di sana (λ 0.72 vs EFI tanpa auto-tune 0.75).
- Belum diperbaiki (di luar E2).

**Batasan**
- Tekanan kontrol tidak dipengaruhi ketinggian (hanya diafragma beban penuh).
- Tanpa overrun cut pada K biasa.
- Lean-out dan barrel valve memakai bentuk yang dipilih.
- Lucas PI tidak dibuat.
- Hilborn bermetanol tidak bisa idle dingin tanpa gas (tidak ada pengayaan / fast idle dingin – mesin balap dipanaskan dulu);
  tes start dingin hanya untuk K, KE, Kugelfischer.
- Engine view 3D menggambar throttle body biasa (distributor / pompa hanya di peta aliran).
- Belum dicek di jendela app.
- Plat sensor mengukur udara di throttle (bukan sebelum turbo).

**Hasil (`mech_injection_test`)**
- K-Jetronic (I4 2.0, panas, 3000 rpm): λ 0.93 / 0.97 / 1.00 di throttle 8 / 14 / 22 %, WOT 0.91 (diafragma).
- Warm-up regulator (start 20 °C): 1.45 bar dan λ 0.69 dingin → 3.62 bar setelah 2.5 menit, λ 0.97 (mesin panas 0.98).
- Ketinggian 2000 m: λ 0.85 vs 0.98 di permukaan laut.
- Buka gas mendadak: plat puncak 0.52 vs stabil 0.29.
- Cold start valve: 7.2 s di −20 °C, 3.1 s di +10 °C, tertutup di +40 °C.
- Tekanan sisa setelah 10 menit: 3.89 bar; akumulator bocor 0 bar dan uap 100 %.
- Lambda-K (sekrup CO ±10 %): λ 0.968 / 0.966 dengan duty 0.87 / 0.44.
- KE: λ 0.96 di 12.5 mA (closed loop); throttle tertutup di 3500 rpm → −60 mA, bahan bakar 0.
- Hilborn (I4 ITB, WOT): aliran nozzle ×1.89 untuk dua kali rpm; λ 0.85 di 6000; pill +0.010 in → λ 1.09; lean-out 6500
  → λ 1.22 vs 1.09 tanpa di 7700. V8 bermetanol: idle λ ±0.8, 2500 rpm / 10 % 0.92, 4000 / 30 % 1.01, WOT 6000 0.78.
- Kugelfischer: WOT 4000 λ 0.74 (EFI pada peta yang sama 0.75); 3000 parsial 1.05 (target cruise 1.00); dingin 0 °C 0.96.
- Start (warm / 5 °C):
  - K-Jetronic: 1.3 s / 1.0 s, idle 925 / 1366 rpm;
  - KE-Jetronic: 1.0 s / 1.2 s, idle 843 / 997 rpm;
  - Kugelfischer: 1.2 s / 0.7 s, idle 1105 / 1481 rpm;
  - Hilborn bermetanol (panas saja): 2.2 s, idle 1616 rpm, blip 7835.
- Semua kembali ke idle setelah blip.
- Regresi penuh 29 test lolos.
- Tes: `mech_injection_test`.

## 5. Keputusan (sudah disepakati)

1. **Urutan fase:** sesuai daftar di atas (1 Fondasi → 2 Kalibrasi → 3 Kontrol → 4 Monitoring → 5 Motorsport → 6 Lanjutan).
2. **Isi Fase 1:** seperti yang ditulis, ditambah navigasi UI baru (1a) dan katalog komponen lengkap (1b).
3. **Komponen:** katalog lengkap, dan tiap komponen punya efek fisik.
4. **UI:** navigasi 12 bagian langsung dipasang di Fase 1a.
5. **File kalibrasi:** disimpan sebagai JSON di folder `calibrations/`, satu set profil per konfigurasi mesin. Semua pengaturan tetap diubah langsung di aplikasi.
6. **Dependensi baru:** ImPlot3D (FetchContent) untuk permukaan 3D tabel, di Fase 2.
7. **Gaya UI:** gelap dan padat, terinspirasi software tuning profesional, tanpa nama, logo, atau tampilan merek tertentu.
8. **Satuan:** metrik default, dengan tombol imperial (Fase 4).
