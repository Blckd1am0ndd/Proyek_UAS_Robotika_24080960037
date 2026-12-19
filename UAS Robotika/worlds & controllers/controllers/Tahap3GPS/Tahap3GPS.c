/*
 * SONY GHANIM - TI-5D - 24080960037
 *
 * TAHAP 3: LINE FOLLOWING DENGAN PID - 5 SENSOR GARIS (v6: GPS, jalur T, garis putus, finish)
 * Webots R2025a - E-puck
 *
 * Sensor (dari kiri ke kanan): sen_ki2, sen_ki, sen_tengah, sen_ka, sen_ka2
 *
 * Alur:
 *  0. Di awal robot diam sebentar untuk mengukur nilai sensor di atas lantai PUTIH.
 *  1. Nilai tiap sensor diubah jadi "tingkat gelap" 0.0 (putih) sampai 1.0 (hitam).
 *  2. Posisi garis (error) dihitung dari kelima sensor, dihaluskan, lalu diolah PID
 *     untuk membedakan kecepatan roda kiri dan kanan.
 *  3. GPS dipakai untuk mengukur jarak: mundur sejauh tertentu dan maju melewati celah.
 *  4. JALUR T: kalau kelima sensor melihat palang hitam lalu garis habis di depannya,
 *     robot MUNDUR (diukur GPS), lalu PUTAR BALIK, lalu mengikuti garis lagi.
 *  5. GARIS PUTUS: kalau semua sensor putih, robot maju lurus sebentar (melewati celah).
 *     Kalau garis belum ketemu, robot MUNDUR sampai garis terlihat, lalu mencari
 *     dengan menyapu kiri-kanan.
 *  6. FINISH: robot BERHENTI hanya jika posisi GPS-nya dekat titik finish (FINISH_X,
 *     FINISH_Y). Ujung garis di tempat lain (misalnya potongan uji recovery) BUKAN finish:
 *     robot putar balik dan melanjutkan.
 *  7. Saat berhenti, loop tetap berjalan dengan kecepatan roda 0 (MODE_BERHENTI),
 *     supaya perintah berhenti pasti diterapkan oleh Webots.
 */

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <webots/gps.h>
#include <stdio.h>
#include <math.h>

#define NUM_SENSOR 5

/* ---------- PARAMETER PID (tala dengan trial and error) ---------- */
#define KP 8.0
#define KI 0.05
#define KD 0.2
#define INTEGRAL_MAX 2.0
#define ALPHA_E 0.3         /* penghalus error (0..1), makin kecil makin halus, robot makin tidak goyang */
#define ALPHA_D 0.3         /* penghalus turunan (0..1), makin kecil makin halus */

/* ---------- KECEPATAN ---------- */
#define BASE_SPEED 3.0
#define MAX_SPEED 6.0       /* batas motor e-puck sekitar 6.28 rad/s */
#define CREEP_SPEED 2.0     /* maju pelan saat garis hilang */
#define BACK_SPEED 2.5      /* kecepatan mundur */
#define SWEEP_SPEED 3.0     /* kecepatan menyapu saat mencari garis */
#define UTURN_SPEED 2.5     /* kecepatan putar balik di tempat */

/* ---------- KALIBRASI ---------- */
#define INIT_STEPS 12       /* langkah diam di awal untuk mengukur nilai putih */
#define INIT_SKIP 4         /* langkah pertama dibuang (sensor belum stabil) */
#define INIT_MAKS 40        /* jumlah maksimal sampel untuk median */
#define RENTANG_MIN 20.0    /* selisih putih-hitam minimal agar kalibrasi dianggap valid */
#define ZONA_MATI 0.25      /* 25% terang dianggap putih, 25% tergelap dianggap hitam (meredam noise) */

/* ---------- DETEKSI GARIS ---------- */
#define LOST_LEVEL 0.30     /* total gelap di bawah ini = semua sensor putih */
#define FOUND_LEVEL 0.50    /* total gelap di atas ini = garis ditemukan lagi */
#define HILANG_STEPS 6      /* langkah (x32 ms) putih berturut-turut sebelum dianggap hilang */

/* ---------- JALUR T ---------- */
#define T_SENSOR_MIN 4      /* minimal sensor yang gelap bersamaan = palang melintang */
#define T_LANGKAH_MIN 2     /* palang harus terlihat minimal sekian langkah berturut-turut */
#define T_WINDOW 30         /* garis hilang dalam waktu ini (x32 ms) setelah palang = jalur T */
#define T_BACK_STEPS 120    /* batas waktu mundur di jalur T (pengaman jika GPS macet) */
#define UTURN_MIN_STEPS 20  /* putar balik minimal sekian langkah sebelum boleh menerima garis */
#define UTURN_MAX_STEPS 160 /* batas waktu putar balik (jika garis tidak ketemu, mulai menyapu) */

/* ---------- GARIS PUTUS & RECOVERY ---------- */
#define BACK_STEPS 120      /* batas waktu mundur untuk mencari garis (pengaman jika GPS macet) */
#define SWEEP_STEPS 22      /* lama menyapu satu arah (sekitar 95 derajat) */
#define PULIH_WINDOW 40     /* hilang lagi dalam waktu ini (x32 ms) setelah recovery = ujung garis */

/* ---------- GPS: FINISH & JARAK ---------- */
#define FINISH_X 0.41       /* koordinat x ujung garis finish (lihat Console: "UJUNG GARIS di ...") */
#define FINISH_Y -0.49      /* koordinat y ujung garis finish */
#define FINISH_RADIUS 0.04  /* robot berhenti jika jaraknya ke titik finish kurang dari ini (meter) */
#define T_MUNDUR_JARAK 0.06 /* di jalur T, mundur sejauh ini dari tempat garis hilang (meter) */
#define GAP_JARAK 0.06      /* melewati celah garis putus: maju lurus paling jauh ini (meter) */
#define MUNDUR_JARAK_MAKS 0.12 /* recovery: mundur paling jauh sejauh ini sambil mencari garis (meter) */

#define MODE_INIT 0
#define MODE_IKUTI 1
#define MODE_LURUS 2
#define MODE_MUNDUR 3
#define MODE_CARI 4
#define MODE_T_MUNDUR 5
#define MODE_PUTAR 6
#define MODE_BERHENTI 7

static double putih = 0.0;     /* nilai sensor di atas lantai putih (diukur di awal) */
static double hitam = 0.0;     /* nilai terkecil yang pernah terbaca (garis hitam) */

static double median3(double a, double b, double c) {
  double lo = a < b ? a : b;
  double hi = a < b ? b : a;
  double m = c < hi ? c : hi;
  return lo > m ? lo : m;
}

static double gelap(double nilai) {
  double rentang = putih - hitam;
  if (rentang < RENTANG_MIN) return 0.0;
  double d = (putih - nilai) / rentang;                   /* 0 = putih ... 1 = hitam */
  d = (d - ZONA_MATI) / (1.0 - 2.0 * ZONA_MATI);          /* buang noise di dekat putih/hitam */
  if (d < 0.0) d = 0.0;
  if (d > 1.0) d = 1.0;
  return d;
}

static double jarak(double x1, double y1, double x2, double y2) {
  return sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));
}

static double batas(double x, double lo, double hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

int main(void) {
  wb_robot_init();

  int time_step = (int)wb_robot_get_basic_time_step();
  double dt = time_step / 1000.0;

  const char *nama[NUM_SENSOR] = {"sen_ki2", "sen_ki", "sen_tengah", "sen_ka", "sen_ka2"};
  /* bobot posisi: kiri positif, kanan negatif */
  const double bobot[NUM_SENSOR] = {1.0, 0.5, 0.0, -0.5, -1.0};
  WbDeviceTag sensor[NUM_SENSOR];

  WbDeviceTag motor_kiri = wb_robot_get_device("left wheel motor");
  WbDeviceTag motor_kanan = wb_robot_get_device("right wheel motor");

  WbDeviceTag gps = wb_robot_get_device("gps");
  int ada_error = (motor_kiri == 0 || motor_kanan == 0);
  if (gps == 0) {
    printf("ERROR: GPS tidak ditemukan. Tambahkan node GPS bernama \"gps\" di robot.\n");
    ada_error = 1;
  }
  for (int i = 0; i < NUM_SENSOR; i++) {
    sensor[i] = wb_robot_get_device(nama[i]);
    if (sensor[i] == 0) {
      printf("ERROR: sensor %s tidak ditemukan. Periksa nama device.\n", nama[i]);
      ada_error = 1;
    }
  }
  if (ada_error) {
    printf("ERROR: ada sensor atau motor yang tidak ditemukan.\n");
    wb_robot_cleanup();
    return 1;
  }

  for (int i = 0; i < NUM_SENSOR; i++)
    wb_distance_sensor_enable(sensor[i], time_step);

  wb_gps_enable(gps, time_step);

  wb_motor_set_position(motor_kiri, INFINITY);
  wb_motor_set_position(motor_kanan, INFINITY);
  wb_motor_set_velocity(motor_kiri, 0.0);
  wb_motor_set_velocity(motor_kanan, 0.0);

  int mode = MODE_INIT;
  int langkah = 0;               /* nomor langkah simulasi */
  double error = 0.0;
  double error_lalu = 0.0;
  double error_halus = 0.0;
  double error_pid = 0.0;
  double integral = 0.0;
  double turunan_halus = 0.0;
  int hitung_hilang = 0;
  int fase_cari = 0;
  int langkah_mode = 0;          /* lama berada di mode yang sedang berjalan */
  int arah_cari = 1;             /* +1 = menyapu ke kiri dulu, -1 = ke kanan dulu */
  int langkah_pulih = -100000;   /* langkah saat terakhir kali recovery (mundur) berhasil */
  int langkah_palang = -100000;  /* langkah saat terakhir kali palang melintang terlihat */
  int hitung_palang = 0;         /* berapa langkah berturut-turut palang terlihat */
  int sudah_putih = 0;           /* saat putar balik: sensor sudah meninggalkan garis */
  double px = 0.0, py = 0.0;     /* posisi robot dari GPS */
  int gps_ok = 0;                /* 1 jika GPS sudah memberi posisi valid */
  double garis_x = 0.0, garis_y = 0.0;   /* posisi terakhir saat garis masih terlihat */
  double acuan_x = 0.0, acuan_y = 0.0;   /* titik acuan jarak (tempat garis hilang) */
  double sampel_awal[INIT_MAKS];
  int cacah_awal = 0;
  double riwayat[NUM_SENSOR][3] = {{0}};
  double terakhir_valid[NUM_SENSOR] = {0};

  printf("Controller line following PID v6 (GPS, jalur T, garis putus, finish) berjalan.\n");

  while (wb_robot_step(time_step) != -1) {
    langkah++;

    double nilai[NUM_SENSOR];      /* pembacaan langsung, dipakai untuk kendali */
    double nilai_med[NUM_SENSOR];  /* median 3 pembacaan, dipakai untuk kalibrasi */
    double g[NUM_SENSOR];
    double total = 0.0;
    double kecil = 1e9;
    int jumlah_gelap = 0;
    int ujung = 0;                 /* 1 = ujung garis terdeteksi pada langkah ini */

    /* Baca sensor. Nilai tidak valid (NaN / negatif) diganti nilai valid terakhir.
       Untuk kalibrasi dipakai median 3 pembacaan agar lonjakan sesaat tidak merusak
       nilai putih/hitam. */
    for (int i = 0; i < NUM_SENSOR; i++) {
      double mentah = wb_distance_sensor_get_value(sensor[i]);
      if (isnan(mentah) || mentah < 0.0) mentah = terakhir_valid[i];
      terakhir_valid[i] = mentah;
      riwayat[i][2] = riwayat[i][1];
      riwayat[i][1] = riwayat[i][0];
      riwayat[i][0] = mentah;
      nilai[i] = mentah;
      nilai_med[i] = (langkah >= 3) ? median3(riwayat[i][0], riwayat[i][1], riwayat[i][2]) : mentah;
      if (nilai_med[i] < kecil) kecil = nilai_med[i];
    }

    /* Baca posisi GPS. Nilai tidak valid (NaN) diabaikan. */
    {
      const double *p = wb_gps_get_values(gps);
      if (!isnan(p[0]) && !isnan(p[1])) {
        px = p[0];
        py = p[1];
        gps_ok = 1;
      }
    }

    double kecepatan_kiri = 0.0;
    double kecepatan_kanan = 0.0;
    double koreksi = 0.0;

    if (mode == MODE_INIT) {
      /* Diam dan ukur nilai sensor di atas lantai putih. */
      if (langkah > INIT_SKIP) {
        for (int i = 0; i < NUM_SENSOR; i++)
          if (cacah_awal < INIT_MAKS) sampel_awal[cacah_awal++] = nilai_med[i];
      }
      if (langkah >= INIT_STEPS && cacah_awal > 0) {
        /* putih = median semua sampel (tahan terhadap lonjakan) */
        for (int a = 1; a < cacah_awal; a++) {
          double x = sampel_awal[a];
          int b = a - 1;
          while (b >= 0 && sampel_awal[b] > x) { sampel_awal[b + 1] = sampel_awal[b]; b--; }
          sampel_awal[b + 1] = x;
        }
        putih = sampel_awal[cacah_awal / 2];
        hitam = putih;
        mode = MODE_IKUTI;
        printf("KALIBRASI: nilai putih = %.0f. Posisi awal GPS (%.3f, %.3f). Mulai mengikuti garis.\n",
               putih, px, py);
      }

    } else {
      if (kecil < hitam) hitam = kecil;
      int terkalibrasi = ((putih - hitam) >= RENTANG_MIN);

      for (int i = 0; i < NUM_SENSOR; i++) {
        g[i] = gelap(nilai[i]);
        total += g[i];
        if (g[i] >= 0.7) jumlah_gelap++;
      }

      /* FINISH: berhenti jika posisi GPS dekat titik finish. */
      if (mode != MODE_BERHENTI && gps_ok &&
          jarak(px, py, FINISH_X, FINISH_Y) < FINISH_RADIUS) {
        mode = MODE_BERHENTI;
        printf("FINISH di (%.3f, %.3f). ROBOT BERHENTI.\n", px, py);
      }

      if (mode == MODE_BERHENTI) {
        kecepatan_kiri = 0.0;
        kecepatan_kanan = 0.0;

      } else if (mode == MODE_T_MUNDUR) {
        /* Jalur T: mundur dulu menjauhi palang. */
        langkah_mode++;
        kecepatan_kiri = -BACK_SPEED;
        kecepatan_kanan = -BACK_SPEED;
        if (jarak(px, py, acuan_x, acuan_y) >= T_MUNDUR_JARAK || langkah_mode >= T_BACK_STEPS) {
          mode = MODE_PUTAR;
          langkah_mode = 0;
          sudah_putih = 0;
          printf("JALUR T: mundur %.1f cm selesai, putar balik.\n",
                 100.0 * jarak(px, py, acuan_x, acuan_y));
        }

      } else if (mode == MODE_PUTAR) {
        /* Putar balik di tempat sampai sensor menemukan garis lagi (setelah meninggalkannya). */
        langkah_mode++;
        kecepatan_kiri = -UTURN_SPEED;
        kecepatan_kanan = UTURN_SPEED;
        if (total < LOST_LEVEL) sudah_putih = 1;

        if (sudah_putih && langkah_mode >= UTURN_MIN_STEPS && total >= FOUND_LEVEL && g[2] >= 0.5) {
          mode = MODE_IKUTI;
          error = error_lalu = error_halus = error_pid = 0.0;
          integral = 0.0;
          turunan_halus = 0.0;
          hitung_hilang = 0;
          hitung_palang = 0;
          langkah_palang = -100000;
          langkah_pulih = -100000;
          printf("PUTAR BALIK selesai. Lanjut mengikuti garis.\n");
        } else if (langkah_mode >= UTURN_MAX_STEPS) {
          mode = MODE_CARI;
          fase_cari = 0;
          langkah_mode = 0;
          printf("PUTAR BALIK: garis belum ketemu, mulai menyapu kiri-kanan.\n");
        }

      } else if (mode == MODE_LURUS) {
        /* Garis putus: maju lurus melewati celah. */
        langkah_mode++;

        if (total >= FOUND_LEVEL) {
          mode = MODE_IKUTI;
          error = error_lalu = error_halus = error_pid = 0.0;
          integral = 0.0;
          turunan_halus = 0.0;
          hitung_hilang = 0;
          printf("RECOVERY: celah garis putus terlewati. Lanjut mengikuti garis.\n");
        } else if (jarak(px, py, garis_x, garis_y) >= GAP_JARAK) {
          mode = MODE_MUNDUR;
          langkah_mode = 0;
          acuan_x = px;              /* titik mulai mundur */
          acuan_y = py;
          printf("RECOVERY: garis belum ketemu di depan, robot mundur.\n");
        } else {
          kecepatan_kiri = CREEP_SPEED;
          kecepatan_kanan = CREEP_SPEED;
        }

      } else if (mode == MODE_MUNDUR) {
        /* Recovery: mundur sampai garis terlihat lagi. */
        langkah_mode++;

        if (total >= FOUND_LEVEL) {
          mode = MODE_IKUTI;
          error = error_lalu = error_halus = error_pid = 0.0;
          integral = 0.0;
          turunan_halus = 0.0;
          hitung_hilang = 0;
          langkah_pulih = langkah;
          printf("RECOVERY: garis ditemukan saat mundur. Lanjut mengikuti garis.\n");
        } else if (jarak(px, py, acuan_x, acuan_y) >= MUNDUR_JARAK_MAKS || langkah_mode >= BACK_STEPS) {
          mode = MODE_CARI;
          fase_cari = 0;
          langkah_mode = 0;
          printf("RECOVERY: mundur %.0f cm, garis belum ketemu, mulai menyapu kiri-kanan.\n",
                 100.0 * jarak(px, py, acuan_x, acuan_y));
        } else {
          kecepatan_kiri = -BACK_SPEED;
          kecepatan_kanan = -BACK_SPEED;
        }

      } else if (mode == MODE_CARI) {
        /* Menyapu di tempat: arah_cari -> sebaliknya (2x lebih jauh) -> kembali ke tengah. */
        langkah_mode++;

        if (fase_cari < 2 && total >= FOUND_LEVEL) {
          mode = MODE_IKUTI;
          error = error_lalu = error_halus = error_pid = 0.0;
          integral = 0.0;
          turunan_halus = 0.0;
          hitung_hilang = 0;
          langkah_pulih = langkah;
          printf("RECOVERY: garis ditemukan saat menyapu. Lanjut mengikuti garis.\n");
        } else {
          int arah;
          int batas_langkah;
          if (fase_cari == 0) { arah = arah_cari;  batas_langkah = SWEEP_STEPS; }
          else if (fase_cari == 1) { arah = -arah_cari; batas_langkah = 2 * SWEEP_STEPS; }
          else { arah = arah_cari;  batas_langkah = SWEEP_STEPS; }

          kecepatan_kiri = -arah * SWEEP_SPEED;
          kecepatan_kanan = arah * SWEEP_SPEED;

          if (langkah_mode >= batas_langkah) {
            langkah_mode = 0;
            fase_cari++;
            if (fase_cari > 2) ujung = 1;   /* sapuan tidak menemukan apa-apa */
          }
        }

      } else if (!terkalibrasi) {
        /* Belum melihat garis hitam: maju pelan sambil mencari. */
        kecepatan_kiri = CREEP_SPEED;
        kecepatan_kanan = CREEP_SPEED;

      } else if (total < LOST_LEVEL) {
        /* Semua sensor putih: garis hilang. Maju pelan sebentar, lalu pilih penanganan. */
        hitung_hilang++;
        hitung_palang = 0;
        kecepatan_kiri = CREEP_SPEED;
        kecepatan_kanan = CREEP_SPEED;

        if (hitung_hilang >= HILANG_STEPS) {
          printf("GARIS HILANG (putih %.0f, hitam %.0f | %.0f %.0f %.0f %.0f %.0f)\n",
                 putih, hitam, nilai[0], nilai[1], nilai[2], nilai[3], nilai[4]);
          acuan_x = px;
          acuan_y = py;
          if (langkah - langkah_palang <= T_WINDOW) {
            /* baru saja melewati palang melintang lalu garis habis: jalur T */
            mode = MODE_T_MUNDUR;
            langkah_mode = 0;
            langkah_palang = -100000;
            printf("JALUR T terdeteksi: robot mundur.\n");
          } else if (langkah - langkah_pulih < PULIH_WINDOW) {
            /* hilang lagi sebentar setelah recovery mundur: ini ujung garis */
            ujung = 1;
          } else {
            mode = MODE_LURUS;
            langkah_mode = 0;
            arah_cari = (error_halus >= 0.0) ? 1 : -1;   /* sisi terakhir garis terlihat */
            printf("RECOVERY: garis putus, robot maju lurus melewati celah.\n");
          }
        }

      } else {
        hitung_hilang = 0;
        garis_x = px;
        garis_y = py;

        /* Palang melintang: minimal T_SENSOR_MIN sensor gelap bersamaan beberapa langkah. */
        if (jumlah_gelap >= T_SENSOR_MIN) {
          hitung_palang++;
          if (hitung_palang >= T_LANGKAH_MIN) langkah_palang = langkah;
        } else {
          hitung_palang = 0;
        }

        /* Posisi garis: +1 = garis di kiri, 0 = tengah, -1 = garis di kanan. */
        double jumlah = 0.0;
        for (int i = 0; i < NUM_SENSOR; i++)
          jumlah += g[i] * bobot[i];
        error = jumlah / total;
        error_pid = ALPHA_E * error + (1.0 - ALPHA_E) * error_pid;

        /* PID */
        integral += error_pid * dt;
        integral = batas(integral, -INTEGRAL_MAX, INTEGRAL_MAX);
        double turunan = (error_pid - error_lalu) / dt;
        turunan_halus = ALPHA_D * turunan + (1.0 - ALPHA_D) * turunan_halus;

        koreksi = KP * error_pid + KI * integral + KD * turunan_halus;
        error_lalu = error_pid;
        error_halus = 0.9 * error_halus + 0.1 * error;

        /* Error positif (garis di kiri) -> roda kiri melambat, roda kanan menambah. */
        kecepatan_kiri = BASE_SPEED - koreksi;
        kecepatan_kanan = BASE_SPEED + koreksi;
      }

      /* Ujung garis terdeteksi tapi bukan di titik finish (GPS): putar balik. */
      if (ujung) {
        mode = MODE_PUTAR;
        langkah_mode = 0;
        sudah_putih = 0;
        kecepatan_kiri = -UTURN_SPEED;
        kecepatan_kanan = UTURN_SPEED;
        printf("UJUNG GARIS di (%.3f, %.3f) bukan finish: putar balik.\n", px, py);
      }
    }

    kecepatan_kiri = batas(kecepatan_kiri, -MAX_SPEED, MAX_SPEED);
    kecepatan_kanan = batas(kecepatan_kanan, -MAX_SPEED, MAX_SPEED);

    wb_motor_set_velocity(motor_kiri, kecepatan_kiri);
    wb_motor_set_velocity(motor_kanan, kecepatan_kanan);

        /* Cetak status sekitar tiap 0,5 detik (dan tidak lagi saat sudah berhenti). */
    if (mode != MODE_BERHENTI && langkah % 16 == 0) {
      const char *label = "PID";
      if (mode == MODE_INIT) label = "INIT";
      else if (mode == MODE_LURUS) label = "LURUS";
      else if (mode == MODE_MUNDUR) label = "MUNDUR";
      else if (mode == MODE_CARI) label = "CARI";
      else if (mode == MODE_T_MUNDUR) label = "T-MUNDUR";
      else if (mode == MODE_PUTAR) label = "PUTAR";
      printf("%s | %.0f %.0f %.0f %.0f %.0f | tot %.2f | err %.2f | kor %.2f | L %.2f R %.2f\n",
             label, nilai[0], nilai[1], nilai[2], nilai[3], nilai[4],
             total, error, koreksi, kecepatan_kiri, kecepatan_kanan);
    }
  }

  wb_robot_cleanup();
  return 0;
}