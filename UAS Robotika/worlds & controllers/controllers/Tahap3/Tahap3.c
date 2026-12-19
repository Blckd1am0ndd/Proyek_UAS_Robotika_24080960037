/*
 * SONY GHANIM - TI-5D - 24080960037
 *
 * TAHAP 3: LINE FOLLOWING DENGAN PID - 5 SENSOR GARIS (v4: mundur + berhenti)
 * Webots R2025a - E-puck
 *
 * Sensor (dari kiri ke kanan): sen_ki2, sen_ki, sen_tengah, sen_ka, sen_ka2
 *
 * Alur:
 *  0. Di awal robot diam sebentar untuk mengukur nilai sensor di atas lantai PUTIH.
 *  1. Nilai tiap sensor diubah jadi "tingkat gelap" 0.0 (putih) sampai 1.0 (hitam).
 *  2. Posisi garis (error) dihitung dari kelima sensor, dihaluskan, lalu diolah PID
 *     untuk membedakan kecepatan roda kiri dan kanan.
 *  3. Jika garis hilang (semua sensor putih), robot MUNDUR untuk recovery:
 *     - Garis ketemu lagi   -> kembali mengikuti garis.
 *     - Tidak ketemu        -> menyapu kiri-kanan di tempat.
 *  4. Jika garis hilang LAGI tidak lama setelah recovery (robot maju, lalu hilang lagi
 *     di tempat yang sama) atau sapuan tidak menemukan apa-apa, berarti robot sudah
 *     di ujung garis FINISH -> robot BERHENTI.
 *  5. Saat berhenti, loop tetap berjalan dengan kecepatan roda 0 (MODE_BERHENTI),
 *     supaya perintah berhenti pasti diterapkan oleh Webots.
 *
 * Daftar fungsi:
 *  - median3()  : mengambil nilai tengah dari 3 angka (membuang lonjakan sesaat).
 *  - gelap()    : mengubah nilai mentah sensor menjadi tingkat gelap 0.0 - 1.0.
 *  - batas()    : membatasi suatu nilai agar tidak keluar dari rentang [lo, hi].
 *  - main()     : program utama (kalibrasi, PID, recovery, berhenti).
 */

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <stdio.h>
#include <math.h>

#define NUM_SENSOR 5

/* ---------- PARAMETER PID (tala dengan trial and error) ----------
 * Rumus PID yang dipakai (e = error posisi garis yang sudah dihaluskan):
 *
 *   P (Proporsional) = KP * e
 *       -> koreksi sebanding dengan seberapa jauh garis dari tengah.
 *          KP besar = respon cepat, tapi terlalu besar membuat robot goyang.
 *
 *   I (Integral)     = KI * (jumlah e * dt)
 *       -> mengakumulasi error dari waktu ke waktu, untuk menghilangkan
 *          error kecil yang menetap. Dibatasi oleh INTEGRAL_MAX (anti-windup).
 *
 *   D (Derivatif)    = KD * (e sekarang - e sebelumnya) / dt
 *       -> koreksi berdasarkan laju perubahan error, untuk meredam goyangan.
 *
 *   koreksi = P + I + D
 *   kecepatan kiri  = BASE_SPEED - koreksi
 *   kecepatan kanan = BASE_SPEED + koreksi
 */
#define KP 8.0              /* gain proporsional */
#define KI 0.0              /* gain integral */
#define KD 0.0              /* gain derivatif */
#define INTEGRAL_MAX 2.0    /* batas atas/bawah nilai integral (anti-windup) */
#define ALPHA_E 0.3         /* penghalus error (0..1), makin kecil makin halus, robot makin tidak goyang */
#define ALPHA_D 0.3         /* penghalus turunan (0..1), makin kecil makin halus */

/* ---------- KECEPATAN (satuan rad/s) ---------- */
#define BASE_SPEED 3.0      /* kecepatan dasar saat mengikuti garis */
#define MAX_SPEED 6.0       /* batas motor e-puck sekitar 6.28 rad/s */
#define CREEP_SPEED 2.0     /* maju pelan saat garis baru saja hilang */
#define BACK_SPEED 2.5      /* kecepatan mundur saat recovery */
#define SWEEP_SPEED 3.0     /* kecepatan menyapu saat mencari garis */

/* ---------- KALIBRASI & DETEKSI GARIS HILANG ---------- */
#define INIT_STEPS 12       /* langkah diam di awal untuk mengukur nilai putih */
#define INIT_SKIP 4         /* langkah pertama dibuang (sensor belum stabil) */
#define INIT_MAKS 40        /* jumlah maksimal sampel untuk median */
#define RENTANG_MIN 20.0    /* selisih putih-hitam minimal agar kalibrasi dianggap valid */
#define ZONA_MATI 0.25      /* 25% terang dianggap putih, 25% tergelap dianggap hitam (meredam noise) */
#define LOST_LEVEL 0.30     /* total gelap di bawah ini = semua sensor putih */
#define FOUND_LEVEL 0.50    /* total gelap di atas ini = garis ditemukan lagi */
#define HILANG_STEPS 6      /* langkah (x32 ms) putih berturut-turut sebelum recovery */
#define BACK_STEPS 20       /* lama maksimal mundur (sekitar 0,6 detik) */
#define SWEEP_STEPS 22      /* lama menyapu satu arah (sekitar 95 derajat) */
#define PULIH_WINDOW 40     /* hilang lagi dalam waktu ini (x32 ms) setelah recovery = ujung garis */

/* ---------- MODE KERJA ROBOT ---------- */
#define MODE_INIT 0         /* kalibrasi nilai putih di awal */
#define MODE_IKUTI 1        /* mengikuti garis dengan PID */
#define MODE_MUNDUR 2       /* recovery tahap 1: mundur mencari garis */
#define MODE_CARI 3         /* recovery tahap 2: menyapu kiri-kanan */
#define MODE_BERHENTI 4     /* robot berhenti (ujung garis finish) */

static double putih = 0.0;     /* nilai sensor di atas lantai putih (diukur di awal) */
static double hitam = 0.0;     /* nilai terkecil yang pernah terbaca (garis hitam) */

/* median3: mengembalikan nilai tengah dari tiga angka a, b, c.
   Dipakai agar lonjakan sesaat pada sensor tidak merusak kalibrasi. */
static double median3(double a, double b, double c) {
  double lo = a < b ? a : b;
  double hi = a < b ? b : a;
  double m = c < hi ? c : hi;
  return lo > m ? lo : m;
}

/* gelap: mengubah nilai mentah sensor menjadi "tingkat gelap".
   Hasil 0.0 = putih, 1.0 = hitam. Dihitung dari nilai putih & hitam hasil kalibrasi.
   Jika selisih putih-hitam belum cukup besar, hasilnya 0 (garis belum dianggap terlihat). */
static double gelap(double nilai) {
  double rentang = putih - hitam;
  if (rentang < RENTANG_MIN) return 0.0;
  double d = (putih - nilai) / rentang;                   /* 0 = putih ... 1 = hitam */
  d = (d - ZONA_MATI) / (1.0 - 2.0 * ZONA_MATI);          /* buang noise di dekat putih/hitam */
  if (d < 0.0) d = 0.0;
  if (d > 1.0) d = 1.0;
  return d;
}

/* batas: membatasi nilai x agar selalu berada di antara lo dan hi.
   Dipakai untuk membatasi integral dan kecepatan motor. */
static double batas(double x, double lo, double hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

int main(void) {
  wb_robot_init();

  int time_step = (int)wb_robot_get_basic_time_step();
  double dt = time_step / 1000.0;   /* selang waktu satu langkah (detik), dipakai di I dan D */

  const char *nama[NUM_SENSOR] = {"sen_ki2", "sen_ki", "sen_tengah", "sen_ka", "sen_ka2"};
  /* bobot posisi: kiri positif, kanan negatif */
  const double bobot[NUM_SENSOR] = {1.0, 0.5, 0.0, -0.5, -1.0};
  WbDeviceTag sensor[NUM_SENSOR];

  WbDeviceTag motor_kiri = wb_robot_get_device("left wheel motor");
  WbDeviceTag motor_kanan = wb_robot_get_device("right wheel motor");

  /* Cek semua motor dan sensor ditemukan; jika tidak, program berhenti dengan pesan error. */
  int ada_error = (motor_kiri == 0 || motor_kanan == 0);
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

  /* Motor dikendalikan dengan kecepatan (bukan posisi), awalnya diam. */
  wb_motor_set_position(motor_kiri, INFINITY);
  wb_motor_set_position(motor_kanan, INFINITY);
  wb_motor_set_velocity(motor_kiri, 0.0);
  wb_motor_set_velocity(motor_kanan, 0.0);

  /* ---------- Variabel status ---------- */
  int mode = MODE_INIT;
  int langkah = 0;               /* nomor langkah simulasi */
  double error = 0.0;            /* posisi garis mentah */
  double error_lalu = 0.0;       /* error_pid langkah sebelumnya (untuk suku D) */
  double error_halus = 0.0;      /* rata-rata error lambat, untuk mengetahui sisi terakhir garis terlihat */
  double error_pid = 0.0;        /* error yang sudah dihaluskan, masukan PID */
  double integral = 0.0;         /* akumulasi error (suku I) */
  double turunan_halus = 0.0;    /* turunan error yang sudah dihaluskan (suku D) */
  int hitung_hilang = 0;         /* penghitung langkah berturut-turut garis tidak terlihat */
  int fase_cari = 0;             /* tahap menyapu: 0 = arah awal, 1 = arah sebaliknya, 2 = kembali ke tengah */
  int langkah_mode = 0;          /* lama berada di mode MUNDUR / CARI */
  int arah_cari = 1;             /* +1 = menyapu ke kiri dulu, -1 = ke kanan dulu */
  int langkah_pulih = -100000;   /* langkah saat terakhir kali recovery berhasil */
  double sampel_awal[INIT_MAKS];
  int cacah_awal = 0;
  double riwayat[NUM_SENSOR][3] = {{0}};   /* 3 pembacaan terakhir tiap sensor (untuk median) */
  double terakhir_valid[NUM_SENSOR] = {0}; /* pembacaan valid terakhir tiap sensor */

  printf("Controller line following PID v4 (5 sensor, mundur + berhenti) berjalan.\n");

  /* ---------- Variabel waktu tempuh ---------- */
  double waktu_mulai = 0.0;
  double waktu_selesai = 0.0;
  double waktu_tempuh = 0.0;
  int timer_dimulai = 0;
  int timer_selesai = 0;

  /* ================= LOOP UTAMA (dijalankan tiap langkah simulasi) ================= */
  while (wb_robot_step(time_step) != -1) {
    langkah++;

    double nilai[NUM_SENSOR];      /* pembacaan langsung, dipakai untuk kendali */
    double nilai_med[NUM_SENSOR];  /* median 3 pembacaan, dipakai untuk kalibrasi */
    double g[NUM_SENSOR];          /* tingkat gelap tiap sensor (0..1) */
    double total = 0.0;            /* jumlah tingkat gelap kelima sensor (0..5) */
    double kecil = 1e9;            /* nilai sensor terkecil pada langkah ini (kandidat "hitam") */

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

    double kecepatan_kiri = 0.0;
    double kecepatan_kanan = 0.0;
    double koreksi = 0.0;          /* hasil PID: P + I + D */

    if (mode == MODE_INIT) {
      /* ---- KALIBRASI: diam dan ukur nilai sensor di atas lantai putih. ---- */
      if (langkah > INIT_SKIP) {
        for (int i = 0; i < NUM_SENSOR; i++)
          if (cacah_awal < INIT_MAKS) sampel_awal[cacah_awal++] = nilai_med[i];
      }
      if (langkah >= INIT_STEPS && cacah_awal > 0) {
        /* putih = median semua sampel (tahan terhadap lonjakan); sampel diurutkan dulu */
        for (int a = 1; a < cacah_awal; a++) {
          double x = sampel_awal[a];
          int b = a - 1;
          while (b >= 0 && sampel_awal[b] > x) { sampel_awal[b + 1] = sampel_awal[b]; b--; }
          sampel_awal[b + 1] = x;
        }
        putih = sampel_awal[cacah_awal / 2];
        hitam = putih;
        mode = MODE_IKUTI;

        /* Memulai pencatatan waktu tempuh setelah kalibrasi selesai. */
        waktu_mulai = wb_robot_get_time();
        timer_dimulai = 1;

        printf("KALIBRASI: nilai putih = %.0f. Mulai mengikuti garis.\n", putih);
        printf("TIMER DIMULAI!\n");
      }

    } else {
      /* Nilai "hitam" diperbarui terus: nilai terkecil yang pernah terbaca. */
      if (kecil < hitam) hitam = kecil;
      int terkalibrasi = ((putih - hitam) >= RENTANG_MIN);

      /* Ubah nilai mentah tiap sensor jadi tingkat gelap, lalu jumlahkan. */
      for (int i = 0; i < NUM_SENSOR; i++) {
        g[i] = gelap(nilai[i]);
        total += g[i];
      }

      if (mode == MODE_BERHENTI) {
        /* ---- BERHENTI: roda diam, loop tetap jalan agar perintah diterapkan. ---- */
        kecepatan_kiri = 0.0;
        kecepatan_kanan = 0.0;

      } else if (mode == MODE_MUNDUR) {
        /* ---- RECOVERY tahap 1: mundur sampai garis terlihat lagi. ---- */
        langkah_mode++;

        if (total >= FOUND_LEVEL) {
          /* Garis ketemu: reset semua variabel PID lalu kembali mengikuti garis. */
          mode = MODE_IKUTI;
          error = error_lalu = error_halus = error_pid = 0.0;
          integral = 0.0;
          turunan_halus = 0.0;
          hitung_hilang = 0;
          langkah_pulih = langkah;
          printf("RECOVERY: garis ditemukan saat mundur. Lanjut mengikuti garis.\n");
        } else if (langkah_mode >= BACK_STEPS) {
          /* Mundur sudah cukup lama tapi garis belum ketemu: lanjut menyapu. */
          mode = MODE_CARI;
          fase_cari = 0;
          langkah_mode = 0;
          printf("RECOVERY: garis belum ketemu, mulai menyapu kiri-kanan.\n");
        } else {
          kecepatan_kiri = -BACK_SPEED;
          kecepatan_kanan = -BACK_SPEED;
        }

      } else if (mode == MODE_CARI) {
        /* ---- RECOVERY tahap 2: menyapu di tempat. ----
           Urutan: arah_cari -> sebaliknya (2x lebih jauh) -> kembali ke tengah. */
        langkah_mode++;

        if (fase_cari < 2 && total >= FOUND_LEVEL) {
          /* Garis ketemu saat menyapu: reset PID lalu kembali mengikuti garis. */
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

          /* Berputar di tempat: roda kiri dan kanan berlawanan arah. */
          kecepatan_kiri = -arah * SWEEP_SPEED;
          kecepatan_kanan = arah * SWEEP_SPEED;

          if (langkah_mode >= batas_langkah) {
            langkah_mode = 0;
            fase_cari++;
            if (fase_cari > 2) {
              /* Semua sapuan selesai dan garis tidak ditemukan: anggap sudah di ujung finish. */
              mode = MODE_BERHENTI;
              kecepatan_kiri = 0.0;
              kecepatan_kanan = 0.0;
              printf("UJUNG GARIS FINISH (garis tidak ditemukan lagi). ROBOT BERHENTI.\n");
            }
          }
        }

      } else if (!terkalibrasi) {
        /* Belum melihat garis hitam: maju pelan sambil mencari. */
        kecepatan_kiri = CREEP_SPEED;
        kecepatan_kanan = CREEP_SPEED;

      } else if (total < LOST_LEVEL) {
        /* ---- GARIS HILANG: semua sensor putih. Maju pelan sebentar, lalu recovery. ---- */
        hitung_hilang++;
        kecepatan_kiri = CREEP_SPEED;
        kecepatan_kanan = CREEP_SPEED;

        if (hitung_hilang >= HILANG_STEPS) {
          printf("GARIS HILANG (putih %.0f, hitam %.0f | %.0f %.0f %.0f %.0f %.0f)\n",
                 putih, hitam, nilai[0], nilai[1], nilai[2], nilai[3], nilai[4]);
          if (langkah - langkah_pulih < PULIH_WINDOW) {
            /* hilang lagi sebentar setelah recovery: ini ujung garis */
            mode = MODE_BERHENTI;
            kecepatan_kiri = 0.0;
            kecepatan_kanan = 0.0;
            printf("UJUNG GARIS FINISH. ROBOT BERHENTI.\n");
          } else {
            /* Pertama kali hilang: mulai recovery dengan mundur. */
            mode = MODE_MUNDUR;
            langkah_mode = 0;
            arah_cari = (error_halus >= 0.0) ? 1 : -1;   /* sisi terakhir garis terlihat */
            printf("RECOVERY: robot mundur.\n");
          }
        }

      } else {
        /* ---- MODE IKUTI GARIS (PID) ---- */
        hitung_hilang = 0;

        /* Posisi garis: rata-rata berbobot dari tingkat gelap tiap sensor.
           +1 = garis di kiri, 0 = tengah, -1 = garis di kanan.
           error = (jumlah g[i] * bobot[i]) / (jumlah g[i]) */
        double jumlah = 0.0;
        for (int i = 0; i < NUM_SENSOR; i++)
          jumlah += g[i] * bobot[i];
        error = jumlah / total;
        /* Penghalus (low-pass filter): error_pid = a*error + (1-a)*error_pid_lama */
        error_pid = ALPHA_E * error + (1.0 - ALPHA_E) * error_pid;

        /* Suku I: integral += e * dt, lalu dibatasi (anti-windup). */
        integral += error_pid * dt;
        integral = batas(integral, -INTEGRAL_MAX, INTEGRAL_MAX);
        /* Suku D: turunan = (e sekarang - e lalu) / dt, lalu dihaluskan. */
        double turunan = (error_pid - error_lalu) / dt;
        turunan_halus = ALPHA_D * turunan + (1.0 - ALPHA_D) * turunan_halus;

        /* koreksi = P + I + D
             P = KP * error_pid
             I = KI * integral
             D = KD * turunan_halus */
        koreksi = KP * error_pid + KI * integral + KD * turunan_halus;
        error_lalu = error_pid;
        error_halus = 0.9 * error_halus + 0.1 * error;   /* ingatan sisi terakhir garis terlihat */

        /* Error positif (garis di kiri) -> roda kiri melambat, roda kanan menambah. */
        kecepatan_kiri = BASE_SPEED - koreksi;
        kecepatan_kanan = BASE_SPEED + koreksi;
      }
    }

    /* ---------- PENCATATAN WAKTU TEMPUH ---------- */

    if (mode == MODE_BERHENTI && timer_dimulai && !timer_selesai) {

    waktu_selesai = wb_robot_get_time();
    waktu_tempuh = waktu_selesai - waktu_mulai;

    printf("\n");
    printf("========================================\n");
    printf("          ROBOT MENCAPAI FINISH         \n");
    printf("========================================\n");
    printf("Waktu mulai  : %.2f detik\n", waktu_mulai);
    printf("Waktu selesai: %.2f detik\n", waktu_selesai);
    printf("WAKTU TEMPUH : %.2f detik\n", waktu_tempuh);
    printf("========================================\n");

    timer_selesai = 1;
    }

    /* Batasi kecepatan agar tidak melebihi kemampuan motor, lalu kirim ke motor. */
    kecepatan_kiri = batas(kecepatan_kiri, -MAX_SPEED, MAX_SPEED);
    kecepatan_kanan = batas(kecepatan_kanan, -MAX_SPEED, MAX_SPEED);

    wb_motor_set_velocity(motor_kiri, kecepatan_kiri);
    wb_motor_set_velocity(motor_kanan, kecepatan_kanan);

    /* Cetak status sekitar tiap 0,5 detik (dan tidak lagi saat sudah berhenti).
       ki2..ka2 = nilai mentah sensor, tot = total gelap, err = posisi garis,
       L / R = kecepatan roda kiri / kanan. */
    if (mode != MODE_BERHENTI && langkah % 16 == 0) {
      const char *label = "PID";
      if (mode == MODE_INIT) label = "INIT";
      else if (mode == MODE_MUNDUR) label = "MUNDUR";
      else if (mode == MODE_CARI) label = "CARI";
      printf("%s | ki2 %.0f  ki %.0f  tgh %.0f  ka %.0f  ka2 %.0f | tot %.2f | err %.2f | L %.2f R %.2f\n",
       label, nilai[0], nilai[1], nilai[2], nilai[3], nilai[4],
       total, error, kecepatan_kiri, kecepatan_kanan);
    }
  }

  wb_robot_cleanup();
  return 0;
}