/*
 * ======================================================================
 *  IDENTITAS PROGRAM
 * ======================================================================
 *  Nama program : Tahap1.c  (controller "Tahap1")
 *  Judul        : Navigasi menuju tujuan dengan penghindar rintangan
 *  Pembuat      : SONY GHANIM
 *  NIM / Kelas  : 24080960037 / TI-5D
 *  Versi        : 2.0 (menuju tujuan, bukan jalan bebas)
 *  Tanggal      : 19 Desember 2026
 *  Platform     : Webots R2025a, bahasa C
 *  Robot        : E-puck (world: Tahap1.wbt)
 *
 *  Tujuan:
 *    Robot berjalan KE TUJUAN (area hijau di (0.9, 0)) sambil menghindari
 *    rintangan dan menjaga jarak aman dari rintangan.
 *
 *  Perangkat yang dipakai:
 *    Sensor jarak "sen_ki"          depan-kiri  (jangkauan 15 cm)
 *    Sensor jarak "sen_tengah"      depan       (jangkauan 15 cm)
 *    Sensor jarak "sen_ka"          depan-kanan (jangkauan 15 cm)
 *    Sensor putaran "left wheel sensor", "right wheel sensor" (odometri)
 *    Motor "left wheel motor", "right wheel motor"            (penggerak)
 *
 *  Nilai sensor jarak: MAKIN BESAR = MAKIN DEKAT
 *    0 cm -> 1000 | 5 cm -> ~667 | 10 cm -> ~333 | 15 cm -> 0
 *
 *  Posisi robot dihitung sendiri dari putaran roda (odometri), dimulai dari
 *  posisi awal di world (-0.34, 0) menghadap sumbu +x.
 *
 *  Mode kendali:
 *    GOAL    : hadap tujuan lalu maju. Melambat saat dekat rintangan.
 *    TURN    : rintangan terlalu dekat di depan -> (berhenti sebentar) lalu
 *              putar di tempat menjauhi rintangan.
 *    FOLLOW  : susuri tepi rintangan dengan jarak TETAP (tidak terlalu dekat,
 *              tidak terlalu jauh) sampai arah ke tujuan kembali bebas.
 *    ARRIVED : sudah sampai tujuan -> berhenti.
 *    Anti-terjebak: berputar/menyusuri terlalu lama -> mundur, ganti arah.
 *
 *  Daftar kelompok kendali program:
 *    1. Pustaka (include)
 *    2. Parameter dan konstanta yang bisa disetel
 *    3. Definisi tipe dan variabel global
 *    4. Fungsi bantu
 *    5. Program utama
 *       5.1 Inisialisasi sensor dan motor
 *       5.2 Inisialisasi variabel odometri
 *       5.3 Loop kendali utama
 *           A. Odometri (hitung posisi robot)
 *           B. Pembacaan sensor jarak
 *           C. Arah dan jarak ke tujuan
 *           D. Pengambilan keputusan per mode
 *           E. Keluaran kecepatan ke motor
 *       5.4 Penutup program
 * ======================================================================
 */

/* ======================================================================
 *  1. PUSTAKA
 * ====================================================================== */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <webots/distance_sensor.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>

/* ======================================================================
 *  2. PARAMETER DAN KONSTANTA YANG BISA DISETEL
 * ====================================================================== */

/* ===================== PARAMETER YANG BISA DISETEL ===================== */
/* --- Posisi (meter) sesuai world --- */
#define START_X -0.34
#define START_Y 0.0
#define START_THETA 0.0     /* arah hadap awal (rad), 0 = menghadap +x            */
#define GOAL_X 0.9
#define GOAL_Y 0.0
#define GOAL_RADIUS 0.06    /* dianggap sampai jika jarak ke tujuan < ini         */

/* --- Dimensi e-puck (meter) --- */
#define WHEEL_R 0.0205
#define AXLE 0.052

/* --- Kecepatan (rad/s) --- */
#define MAX_SPEED 6.28
#define BASE_SPEED 4.0      /* kecepatan menuju tujuan                            */
#define MIN_SPEED 2.0       /* kecepatan paling pelan saat mendekati rintangan    */
#define FOLLOW_SPEED 3.0    /* kecepatan saat menyusuri rintangan                 */
#define TURN_SPEED 3.0      /* kecepatan berputar di tempat                       */
#define BACK_SPEED 2.5      /* kecepatan mundur                                   */

/* --- Ambang sensor (0..1000, makin besar makin dekat) --- */
#define SLOW_TH 100.0       /* mulai melambat (~13,5 cm)                          */
#define SIDE_TH 250.0       /* dorongan menjauh saat menuju tujuan (~11 cm)       */
#define FRONT_TH 280.0      /* rintangan di depan -> mulai putar (~10,8 cm)       */
#define FRONT_CLEAR 200.0   /* depan dianggap bebas lagi (~12 cm)                 */
#define DANGER_TH 450.0     /* terlalu dekat -> berhenti sementara (~8,3 cm)      */
#define TIE_MARGIN 40.0     /* selisih kiri-kanan di bawah ini dianggap seimbang  */

/* --- Jarak aman saat menyusuri rintangan --- */
#define WALL_TARGET 250.0   /* nilai sensor sisi yang dijaga (~11 cm dari pusat)  */
#define K_WALL 0.010        /* kuat koreksi jarak (makin besar makin tegas)       */
#define MAX_WALL_STEER 1.6  /* batas koreksi belok saat menyusuri                 */

/* --- Menuju tujuan --- */
#define K_GOAL 1.5          /* kuat belok ke arah tujuan                          */
#define MAX_GOAL_STEER 1.5  /* batas belok menuju tujuan                          */
#define SPIN_ANGLE 1.2      /* selisih arah > ini (~70 derajat) -> putar di tempat */
#define STEER_GAIN 0.004    /* belok halus menjauhi rintangan di sisi             */

/* --- Keluar dari mode FOLLOW kembali ke GOAL --- */
#define SIDE_CLEAR 150.0    /* sisi arah tujuan dianggap bebas                    */
#define EXIT_ANGLE 1.2      /* arah tujuan harus kurang dari ini (rad)            */
#define MIN_FOLLOW_TIME 0.8 /* minimal menyusuri sebelum boleh keluar (detik)     */

/* --- Waktu (detik) --- */
#define MIN_TURN_TIME 0.4   /* waktu minimum berputar                             */
#define EXTRA_TURN 0.15     /* putar sedikit lagi setelah depan bebas             */
#define STOP_TIME 0.4       /* lama berhenti sementara                            */
#define STUCK_TIME 3.0      /* berputar lebih lama dari ini = terjebak            */
#define FOLLOW_MAX 25.0     /* menyusuri lebih lama dari ini = terjebak           */
#define BACK_TIME 0.6       /* lama mundur saat terjebak                          */

#define DEBUG 0             /* ganti ke 1 untuk cetak status tiap ~0.5 detik      */
/* ======================================================================= */

/* ======================================================================
 *  3. DEFINISI TIPE DAN VARIABEL GLOBAL
 * ====================================================================== */

/* indeks array sensor */
#define NUM_SENSORS 3
#define KI 0
#define TENGAH 1
#define KA 2

/* mode kendali robot */
typedef enum { M_GOAL, M_TURN, M_FOLLOW, M_ARRIVED } Mode;

/* nama device sesuai world */
static const char *nama_sensor[NUM_SENSORS] = {"sen_ki", "sen_tengah", "sen_ka"};
static WbDeviceTag sensor[NUM_SENSORS];
static WbDeviceTag left_motor, right_motor, left_enc, right_enc;
static double last_valid[NUM_SENSORS];   /* nilai sensor valid terakhir */

/* status kontrol */
static Mode mode = M_GOAL;
static int turn_dir = 1;       /* +1 = putar kiri, -1 = putar kanan                  */
static int wall_side = 1;      /* +1 = rintangan di kiri, -1 = rintangan di kanan    */
static double mode_start = 0.0;   /* waktu mode saat ini dimulai          */
static double stop_until = 0.0;   /* berhenti sementara sampai waktu ini  */
static double back_until = 0.0;   /* mundur sampai waktu ini              */
static double clear_time = -1.0;  /* waktu depan pertama kali bebas       */

/* ======================================================================
 *  4. FUNGSI BANTU
 * ====================================================================== */

/* Nilai terbesar dari dua / tiga bilangan. */
static double max2(double a, double b) { return a > b ? a : b; }
static double max3(double a, double b, double c) { return max2(a, max2(b, c)); }

/* Batasi nilai v ke rentang -lim .. +lim. */
static double clamp(double v, double lim) {
  if (v > lim) return lim;
  if (v < -lim) return -lim;
  return v;
}

/* Ubah sudut ke rentang -pi .. +pi supaya selisih arah selalu yang terpendek. */
static double norm_angle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

/* Baca sensor ke-i. Jika tidak valid (NaN / negatif), pakai nilai valid terakhir. */
static double baca(int i) {
  double x = wb_distance_sensor_get_value(sensor[i]);
  if (isnan(x) || x < 0.0) return last_valid[i];
  last_valid[i] = x;
  return x;
}

/* Mulai berputar di tempat. arah: +1 kiri, -1 kanan. Rintangan ada di sisi sebaliknya. */
static void mulai_putar(int arah, double t0, int berhenti) {
  mode = M_TURN;
  turn_dir = arah;
  wall_side = -arah;
  mode_start = t0;
  clear_time = -1.0;
  stop_until = berhenti ? t0 + STOP_TIME : 0.0;
}

/* ======================================================================
 *  5. PROGRAM UTAMA
 * ====================================================================== */
int main(void) {
  wb_robot_init();
  const int time_step = (int)wb_robot_get_basic_time_step();

  /* ------------------------------------------------------------------
   *  5.1 Inisialisasi sensor dan motor
   * ------------------------------------------------------------------ */
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensor[i] = wb_robot_get_device(nama_sensor[i]);
    if (sensor[i] == 0) {
      printf("ERROR: sensor %s tidak ditemukan. Periksa nama device di world.\n", nama_sensor[i]);
      wb_robot_cleanup();
      return EXIT_FAILURE;
    }
    wb_distance_sensor_enable(sensor[i], time_step);
    last_valid[i] = 0.0;
  }

  left_motor = wb_robot_get_device("left wheel motor");
  right_motor = wb_robot_get_device("right wheel motor");
  left_enc = wb_robot_get_device("left wheel sensor");
  right_enc = wb_robot_get_device("right wheel sensor");
  if (left_motor == 0 || right_motor == 0 || left_enc == 0 || right_enc == 0) {
    printf("ERROR: motor / sensor roda tidak ditemukan.\n");
    wb_robot_cleanup();
    return EXIT_FAILURE;
  }
  wb_position_sensor_enable(left_enc, time_step);
  wb_position_sensor_enable(right_enc, time_step);
  /* posisi INFINITY = motor dikendalikan lewat kecepatan, bukan posisi */
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  /* ------------------------------------------------------------------
   *  5.2 Inisialisasi variabel odometri
   * ------------------------------------------------------------------ */
  /* odometri */
  double x = START_X, y = START_Y, th = START_THETA;
  double prev_l = 0.0, prev_r = 0.0;
  int odo_ready = 0;

#if DEBUG
  int debug_counter = 0;
#endif

  printf("Controller menuju tujuan (%.2f, %.2f) berjalan.\n", GOAL_X, GOAL_Y);

  /* ------------------------------------------------------------------
   *  5.3 Loop kendali utama (dijalankan tiap time step simulasi)
   * ------------------------------------------------------------------ */
  while (wb_robot_step(time_step) != -1) {
    /* ---------- A. Odometri: perbarui posisi dari putaran roda ---------- */
    double pl = wb_position_sensor_get_value(left_enc);
    double pr = wb_position_sensor_get_value(right_enc);
    if (!isnan(pl) && !isnan(pr)) {
      if (!odo_ready) {
        prev_l = pl;
        prev_r = pr;
        odo_ready = 1;
      }
      /* jarak tempuh tiap roda = selisih sudut putar (rad) x jari-jari roda */
      double dl = (pl - prev_l) * WHEEL_R;
      double dr = (pr - prev_r) * WHEEL_R;
      prev_l = pl;
      prev_r = pr;
      /* ds = jarak tempuh pusat robot (rata-rata kedua roda)             */
      double ds = (dl + dr) / 2.0;
      /* dth = perubahan arah hadap (roda kanan lebih jauh -> belok kiri) */
      double dth = (dr - dl) / AXLE;
      /* posisi baru dihitung memakai arah tengah-tengah selama bergerak  */
      x += ds * cos(th + dth / 2.0);
      y += ds * sin(th + dth / 2.0);
      th = norm_angle(th + dth);
    }

    /* ---------- B. Baca sensor jarak ---------- */
    double kiri = baca(KI);
    double depan = baca(TENGAH);
    double kanan = baca(KA);
    double terdekat = max3(kiri, depan, kanan);
    double now = wb_robot_get_time();

    /* ---------- C. Arah dan jarak ke tujuan ---------- */
    double dx = GOAL_X - x, dy = GOAL_Y - y;
    double jarak_tujuan = sqrt(dx * dx + dy * dy);
    /* e = sudut ke tujuan dikurangi arah hadap robot (+ = tujuan ada di kiri) */
    double e = norm_angle(atan2(dy, dx) - th);   /* + = tujuan ada di kiri */

    if (mode != M_ARRIVED && jarak_tujuan < GOAL_RADIUS) {
      mode = M_ARRIVED;
      printf("SAMPAI di tujuan. Posisi (%.2f, %.2f)\n", x, y);
    }

    /* ---------- D. Pengambilan keputusan per mode ---------- */
    /* left_speed / right_speed = kecepatan roda (rad/s). Belok kiri = roda kanan lebih cepat. */
    double left_speed = 0.0, right_speed = 0.0;

    if (mode == M_ARRIVED) {
      /* --- D1. ARRIVED: berhenti di tujuan --- */
      left_speed = 0.0;
      right_speed = 0.0;

    } else if (now < back_until) {
      /* --- D2. Mundur untuk pemulihan --- */
      left_speed = -BACK_SPEED;
      right_speed = -BACK_SPEED;

    } else if (mode == M_GOAL) {
      /* --- D3. GOAL: menuju tujuan --- */
      if (terdekat > FRONT_TH) {
        /* rintangan dekat: putar ke sisi yang lebih lega; jika seimbang, ke sisi tujuan */
        int arah;
        if (fabs(kanan - kiri) > TIE_MARGIN)
          arah = (kanan > kiri) ? 1 : -1;
        else
          arah = (e >= 0.0) ? 1 : -1;
        mulai_putar(arah, now, depan > DANGER_TH);
        left_speed = 0.0;
        right_speed = 0.0;
      } else if (fabs(e) > SPIN_ANGLE) {
        /* arah tujuan jauh melenceng: putar di tempat menghadap tujuan */
        int s = (e > 0.0) ? 1 : -1;
        left_speed = -s * TURN_SPEED;
        right_speed = s * TURN_SPEED;
      } else {
        /* kecepatan dasar turun sedikit jika arah ke tujuan masih melenceng */
        double base = BASE_SPEED * (1.0 - 0.5 * fabs(e) / SPIN_ANGLE);
        if (terdekat > SLOW_TH) {
          /* ratio 0..1 = seberapa dekat rintangan; makin dekat makin pelan */
          double ratio = (terdekat - SLOW_TH) / (FRONT_TH - SLOW_TH);
          if (ratio > 1.0) ratio = 1.0;
          double v_pelan = base - ratio * (BASE_SPEED - MIN_SPEED);
          if (v_pelan < MIN_SPEED) v_pelan = MIN_SPEED;
          base = v_pelan;
        }
        /* dorongan menjauh dari rintangan di sisi (hanya jika sensor melewati SIDE_TH) */
        double r = kanan - SIDE_TH;
        double l = kiri - SIDE_TH;
        if (r < 0) r = 0;
        if (l < 0) l = 0;
        /* steer: belok proporsional ke tujuan + dorongan menjauhi rintangan sisi */
        double steer = clamp(K_GOAL * e, MAX_GOAL_STEER) + (r - l) * STEER_GAIN;
        left_speed = base - steer;
        right_speed = base + steer;
      }

    } else if (mode == M_TURN) {
      /* --- D4. TURN: putar di tempat menjauhi rintangan --- */
      if ((now - mode_start) > STUCK_TIME) {
        back_until = now + BACK_TIME;
        mulai_putar(-turn_dir, back_until, 0);
        printf("TERJEBAK (putar): mundur lalu ganti arah.\n");
      } else if (now < stop_until) {
        left_speed = 0.0;
        right_speed = 0.0;
      } else {
        left_speed = -turn_dir * TURN_SPEED;
        right_speed = turn_dir * TURN_SPEED;
        double t0 = max2(mode_start, stop_until);
        if ((now - t0) > MIN_TURN_TIME && terdekat < FRONT_CLEAR) {
          if (clear_time < 0.0) clear_time = now;
          if ((now - clear_time) >= EXTRA_TURN) {
            mode = M_FOLLOW;
            mode_start = now;
          }
        } else {
          clear_time = -1.0;
        }
      }

    } else { /* M_FOLLOW */
      /* --- D5. FOLLOW: susuri rintangan dengan jarak tetap --- */
      double s_wall = (wall_side > 0) ? kiri : kanan;     /* sensor sisi rintangan  */
      double s_lawan = (wall_side > 0) ? kanan : kiri;    /* sensor sisi seberang   */
      double s_goal = (e >= 0.0) ? kiri : kanan;          /* sensor sisi tujuan     */
      double depan_blok = max2(depan, s_lawan);

      if (depan_blok > FRONT_TH) {
        /* sudut / rintangan di depan: putar menjauhi rintangan lagi */
        mulai_putar(-wall_side, now, depan > DANGER_TH);
        left_speed = 0.0;
        right_speed = 0.0;
      } else if ((now - mode_start) > FOLLOW_MAX) {
        /* terlalu lama menyusuri: mundur, lalu susuri dari sisi sebaliknya */
        back_until = now + BACK_TIME;
        mulai_putar(wall_side, back_until, 0);
        printf("TERJEBAK (susur): mundur lalu ganti sisi.\n");
      } else if ((now - mode_start) > MIN_FOLLOW_TIME && depan < FRONT_CLEAR &&
                 s_goal < SIDE_CLEAR && fabs(e) < EXIT_ANGLE) {
        /* arah tujuan sudah bebas: kembali menuju tujuan */
        mode = M_GOAL;
        left_speed = 0.0;
        right_speed = 0.0;
      } else {
        /* jaga jarak: terlalu dekat -> menjauh, terlalu jauh -> mendekat */
        /* kontrol proporsional: selisih sensor sisi terhadap WALL_TARGET menentukan belokan */
        double steer = -wall_side * K_WALL * (s_wall - WALL_TARGET);
        steer = clamp(steer, MAX_WALL_STEER);
        double base = FOLLOW_SPEED;
        if (depan > SLOW_TH) {
          double ratio = (depan - SLOW_TH) / (FRONT_TH - SLOW_TH);
          if (ratio > 1.0) ratio = 1.0;
          base = FOLLOW_SPEED - ratio * (FOLLOW_SPEED - MIN_SPEED);
        }
        left_speed = base - steer;
        right_speed = base + steer;
      }
    }

    /* ---------- E. Keluaran: kirim kecepatan ke motor (dibatasi MAX_SPEED) ---------- */
    wb_motor_set_velocity(left_motor, clamp(left_speed, MAX_SPEED));
    wb_motor_set_velocity(right_motor, clamp(right_speed, MAX_SPEED));

#if DEBUG
    if (++debug_counter % 16 == 0)
      printf("pos=(%.2f,%.2f) th=%.2f mode=%d jarak=%.2f e=%.2f kiri=%.0f depan=%.0f kanan=%.0f\n",
             x, y, th, mode, jarak_tujuan, e, kiri, depan, kanan);
#endif
  }

  /* ------------------------------------------------------------------
   *  5.4 Penutup program
   * ------------------------------------------------------------------ */
  wb_robot_cleanup();
  return EXIT_SUCCESS;
}