/*
 * ======================================================================
 *  IDENTITAS PROGRAM
 * ======================================================================
 *  Nama program : Tahap2.c (controller "Tahap2")
 *  Judul        : Line Following Non-PID + Putar Balik + Berhenti di Finish
 *  Pembuat      : SONY GHANIM
 *  NIM / Kelas  : 24080960037 / TI-5D
 *  Versi        : 2.0
 *  Tanggal      : 19 Desember 2026
 *  Platform     : Webots R2025a, bahasa C
 *  Robot        : E-puck
 *
 *  Tujuan:
 *    Mengendalikan robot agar dapat mengikuti garis tanpa menggunakan
 *    kontroler PID, melakukan putar balik ketika mencapai ujung garis,
 *    menemukan garis kembali, dan berhenti pada titik finish.
 *
 *  Perangkat yang digunakan:
 *    Sensor jarak "sen_ki"       : Sensor sisi kiri
 *    Sensor jarak "sen_tengah"   : Sensor tengah
 *    Sensor jarak "sen_ka"       : Sensor sisi kanan
 *    Motor "left wheel motor"    : Penggerak roda kiri
 *    Motor "right wheel motor"   : Penggerak roda kanan
 *
 *  Metode pengendalian:
 *    MODE_IKUTI : Mengikuti garis menggunakan percabangan if-else.
 *    MODE_PUTAR : Berputar di tempat sampai sensor tengah menemukan garis.
 *
 *  Daftar kelompok kendali program:
 *    1. Pustaka (include)
 *    2. Parameter dan konstanta yang bisa disetel
 *    3. Definisi mode kendali
 *    4. Program utama
 *       4.1 Inisialisasi Webots dan time step
 *       4.2 Inisialisasi sensor dan motor
 *       4.3 Inisialisasi variabel kendali
 *       4.4 Loop kendali utama
 *           A. Pembacaan nilai sensor
 *           B. Penentuan kondisi warna garis
 *           C. Pengendalian mode putar balik
 *           D. Pengendalian line following
 *           E. Deteksi ujung garis dan finish
 *           F. Pengaturan kecepatan motor
 *       4.5 Penutup program
 * ======================================================================
 */


/* ======================================================================
 *  1. PUSTAKA (INCLUDE)
 * ====================================================================== */

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <stdio.h>
#include <math.h>


/* ======================================================================
 *  2. PARAMETER DAN KONSTANTA YANG BISA DISETEL
 * ====================================================================== */

/* Nilai awal kalibrasi sensor. */
#define THRESHOLD 500.0

/* Kecepatan dasar robot. */
#define BASE_SPEED 2.5
#define TURN_SPEED 2.0
#define SEARCH_SPEED 1.0
#define CREEP_SPEED 2.0

/* Deteksi ujung garis. */
#define END_STRAIGHT_COUNT 10
#define END_LOST_COUNT 80

/* Pengaturan putar balik robot. */
#define UTURN_SPEED 2.0
#define UTURN_MIN_STEPS 40

/* Jumlah ujung garis sebelum robot berhenti. */
#define JUMLAH_UJUNG_STOP 5


/* ======================================================================
 *  3. DEFINISI MODE KENDALI
 * ====================================================================== */

#define MODE_IKUTI 0
#define MODE_PUTAR 1


/* ======================================================================
 *  4. PROGRAM UTAMA
 * ====================================================================== */

int main(void) {

  /* ------------------------------------------------------------------
   *  4.1 Inisialisasi Webots dan time step
   * ------------------------------------------------------------------ */

  wb_robot_init();

  int time_step = (int)wb_robot_get_basic_time_step();


  /* ------------------------------------------------------------------
   *  4.2 Inisialisasi sensor dan motor
   * ------------------------------------------------------------------ */

  WbDeviceTag sensor_kanan = wb_robot_get_device("sen_ka");
  WbDeviceTag sensor_tengah = wb_robot_get_device("sen_tengah");
  WbDeviceTag sensor_kiri = wb_robot_get_device("sen_ki");

  WbDeviceTag motor_kiri = wb_robot_get_device("left wheel motor");
  WbDeviceTag motor_kanan = wb_robot_get_device("right wheel motor");

  if (sensor_kanan == 0 || sensor_tengah == 0 || sensor_kiri == 0 ||
      motor_kiri == 0 || motor_kanan == 0) {
    printf("ERROR: Ada sensor atau motor yang tidak ditemukan. Periksa nama device.\n");
    wb_robot_cleanup();
    return 1;
  }

  /* Mengaktifkan ketiga sensor jarak. */
  wb_distance_sensor_enable(sensor_kanan, time_step);
  wb_distance_sensor_enable(sensor_tengah, time_step);
  wb_distance_sensor_enable(sensor_kiri, time_step);

  /* Mengatur motor agar dikendalikan menggunakan kecepatan. */
  wb_motor_set_position(motor_kiri, INFINITY);
  wb_motor_set_position(motor_kanan, INFINITY);
  wb_motor_set_velocity(motor_kiri, 0.0);
  wb_motor_set_velocity(motor_kanan, 0.0);


  /* ------------------------------------------------------------------
   *  4.3 Inisialisasi variabel kendali
   * ------------------------------------------------------------------ */

  int mode = MODE_IKUTI;
  int arah_terakhir = 0;
  int hitung_ujung = 0;
  int langkah_putar = 0;
  int jumlah_ujung = 0;

  printf("Controller line following + putar balik berjalan.\n");


  /* ------------------------------------------------------------------
   *  4.4 Loop kendali utama
   * ------------------------------------------------------------------ */

  while (wb_robot_step(time_step) != -1) {

    /* ---------- A. Pembacaan nilai sensor ---------- */

    double nilai_kiri = wb_distance_sensor_get_value(sensor_kiri);
    double nilai_tengah = wb_distance_sensor_get_value(sensor_tengah);
    double nilai_kanan = wb_distance_sensor_get_value(sensor_kanan);


    /* ---------- B. Penentuan kondisi warna garis ---------- */

    int kiri_hitam = (nilai_kiri < THRESHOLD);
    int tengah_hitam = (nilai_tengah < THRESHOLD);
    int kanan_hitam = (nilai_kanan < THRESHOLD);

    double kecepatan_kiri = BASE_SPEED;
    double kecepatan_kanan = BASE_SPEED;


    /* ---------- C. Pengendalian mode putar balik ---------- */

    if (mode == MODE_PUTAR) {

      /* Robot berputar di tempat ke arah kiri. */
      langkah_putar++;
      kecepatan_kiri = -UTURN_SPEED;
      kecepatan_kanan = UTURN_SPEED;

      /* Memeriksa apakah robot sudah cukup berputar dan menemukan garis. */
      if (langkah_putar >= UTURN_MIN_STEPS && tengah_hitam) {
        mode = MODE_IKUTI;
        hitung_ujung = 0;
        arah_terakhir = 0;
        printf("GARIS DITEMUKAN LAGI. LANJUT MENGIKUTI GARIS.\n");
      }


    /* ---------- D. Pengendalian line following ---------- */

    } else {

      if (!kiri_hitam && !tengah_hitam && !kanan_hitam) {

        /* Semua sensor mendeteksi warna putih. */
        hitung_ujung++;

        int batas = (arah_terakhir == 0) ? END_STRAIGHT_COUNT : END_LOST_COUNT;


        /* ---------- E. Deteksi ujung garis dan finish ---------- */

        if (hitung_ujung >= batas) {

          jumlah_ujung++;

          if (jumlah_ujung >= JUMLAH_UJUNG_STOP) {
            wb_motor_set_velocity(motor_kiri, 0.0);
            wb_motor_set_velocity(motor_kanan, 0.0);
            printf("UJUNG GARIS FINISH. ROBOT BERHENTI.\n");
            break;
          }

          /* Jika belum mencapai finish, robot melakukan putar balik. */
          mode = MODE_PUTAR;
          langkah_putar = 0;
          printf("UJUNG GARIS TERDETEKSI. PUTAR BALIK.\n");
          kecepatan_kiri = -UTURN_SPEED;
          kecepatan_kanan = UTURN_SPEED;

        } else if (arah_terakhir == -1) {

          /* Mencari garis ke arah kiri. */
          kecepatan_kiri = -SEARCH_SPEED;
          kecepatan_kanan = SEARCH_SPEED;

        } else if (arah_terakhir == 1) {

          /* Mencari garis ke arah kanan. */
          kecepatan_kiri = SEARCH_SPEED;
          kecepatan_kanan = -SEARCH_SPEED;

        } else {

          /* Bergerak maju perlahan ketika garis belum ditemukan. */
          kecepatan_kiri = CREEP_SPEED;
          kecepatan_kanan = CREEP_SPEED;
        }

      } else {

        hitung_ujung = 0;


        /* ---------- Pengaturan arah berdasarkan sensor ---------- */

        if (!kiri_hitam && tengah_hitam && !kanan_hitam) {

          /* Garis tepat di tengah: bergerak lurus. */
          kecepatan_kiri = BASE_SPEED;
          kecepatan_kanan = BASE_SPEED;
          arah_terakhir = 0;

        } else if (kiri_hitam && !tengah_hitam && !kanan_hitam) {

          /* Garis di sisi kiri: belok kiri tajam. */
          kecepatan_kiri = -1.0;
          kecepatan_kanan = 2.0;
          arah_terakhir = -1;

        } else if (!kiri_hitam && !tengah_hitam && kanan_hitam) {

          /* Garis di sisi kanan: belok kanan tajam. */
          kecepatan_kiri = 2.0;
          kecepatan_kanan = -1.0;
          arah_terakhir = 1;

        } else if (kiri_hitam && tengah_hitam && !kanan_hitam) {

          /* Koreksi ringan ke kiri. */
          kecepatan_kiri = 1.0;
          kecepatan_kanan = BASE_SPEED;
          arah_terakhir = -1;

        } else if (!kiri_hitam && tengah_hitam && kanan_hitam) {

          /* Koreksi ringan ke kanan. */
          kecepatan_kiri = BASE_SPEED;
          kecepatan_kanan = 1.0;
          arah_terakhir = 1;

        } else {

          /* Pola lain seperti garis lebar atau persimpangan. */
          kecepatan_kiri = 1.5;
          kecepatan_kanan = 1.5;
        }
      }
    }


    /* ---------- F. Pengaturan kecepatan motor ---------- */

    wb_motor_set_velocity(motor_kiri, kecepatan_kiri);
    wb_motor_set_velocity(motor_kanan, kecepatan_kanan);

    printf("%s | Kiri %.1f=%d | Tengah %.1f=%d | Kanan %.1f=%d\n",
           mode == MODE_PUTAR ? "PUTAR" : "IKUTI",
           nilai_kiri, kiri_hitam,
           nilai_tengah, tengah_hitam,
           nilai_kanan, kanan_hitam);
  }


  /* ------------------------------------------------------------------
   *  4.5 Penutup program
   * ------------------------------------------------------------------ */

  wb_robot_cleanup();
  return 0;
}