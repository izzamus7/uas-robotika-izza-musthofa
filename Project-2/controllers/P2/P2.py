# ====================================================================
#  IDENTITAS PROGRAM
# --------------------------------------------------------------------
#  Nama program : P2.py  (Controller Project-2: Line Follower Dasar)
#  Mata kuliah  : Robotika (TIF 6068) - UAS Gasal (UAS by Project)
#  Nama / NIM   : Izza Musthofa / 24080960021
#  Kelas        : TIF 5D
#  Dosen        : Solichudin, M.T.
#  Simulator    : Webots R2025a   |   Bahasa : Python
#  Robot        : e-puck + 5 sensor garis infra-red (line0..line4) menghadap ke bawah
#  Fungsi       : Robot mengikuti garis hitam pada lantai putih. Lima sensor diringkas
#                 menjadi satu angka posisi garis; kecepatan roda kiri-kanan digeser
#                 mengikuti posisi itu. Garis hilang -> cari garis atau berhenti aman.
# ====================================================================

# ====================================================================
# BAGIAN 0 : IMPOR LIBRARY
#   math: pemeriksaan nilai sensor valid; Robot: kelas dasar controller
# ====================================================================
import math
from controller import Robot

# ====================================================================
# BAGIAN 1 : PARAMETER KONTROL (dapat di-tuning)
#   WHITE_REF/BLACK_REF adalah hasil kalibrasi sensor (putih ~658, hitam ~0).
# ====================================================================
# ================= PARAMETER (bisa di-tuning) =================
BASE_SPEED = 2.5        # kecepatan dasar (maks 6.28)
KP = 1.1                # kuat koreksi belok (makin besar makin tajam)
SEARCH_SPEED = 1.5      # kecepatan putar saat mencari garis
SEARCH_TIME = 4.0       # batas waktu mencari garis sebelum berhenti (detik)

WHITE_REF = 658         # nilai sensor di atas lantai putih (hasil pengukuran)
BLACK_REF = 0           # nilai sensor di atas garis hitam (hasil pengukuran)
ON_TH = 0.5             # tingkat gelap > ini = sensor mendeteksi garis
LOST_SUM = 0.2          # total tingkat gelap < ini = garis hilang
LOG_INTERVAL = 0.5      # cetak tabel tiap ... detik
# ==============================================================

# MAX_SPEED: batas kecepatan roda e-puck (rad/s).
# WEIGHTS: bobot posisi tiap sensor, kiri positif, kanan negatif.
MAX_SPEED = 6.28
WEIGHTS = [2, 1, 0, -1, -2]     # line0 (paling kiri) ... line4 (paling kanan)

# ====================================================================
# BAGIAN 2 : INISIALISASI ROBOT, MOTOR, DAN SENSOR GARIS
#   Lima sensor bernama line0..line4 (kiri ke kanan).
# ====================================================================
robot = Robot()
dt = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
for m in (left_motor, right_motor):
    m.setPosition(float("inf"))
    m.setVelocity(0.0)

sensors = [robot.getDevice(f"line{i}") for i in range(5)]
if any(s is None for s in sensors):
    print("ERROR: sensor line0..line4 tidak ditemukan. Cek nama sensor di Scene Tree.")
    while robot.step(dt) != -1:
        pass
for s in sensors:
    s.enable(dt)


# ====================================================================
# BAGIAN 3 : FUNGSI BANTU DAN KONVERSI SENSOR
#   clamp, set_speed, read_values, darkness
# ====================================================================
def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def set_speed(l, r):
    left_motor.setVelocity(clamp(l, -MAX_SPEED, MAX_SPEED))
    right_motor.setVelocity(clamp(r, -MAX_SPEED, MAX_SPEED))


# read_values: nilai mentah kelima sensor; tidak valid -> None.
def read_values():
    out = []
    for s in sensors:
        v = s.getValue()
        out.append(v if math.isfinite(v) else None)   # tidak valid -> None
    return out


# darkness: ubah nilai mentah jadi tingkat gelap 0 (putih) .. 1 (hitam).
def darkness(v):
    """0 = putih, 1 = hitam. Sensor tidak valid dianggap putih."""
    if v is None:
        return 0.0
    return clamp((WHITE_REF - v) / float(WHITE_REF - BLACK_REF), 0.0, 1.0)


# Tunggu beberapa langkah agar nilai sensor valid, lalu cetak parameter kalibrasi.
for _ in range(5):
    robot.step(dt)
print(f"Putih={WHITE_REF} Hitam={BLACK_REF} (garis terdeteksi jika gelap > {ON_TH})")

# ====================================================================
# BAGIAN 4 : VARIABEL STATUS
#   last_side : sisi tempat garis terakhir terlihat (+1 kiri, -1 kanan)
#   lost_since: waktu mulai garis hilang
# ====================================================================
last_side = 1           # +1 = garis terakhir di kiri, -1 = di kanan
lost_since = None
last_log = -LOG_INTERVAL
print("t(s) | line0..line4 | status L C R | posisi | aksi | motor kiri, kanan")

# ====================================================================
# BAGIAN 5 : LOOP UTAMA LINE FOLLOWER
#   Baca sensor -> tentukan status L/C/R -> hitung motor -> kirim -> log.
# ====================================================================
while robot.step(dt) != -1:
    t = robot.getTime()
    # ---- 5a. Pembacaan sensor dan status ----
    #   L = line0/line1 mendeteksi garis, C = line2, R = line3/line4.
    vals = read_values()
    d = [darkness(v) for v in vals]
    on = [x > ON_TH for x in d]
    L = on[0] or on[1]
    C = on[2]
    R = on[3] or on[4]
    total = sum(d)

    # ---- 5b. Garis hilang ----
    #   Putar ke arah garis terakhir terlihat; berhenti aman setelah SEARCH_TIME.
    if total < LOST_SUM:
        pos = 0.0
        if lost_since is None:
            lost_since = t
        if t - lost_since < SEARCH_TIME:
            action = "cari garis " + ("(kiri)" if last_side > 0 else "(kanan)")
            lm = -last_side * SEARCH_SPEED
            rm = last_side * SEARCH_SPEED
        else:
            action = "berhenti aman"
            lm, rm = 0.0, 0.0
    # ---- 5c. Garis terdeteksi ----
    #   Hitung posisi garis, beri label aksi, hitung kecepatan roda.
    else:
        lost_since = None
        # Posisi garis: rata-rata berbobot (positif = garis di kiri robot).
        pos = sum(w * x for w, x in zip(WEIGHTS, d)) / total   # +kiri, -kanan, rentang -2..2
        if pos > 0.3:
            last_side = 1
        elif pos < -0.3:
            last_side = -1

        # Label aksi sesuai tabel perilaku soal (dipakai di log/tabel pengujian).
        if C and not L and not R:
            action = "lurus"
        elif L and not C and not R:
            action = "koreksi kiri"
        elif R and not C and not L:
            action = "koreksi kanan"
        elif L and C and not R:
            action = "belok kiri terkendali"
        elif R and C and not L:
            action = "belok kanan terkendali"
        else:
            action = "koreksi proporsional"

        # Kendali motor: makin menyimpang makin pelan (maks 35%), lalu
        # kiri = base - KP*pos, kanan = base + KP*pos (pos positif -> belok kiri).
        base = BASE_SPEED * (1.0 - 0.35 * min(abs(pos) / 2.0, 1.0))   # makin menyimpang makin pelan
        lm = base - KP * pos
        rm = base + KP * pos

    # ---- 5d. Kirim kecepatan ke motor ----
    set_speed(lm, rm)

    # Cetak tabel sensor dan kecepatan motor tiap LOG_INTERVAL detik.
    if t - last_log >= LOG_INTERVAL:
        last_log = t
        shown = ",".join("-" if v is None else f"{v:.0f}" for v in vals)
        print(f"{t:5.1f} | {shown} | {int(L)} {int(C)} {int(R)} | {pos:+.2f} | {action} | {lm:.2f}, {rm:.2f}")