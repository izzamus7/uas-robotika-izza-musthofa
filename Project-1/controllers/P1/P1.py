# ====================================================================
#  IDENTITAS PROGRAM
# --------------------------------------------------------------------
#  Nama program : P1.py  (Controller Project-1: Obstacle Avoidance)
#  Mata kuliah  : Robotika (TIF 6068) - UAS Gasal (UAS by Project)
#  Nama / NIM   : Izza Musthofa / 24080960021
#  Kelas        : TIF 5D
#  Dosen        : Solichudin, M.T.
#  Simulator    : Webots R2025a   |   Bahasa : Python
#  Robot        : e-puck + 3 sensor jarak buatan sendiri (ds_front, ds_left, ds_right)
#  Fungsi       : Robot bergerak otonom menuju area tujuan (lingkaran hijau) sambil
#                 menghindari rintangan berdasarkan sensor jarak. Respons: maju ->
#                 melambat -> berhenti sementara -> belok menurut sensor kiri/kanan ->
#                 maju lagi. Memakai state machine DRIVE, STOP, TURN, ESCAPE.
# ====================================================================

# ====================================================================
# BAGIAN 0 : IMPOR LIBRARY
#   math   : fungsi matematika (sudut, jarak)
#   random : variasi putaran acak pada mode ESCAPE
#   Supervisor : kelas robot yang dapat membaca posisi & orientasinya sendiri
# ====================================================================
import math
import random
from controller import Supervisor

# ====================================================================
# BAGIAN 1 : PARAMETER KONTROL (dapat di-tuning)
#   Kecepatan roda, ambang sensor, koordinat tujuan, dan konstanta waktu.
#   Nilai sensor ds_*: 0 = jauh, 1000 = sangat dekat (nilai besar = dekat).
# ====================================================================
# ================= PARAMETER (bisa di-tuning) =================
MAX_SPEED = 6.28
BASE_SPEED = 3.0
SLOW_SPEED = 1.5
TURN_SPEED = 2.5
REVERSE_SPEED = 2.5

# Nilai sensor ds_* : 0 (jauh/tidak ada benda) sampai 1000 (sangat dekat)
SLOW_TH = 100           # > ini -> kurangi kecepatan (sekitar < 12 cm)
STOP_TH = 450           # > ini -> berhenti sementara (sekitar < 6 cm)
CLEAR_TH = 150          # depan dianggap bebas jika di bawah ini
BACK_TH = 150           # batas deteksi di belakang (ps3/ps4, selisih baseline)

GOAL_X, GOAL_Y = 0.8, 0.8
GOAL_RADIUS = 0.12
GOAL_GAIN = 1.5
AVOID_GAIN = 2.0

STOP_TIME = 0.3
MIN_TURN_TIME = 0.4
MAX_TURN_TIME = 3.0
COMMIT_TIME = 0.6
REVERSE_TIME = 0.6
STUCK_WINDOW = 2.5
STUCK_DIST = 0.02

DEBUG = True            # cetak nilai sensor tiap 1 detik (untuk kalibrasi)
# ==============================================================

# ====================================================================
# BAGIAN 2 : INISIALISASI ROBOT, MOTOR, DAN SENSOR
#   Motor diset mode kecepatan (posisi tak hingga), sensor diaktifkan.
# ====================================================================
robot = Supervisor()
dt = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
for m in (left_motor, right_motor):
    m.setPosition(float("inf"))
    m.setVelocity(0.0)

# Sensor jarak tambahan buatan sendiri
ds_front = robot.getDevice("ds_front")
ds_left = robot.getDevice("ds_left")
ds_right = robot.getDevice("ds_right")
for s in (ds_front, ds_left, ds_right):
    s.enable(dt)

# ps3/ps4 hanya dipakai untuk memastikan ruang kosong saat mundur (ESCAPE).
# Sensor bawaan e-puck (hanya untuk cek belakang)
ps3 = robot.getDevice("ps3")
ps4 = robot.getDevice("ps4")
ps3.enable(dt)
ps4.enable(dt)


# ====================================================================
# BAGIAN 3 : FUNGSI BANTU
#   clamp, set_speed, normalize_angle
# ====================================================================
# clamp: membatasi nilai v ke rentang [lo, hi].
def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# set_speed: kirim kecepatan ke roda kiri (l) dan kanan (r), dibatasi MAX_SPEED.
def set_speed(l, r):
    left_motor.setVelocity(clamp(l, -MAX_SPEED, MAX_SPEED))
    right_motor.setVelocity(clamp(r, -MAX_SPEED, MAX_SPEED))


# normalize_angle: jaga selisih sudut di rentang -pi..+pi agar belok memilih sisi terpendek.
def normalize_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


# ====================================================================
# BAGIAN 4 : KALIBRASI SENSOR BELAKANG (BASELINE)
#   Lima langkah awal dibuang (nilai sensor belum valid), lalu 10 langkah
#   dirata-ratakan sebagai nilai dasar ps3/ps4 saat tidak ada benda dekat.
# ====================================================================
# ---------- Kalibrasi baseline ps3/ps4 ----------
for _ in range(5):
    robot.step(dt)
base3 = base4 = 0.0
n = 0
for _ in range(10):
    robot.step(dt)
    v3, v4 = ps3.getValue(), ps4.getValue()
    if math.isfinite(v3) and math.isfinite(v4):
        base3 += v3
        base4 += v4
        n += 1
if n > 0:
    base3 /= n
    base4 /= n
print(f"Baseline ps3={base3:.1f} ps4={base4:.1f}")

# Node robot sendiri; hanya bisa diambil setelah robot.step() pertama (supervisor harus TRUE).
self_node = robot.getSelf()
if self_node is None:
    print("ERROR: getSelf() gagal. Pastikan supervisor TRUE lalu Reload.")


# ====================================================================
# BAGIAN 5 : PEMBACAAN SENSOR
#   Mengembalikan (depan, kiri, kanan, belakang); None bila ketiga sensor depan tidak valid.
#   Sensor tidak valid (NaN/tak hingga) dianggap 0 sesuai catatan soal.
# ====================================================================
def read_sensors():
    """Return (front, left, right, rear) atau None jika semua sensor depan tidak valid.
    Nilai besar = benda dekat. Sensor tidak valid dianggap 0."""
    vals = []
    invalid = 0
    for s in (ds_front, ds_left, ds_right):
        v = s.getValue()
        if not math.isfinite(v):
            invalid += 1
            v = 0.0
        vals.append(v)
    if invalid == 3:
        return None
    r3, r4 = ps3.getValue(), ps4.getValue()
    rear = 0.0
    if math.isfinite(r3) and math.isfinite(r4):
        rear = max(r3 - base3, r4 - base4, 0.0)
    return vals[0], vals[1], vals[2], rear


# ====================================================================
# BAGIAN 6 : VARIABEL STATUS DAN FUNGSI STATE MACHINE
#   State: DRIVE (maju), STOP (berhenti), TURN (berputar), ESCAPE (mundur & putar acak).
# ====================================================================
# ---------- State machine ----------
state = "DRIVE"
state_start = robot.getTime()
turn_dir = 1            # +1 = belok kiri, -1 = belok kanan
esc_dir = 1
esc_turn_time = 1.0
stop_times = []
reached = False
stuck_t = robot.getTime()
stuck_pos = (0.0, 0.0)
last_debug = 0.0


# change_state: pindah state, catat waktu mulai, cetak log (bahan laporan).
def change_state(new_state, info=""):
    global state, state_start
    state = new_state
    state_start = robot.getTime()
    print(f"[{state_start:6.2f}s] -> {new_state} {info}")


# enter_escape: balik arah putar dan pilih lama putar acak 0,8-1,6 detik.
def enter_escape(info=""):
    global esc_dir, esc_turn_time
    esc_dir = -esc_dir
    esc_turn_time = random.uniform(0.8, 1.6)
    change_state("ESCAPE", info)


# choose_turn_dir: arah belok dari sensor kiri-kanan (rintangan lebih dekat di kiri -> belok kanan).
# Jika seimbang, belok ke sisi tujuan (err >= 0 berarti tujuan di kiri).
def choose_turn_dir(left, right, err):
    if left > right + 30:
        return -1       # rintangan lebih dekat di kiri -> belok kanan
    if right > left + 30:
        return 1        # rintangan lebih dekat di kanan -> belok kiri
    return 1 if err >= 0 else -1


# ====================================================================
# BAGIAN 7 : LOOP UTAMA
#   Dijalankan tiap langkah simulasi: navigasi -> baca sensor -> jalankan state.
# ====================================================================
while robot.step(dt) != -1:
    t = robot.getTime()
    # ---- 7a. Navigasi ke tujuan ----
    #   pos = posisi robot, heading = arah hadap, err = selisih sudut ke titik hijau.
    pos = self_node.getPosition()
    R = self_node.getOrientation()
    heading = math.atan2(R[3], R[0])
    dist_goal = math.hypot(GOAL_X - pos[0], GOAL_Y - pos[1])
    err = normalize_angle(math.atan2(GOAL_Y - pos[1], GOAL_X - pos[0]) - heading)

    # Jika sudah dekat tujuan: berhenti dan cetak pesan selesai.
    if dist_goal < GOAL_RADIUS:
        set_speed(0, 0)
        if not reached:
            reached = True
            print(f"[{t:6.2f}s] TUJUAN TERCAPAI. Robot berhenti.")
        continue

    # ---- 7b. Pembacaan sensor ----
    #   Semua sensor tidak valid -> berhenti aman.
    sens = read_sensors()
    if sens is None:
        set_speed(0, 0)
        print("PERINGATAN: semua sensor tidak valid, robot berhenti.")
        continue

    front, left, right, rear = sens
    info = f"depan={front:.0f} kiri={left:.0f} kanan={right:.0f}"

    if DEBUG and t - last_debug >= 1.0:
        last_debug = t
        print(f"  sensor: {info} belakang={rear:.0f}")

    # Selama bukan DRIVE, penghitung deteksi macet di-reset.
    if state != "DRIVE":
        stuck_t = t
        stuck_pos = (pos[0], pos[1])

    # ---- 7c. State DRIVE ----
    #   Deteksi macet, lalu respons tiga tingkat terhadap rintangan.
    if state == "DRIVE":
        # Deteksi macet: berpindah < STUCK_DIST dalam STUCK_WINDOW detik -> ESCAPE.
        if t - stuck_t > STUCK_WINDOW:
            moved = math.hypot(pos[0] - stuck_pos[0], pos[1] - stuck_pos[1])
            stuck_t = t
            stuck_pos = (pos[0], pos[1])
            if moved < STUCK_DIST:
                enter_escape("(macet)")
                continue

        # Tingkat 3 (terlalu dekat): berhenti, pilih arah belok. Jika terlalu sering
        # berhenti (4 kali dalam 8 detik) dianggap terjebak -> ESCAPE.
        if front > STOP_TH:
            stop_times = [x for x in stop_times if t - x < 8.0]
            stop_times.append(t)
            if len(stop_times) >= 4:
                stop_times.clear()
                enter_escape("(terjebak berulang) " + info)
            else:
                turn_dir = choose_turn_dir(left, right, err)
                set_speed(0, 0)
                change_state("STOP", info)
        # Tingkat 2 (ada rintangan): melambat ke SLOW_SPEED dan membelok menjauh.
        # steer = AVOID_GAIN * (kanan - kiri) / 500; steer positif = belok kiri.
        elif max(front, left, right) > SLOW_TH:
            if abs(right - left) < 30:
                steer = 0.5 if err >= 0 else -0.5
            else:
                steer = AVOID_GAIN * (right - left) / 500.0
            steer = clamp(steer, -1.5, 1.5)
            set_speed(SLOW_SPEED - steer, SLOW_SPEED + steer)
        # Tingkat 1 (bebas): maju BASE_SPEED sambil membelok halus ke tujuan.
        # Selama COMMIT_TIME pertama setelah rintangan, robot lurus dulu.
        else:
            if t - state_start < COMMIT_TIME:
                steer = 0.0
            else:
                steer = GOAL_GAIN * clamp(err, -1.0, 1.0)
            set_speed(BASE_SPEED - steer, BASE_SPEED + steer)

    # ---- 7d. State STOP ----
    #   Diam STOP_TIME detik lalu lanjut ke TURN.
    elif state == "STOP":
        set_speed(0, 0)
        if t - state_start >= STOP_TIME:
            change_state("TURN", "arah=" + ("kiri" if turn_dir > 0 else "kanan") + " " + info)

    # ---- 7e. State TURN ----
    #   Berputar di tempat sampai depan dan kedua sisi bebas (< CLEAR_TH).
    #   Lebih dari MAX_TURN_TIME -> ESCAPE.
    elif state == "TURN":
        set_speed(-turn_dir * TURN_SPEED, turn_dir * TURN_SPEED)
        elapsed = t - state_start
        if elapsed >= MIN_TURN_TIME and max(front, left, right) < CLEAR_TH:
            change_state("DRIVE", "(jalur depan bebas) " + info)
        elif elapsed > MAX_TURN_TIME:
            enter_escape("(belok terlalu lama)")

    # ---- 7f. State ESCAPE ----
    #   Mundur (jika belakang kosong), lalu putar acak, lalu kembali ke DRIVE.
    elif state == "ESCAPE":
        elapsed = t - state_start
        if elapsed < REVERSE_TIME and rear < BACK_TH:
            set_speed(-REVERSE_SPEED, -REVERSE_SPEED)
        elif elapsed < REVERSE_TIME + esc_turn_time:
            set_speed(-esc_dir * TURN_SPEED, esc_dir * TURN_SPEED)
        else:
            change_state("DRIVE", "(escape selesai)")