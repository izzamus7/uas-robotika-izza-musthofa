# ====================================================================
#  IDENTITAS PROGRAM
# --------------------------------------------------------------------
#  Nama program : P3.py  (Controller Project-3: Line Follower PID + Navigasi)
#  Mata kuliah  : Robotika (TIF 6068) - UAS Gasal (UAS by Project)
#  Nama / NIM   : Izza Musthofa / 24080960021
#  Kelas        : TIF 5D
#  Dosen        : Solichudin, M.T.
#  Simulator    : Webots R2025a   |   Bahasa : Python
#  Robot        : e-puck + 5 sensor garis infra-red (line0..line4) menghadap ke bawah
#  Fungsi       : Robot mengikuti garis dengan kendali PID, memilih arah di persimpangan
#                 menurut urutan navigasi (NAV_SEQUENCE), dan mundur untuk pemulihan di
#                 jalan buntu. PID hanya menjaga robot di garis; keputusan persimpangan
#                 dan gerak mundur adalah logika navigasi terpisah (state machine).
# ====================================================================

# ====================================================================
# BAGIAN 0 : IMPOR LIBRARY
#   math: pemeriksaan nilai valid, trigonometri; Robot: kelas dasar controller
# ====================================================================
import math
from controller import Robot

# ====================================================================
# BAGIAN 1 : PARAMETER (PRESET PID, KECEPATAN, NAVIGASI, BATAS WAKTU)
#   PRESET memilih (Kp, Ki, Kd) dari PID_PRESETS: 1 = P saja, 2 = P+D, 3 = PID lengkap,
#   4 = P dengan Kp lebih besar (konfigurasi terbaik pada pengujian).
# ====================================================================
# ================= PARAMETER =================
PRESET = 4           # 1 = P saja, 2 = P + D, 3 = PID lengkap (untuk tabel tuning)

PID_PRESETS = {         # (Kp, Ki, Kd)
    1: (1.2, 0.0, 0.0),
    2: (1.2, 0.0, 0.03),
    3: (1.2, 0.15, 0.03),
    4: (3.0, 0.0, 0.0),
}
KP, KI, KD = PID_PRESETS[PRESET]

BASE_SPEED = 3.0        # kecepatan dasar (maks 6.28)
TURN_SPEED = 2.0        # kecepatan putar di persimpangan
REVERSE_SPEED = 3.0     # kecepatan mundur
SEARCH_SPEED = 1.5      # kecepatan putar saat mencari garis

# Urutan keputusan di persimpangan: "kiri", "kanan", "lurus".
# Setelah urutan habis, robot berhenti di persimpangan berikutnya.
NAV_SEQUENCE = ["kanan", "kiri", "kiri", "lurus", "kanan"]

WHITE_REF = 658         # nilai sensor di lantai putih (hasil pengukuran)
BLACK_REF = 0           # nilai sensor di garis hitam
ON_TH = 0.5             # tingkat gelap > ini = sensor mendeteksi garis
LOST_SUM = 0.2          # total gelap < ini = garis hilang
LOST_TIME = 0.4         # garis hilang selama ini -> mode recovery (detik)
JUNCTION_MIN = 4        # jumlah sensor hitam minimal = persimpangan
ADVANCE_DIST = 0.05     # maju (m) agar poros roda tepat di tengah persimpangan
WHEEL_R = 0.0205        # jari-jari roda e-puck (m)
COOLDOWN = 1.0          # abaikan persimpangan sesaat setelah belok (detik)
REVERSE_TIMEOUT = 7.0   # batas waktu mundur mencari persimpangan (detik)
TURN_TIMEOUT = 4.0      # batas waktu tiap fase belok (detik)
SEARCH_TIMEOUT = 5.0    # batas waktu mencari garis (detik)
I_LIMIT = 2.0           # batas integral (anti-windup)
LOG_INTERVAL = 0.5
# =============================================

# WEIGHTS: bobot posisi tiap sensor, kiri positif, kanan negatif.
MAX_SPEED = 6.28
WEIGHTS = [2, 1, 0, -1, -2]     # line0 (kiri) ... line4 (kanan)

# ====================================================================
# BAGIAN 2 : INISIALISASI ROBOT, MOTOR, DAN SENSOR GARIS
#   Lima sensor line0..line4; program berhenti dengan pesan jika sensor tidak ditemukan.
# ====================================================================
robot = Robot()
dt = int(robot.getBasicTimeStep())
DT = dt / 1000.0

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
        out.append(v if math.isfinite(v) else None)   # sensor tidak valid -> None
    return out


# darkness: tingkat gelap 0 (putih) .. 1 (hitam) dari hasil kalibrasi WHITE_REF/BLACK_REF.
def darkness(v):
    if v is None:
        return 0.0
    return clamp((WHITE_REF - v) / float(WHITE_REF - BLACK_REF), 0.0, 1.0)


# ====================================================================
# BAGIAN 4 : VARIABEL STATUS
#   State, indeks navigasi, variabel PID, dan penghitung statistik untuk tabel tuning.
# ====================================================================
# ---------- Variabel status ----------
state = "FOLLOW"
state_t = 0.0
nav_idx = 0
cmd = None
cooldown_until = 0.0
integral = prev_pos = d_filt = 0.0
last_side = 1
lost_since = None
lost_count = 0
osc_count = 0
last_sign = 0
sum_abs = 0.0
n_follow = 0
start_time = None
last_log = -LOG_INTERVAL


# ====================================================================
# BAGIAN 5 : FUNGSI STATE MACHINE DAN NAVIGASI
#   change_state, reset_pid, finish, handle_junction
# ====================================================================
# change_state: pindah state, catat waktu, cetak log.
def change_state(new_state, info=""):
    global state, state_t
    state = new_state
    state_t = robot.getTime()
    print(f"[{state_t:6.2f}s] -> {new_state} {info}")


# reset_pid: kosongkan integral dan turunan setelah belok/pemulihan agar tidak ada sisa koreksi.
def reset_pid():
    global integral, prev_pos, d_filt
    integral = prev_pos = d_filt = 0.0


# finish: hentikan robot lalu cetak RINGKASAN (waktu tempuh, garis hilang, osilasi, error).
def finish(reason):
    set_speed(0, 0)
    t = robot.getTime()
    change_state("DONE", f"({reason})")
    dur = t - start_time
    mean_err = sum_abs / n_follow if n_follow else 0.0
    print("=" * 50)
    print(f"RINGKASAN  Kp={KP} Ki={KI} Kd={KD}  (PRESET {PRESET})")
    print(f"Waktu tempuh      : {dur:.1f} detik")
    print(f"Garis hilang      : {lost_count} kali (2 kali = jalan buntu yang disengaja)")
    print(f"Osilasi (zigzag)  : {osc_count} kali")
    print(f"Rata-rata |error| : {mean_err:.3f}")
    print("=" * 50)


# handle_junction: ambil perintah berikutnya dari NAV_SEQUENCE.
# 'lurus' = lanjut; 'kiri'/'kanan' = ADVANCE lalu putar. Urutan habis -> selesai.
def handle_junction(t):
    """Persimpangan terdeteksi: ambil perintah navigasi berikutnya."""
    global nav_idx, cmd, cooldown_until
    if nav_idx >= len(NAV_SEQUENCE):
        finish("urutan navigasi selesai")
        return
    cmd = NAV_SEQUENCE[nav_idx]
    nav_idx += 1
    if cmd == "lurus":
        cooldown_until = t + COOLDOWN
        change_state("FOLLOW", f"(persimpangan {nav_idx}: lurus)")
    else:
        change_state("ADVANCE", f"(persimpangan {nav_idx}: {cmd})")


# Tunggu beberapa langkah agar nilai sensor valid, lalu cetak preset yang dipakai.
for _ in range(5):
    robot.step(dt)
print(f"PRESET {PRESET}: Kp={KP} Ki={KI} Kd={KD} | urutan navigasi: {NAV_SEQUENCE}")
print("t(s) | state | line0..line4 | L C R | posisi | u | motor kiri, kanan")

# ====================================================================
# BAGIAN 6 : LOOP UTAMA
#   Baca sensor -> hitung posisi garis -> jalankan state saat ini -> kirim ke motor -> log.
# ====================================================================
while robot.step(dt) != -1:
    t = robot.getTime()
    if start_time is None:
        start_time = t
    # ---- 6a. Pembacaan sensor ----
    #   n_on = jumlah sensor yang membaca hitam; pos = posisi garis (error PID).
    vals = read_values()
    d = [darkness(v) for v in vals]
    on = [x > ON_TH for x in d]
    n_on = sum(on)
    total = sum(d)
    pos = sum(w * x for w, x in zip(WEIGHTS, d)) / total if total >= LOST_SUM else 0.0
    L, C, R = (on[0] or on[1]), on[2], (on[3] or on[4])
    lm = rm = 0.0
    u = 0.0
    elapsed = t - state_t

    # ---- 6b. State FOLLOW (ikuti garis dengan PID) ----
    #   Prioritas: persimpangan, lalu garis hilang, lalu PID.
    if state == "FOLLOW":
        # Persimpangan: empat sensor atau lebih membaca hitam (setelah masa COOLDOWN).
        if n_on >= JUNCTION_MIN and t >= cooldown_until:
            lost_since = None
            handle_junction(t)
            continue
        # Garis hilang: maju pelan; bila LOST_TIME terlewati -> REVERSE (recovery).
        elif total < LOST_SUM:
            if lost_since is None:
                lost_since = t
            lm = rm = 0.6 * BASE_SPEED
            if t - lost_since >= LOST_TIME:
                lost_count += 1
                lost_since = None
                reset_pid()
                change_state("REVERSE", "(garis hilang -> mundur/recovery)")
                continue
        else:
            lost_since = None
            if pos > 0.3:
                last_side = 1
            elif pos < -0.3:
                last_side = -1
            # PID: u = Kp*pos + Ki*integral + Kd*turunan; kiri = base - u, kanan = base + u.
            # Integral dibatasi (anti-windup), turunan diperhalus.
            # ---- PID ----
            integral = clamp(integral + pos * DT, -I_LIMIT, I_LIMIT)
            d_filt = 0.7 * d_filt + 0.3 * (pos - prev_pos) / DT
            prev_pos = pos
            u = KP * pos + KI * integral + KD * d_filt
            base = BASE_SPEED * (1.0 - 0.3 * min(abs(pos) / 2.0, 1.0))
            lm, rm = base - u, base + u
            # Statistik untuk tabel tuning: rata-rata |error| dan jumlah osilasi (pergantian tanda).
            # ---- statistik untuk tabel tuning ----
            sum_abs += abs(pos)
            n_follow += 1
            if abs(pos) > 0.4:
                sign = 1 if pos > 0 else -1
                if last_sign and sign != last_sign:
                    osc_count += 1
                last_sign = sign

    # ---- 6c. State ADVANCE ----
    #   Maju ADVANCE_DIST agar poros roda tepat di tengah persimpangan (sensor 3,5 cm di depan poros).
    elif state == "ADVANCE":
        lm = rm = BASE_SPEED
        if elapsed >= ADVANCE_DIST / (WHEEL_R * BASE_SPEED):
            reset_pid()
            change_state("TURN1", f"(belok {cmd})")
            continue

    # ---- 6d. State TURN1 dan TURN2 ----
    #   Putar di tempat: TURN1 sampai sensor tengah lepas dari garis lama,
    #   TURN2 sampai sensor tengah menemukan garis baru. Timeout -> SEARCH.
    elif state in ("TURN1", "TURN2"):
        s = 1 if cmd == "kiri" else -1
        lm, rm = -s * TURN_SPEED, s * TURN_SPEED
        if elapsed > TURN_TIMEOUT:
            change_state("SEARCH", "(belok gagal)")
            continue
        if state == "TURN1":
            if not C:                       # sensor tengah sudah lepas dari garis lama
                change_state("TURN2")
                continue
        else:
            if C:                           # sensor tengah menemukan garis baru
                reset_pid()
                cooldown_until = t + COOLDOWN
                change_state("FOLLOW", f"(selesai belok {cmd})")
                continue

    # ---- 6e. State REVERSE (pemulihan/mundur) ----
    #   Mundur sampai persimpangan ditemukan, lalu pakai perintah navigasi berikutnya.
    #   Mundur adalah mode pemulihan, bukan hasil persamaan PID.
    elif state == "REVERSE":
        lm = rm = -REVERSE_SPEED
        if elapsed > 0.5 and n_on >= JUNCTION_MIN:
            handle_junction(t)
            continue
        if elapsed > REVERSE_TIMEOUT:
            change_state("SEARCH", "(persimpangan tidak ditemukan)")
            continue

    # ---- 6f. State SEARCH (cadangan) ----
    #   Putar ke arah garis terakhir terlihat; berhenti aman bila gagal.
    elif state == "SEARCH":
        lm, rm = -last_side * SEARCH_SPEED, last_side * SEARCH_SPEED
        if C:
            reset_pid()
            cooldown_until = t + 0.5
            change_state("FOLLOW", "(garis ditemukan)")
            continue
        if elapsed > SEARCH_TIMEOUT:
            finish("garis tidak ditemukan, berhenti aman")
            continue

    # ---- 6g. State DONE ----
    #   Robot diam.
    elif state == "DONE":
        lm = rm = 0.0

    # ---- 6h. Kirim kecepatan ke motor dan cetak log ----
    set_speed(lm, rm)

    if t - last_log >= LOG_INTERVAL and state != "DONE":
        last_log = t
        shown = ",".join("-" if v is None else f"{v:.0f}" for v in vals)
        print(f"{t:6.1f} | {state:7s} | {shown} | {int(L)} {int(C)} {int(R)} | {pos:+.2f} | {u:+.2f} | {lm:.2f}, {rm:.2f}")