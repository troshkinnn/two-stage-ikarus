import math
import csv

# --- ПАРАМЕТРЫ МИССИИ ---
ORBIT_1 = 100_000.0      # Парковочная орбита, (м)
ORBIT_2 = 300_000.0      # Рабочая орбита, (м)
TOLERANCE = 750.0        # Допуск точности скругления, (м)
WAIT_TIME = 60.0         # Пауза на орбите для графиков, (с)
Q_LIMIT = 20_000.0       # Порог скоростного напора для дросселирования Max Q, (Па)

# --- ПАРАМЕТРЫ КЕРБИНА ---
R_KERBIN = 600_000.0                # радиус, (м)
MU = 3531600000000.0                # гравитационный параметр, (м^3/c^2)
G0 = 9.81                           # ускорение свободного падения у поверхности, (м/с^2)
DAY_LENGTH = 21549.425183089825     # период вращения, (с)
H_SCALE = 5600.0                    # высота однородной атмосферы, (м)
ATMOSPHERE_H = 70_000.0             # граница атмосферы, (м)
RHO_0 = 1.1566993662740221          # плотность воздуха у поверхности, (кг/м^3)

# --- ПАРАМЕТРЫ РАКЕТЫ ---
H_ROCKET = 78.0                     # высота центра масс на стартовом столе, (м)
CD = 0.25                           # коэф обтекаемости
R_ROCKET = 0.6345                   # радиус корпуса ракеты, (м)
CROSS_AREA = math.pi * R_ROCKET ** 2

# Ступень 1 (нижняя, двигатель Swivel)
S1_DRY = 2290.0             # Сухая масса 1-й ступени, (кг)
S1_FUEL = 6000.0            # Топливо 1-й ступени, (кг)
S1_THRUST_VAC = 215_000.0   # Тяга двигателя Swivel в вакууме, (Н)
S1_ISP_VAC = 320.0          # Удельный импульс Swivel в вакууме, (с)
S1_ISP_ASL = 250.0          # Удельный импульс Swivel у земли, (с)

# Ступень 0 (верхняя, двигатель Terrier)
S0_DRY = 1550.0             # Сухая масса 2-й ступени с капсулой, (кг)
S0_FUEL = 2040.0            # Топливо 2-й ступени, (кг)
S0_THRUST_VAC = 60_000.0    # Тяга двигателя Terrier в вакууме, (Н)
S0_ISP_VAC = 345.0          # Удельный импульс Terrier в вакууме, (с)
S0_ISP_ASL = 85.0           # Удельный импульс Terrier у земли, (с)


# --- ФУНКЦИИ ---
def get_pitch(h):
    if h < 1000.0:
        return 90.0          # До 1 км летим строго вверх
    if h > 45_000.0:
        return 0.0           # Выше 45 км нос смотрит в горизонт
    progress = (h - 1000.0) / (45_000.0 - 1000.0)
    return 90.0 * (1.0 - progress ** 0.65)

def get_engine_params(h, thrust_vac, isp_vac, isp_asl):
    if h >= ATMOSPHERE_H:
        return thrust_vac, isp_vac
    p_rel = math.exp(-h / H_SCALE)
    isp = isp_vac - (isp_vac - isp_asl) * p_rel
    thrust = thrust_vac * (isp / isp_vac)
    return thrust, isp

def get_orbit(r, vr, vt):
    v2 = vr ** 2 + vt ** 2
    energy = v2 / 2.0 - MU / r
    if energy >= 0.0:
        return 999_999_999.0, -R_KERBIN
    a = -MU / (2.0 * energy)
    L = r * vt
    e_sq = 1.0 + (2.0 * energy * (L ** 2)) / (MU ** 2)
    e = math.sqrt(max(0.0, e_sq))
    apo = a * (1.0 + e) - R_KERBIN
    peri = a * (1.0 - e) - R_KERBIN
    return apo, peri

def circularize_control(r, vr, vt, max_thrust, mass):
    v_target = math.sqrt(MU / r)            # 1. Идеальная круговая скорость для текущего радиуса r
    dv_tangent = v_target - vt              # 2. Сколько не хватает боковой скорости до круга
    pitch = math.degrees(math.atan2(-vr, max(dv_tangent, 0.1)))  # 3. Угол носа: гасим vr и добираем vt
    dv_total = math.hypot(vr, dv_tangent)   # 4. Общий остаток импульса (по теореме Пифагора)
    throttle = min(1.0, (0.4 * mass * dv_total) / max_thrust)    # 5. Плавный сброс газа в конце
    return pitch, throttle

def derivatives(r, vr, vt, fuel, dry_mass, thrust_vac, isp_vac, isp_asl, throttle, pitch):
    h = r - R_KERBIN
    mass = dry_mass + fuel
    phi = math.radians(pitch)

    # 1. Актуальные параметры двигателя и тяга на высоте h
    max_thrust, isp = get_engine_params(h, thrust_vac, isp_vac, isp_asl)
    thrust = throttle * max_thrust
    f_thrust_r = thrust * math.sin(phi)
    f_thrust_t = thrust * math.cos(phi)

    # 2. Сопротивление воздуха на высоте h
    v_air = (2 * math.pi * r) / DAY_LENGTH
    vt_rel = vt - v_air
    v_rel = math.hypot(vr, vt_rel)

    if h < ATMOSPHERE_H and v_rel > 0.0:
        rho = RHO_0 * math.exp(-h / H_SCALE)
        f_drag = 0.5 * rho * (v_rel ** 2) * CD * CROSS_AREA
        f_drag_r = -f_drag * (vr / v_rel)
        f_drag_t = -f_drag * (vt_rel / v_rel)
    else:
        f_drag_r = f_drag_t = 0.0

    # 3. Итоговые ускорения и расход топлива
    g = MU / (r ** 2)
    ar = (f_thrust_r + f_drag_r) / mass - g + (vt ** 2) / r
    at = (f_thrust_t + f_drag_t) / mass - (vr * vt) / r
    dfuel = -(thrust / (isp * G0)) if fuel > 0.0 else 0.0

    return vr, ar, at, dfuel


# --- МОДЕЛЬ С ЗАПИСЬЮ ГРАФИКОВ (RK4) ---
dt = 0.05
t = 0.0
r = R_KERBIN + H_ROCKET
vr = 0.0
vt = (2 * math.pi * r) / DAY_LENGTH

fuel_1 = S1_FUEL
fuel_0 = S0_FUEL
phase = "stage_1"
t_wait_start = 0.0

max_q = 0.0
max_q_height = 0.0
max_q_time = 0.0

with open("model.csv", "w", newline="", encoding="utf-8") as f:
    writer = csv.writer(f)
    writer.writerow(["time", "phase", "altitude", "speed", "mass", "apo", "peri", "vr", "throttle", "pitch"])

    while phase != "done":
        h = r - R_KERBIN
        apo, peri = get_orbit(r, vr, vt)

        # Масса и паспортные параметры двигателя активной ступени
        if phase == "stage_1":
            mass = S1_DRY + fuel_1 + S0_DRY + fuel_0
            thrust_vac, isp_vac, isp_asl = S1_THRUST_VAC, S1_ISP_VAC, S1_ISP_ASL
        else:
            mass = S0_DRY + fuel_0
            thrust_vac, isp_vac, isp_asl = S0_THRUST_VAC, S0_ISP_VAC, S0_ISP_ASL

        cur_max_thrust, _ = get_engine_params(h, thrust_vac, isp_vac, isp_asl)

        # Скоростной напор q (для контроля Max Q)
        if h < ATMOSPHERE_H:
            rho = RHO_0 * math.exp(-h / H_SCALE)
            v_air = (2 * math.pi * r) / DAY_LENGTH
            v_rel = math.hypot(vr, vt - v_air)
            q = 0.5 * rho * (v_rel ** 2)
            if q > max_q:
                max_q = q
                max_q_height = h
                max_q_time = t
        else:
            q = 0.0

        # Состояния полета
        if phase == "stage_1":
            pitch = get_pitch(h)
            throttle = 0.7 if q >= Q_LIMIT else 1.0
            if fuel_1 <= 0.0:
                phase = "stage_0"
                print(f"[{t:.1f} с] Сброс 1-й ступени на высоте {h/1000:.1f} км")

        elif phase == "stage_0":
            pitch, throttle = get_pitch(h), 1.0
            if apo >= ORBIT_1 + 1000.0:
                phase = "coast_1"
                print(f"[{t:.1f} с] Апоцентр 100 км набран, высота {h/1000:.1f} км")

        elif phase == "coast_1":
            pitch, throttle = 0.0, 0.0
            if h >= ATMOSPHERE_H and vr <= 3.0:
                phase = "circ_1"
                print(f"[{t:.1f} с] Скругление 100x100 км")

        elif phase == "circ_1":
            pitch, throttle = circularize_control(r, vr, vt, cur_max_thrust, mass)
            if abs(apo - peri) <= TOLERANCE and abs((peri + apo) / 2 - ORBIT_1) <= TOLERANCE:
                phase = "park_wait"
                t_wait_start = t
                print(f"[{t:.1f} с] Орбита 100x100 готова ({apo/1000:.1f} x {peri/1000:.1f} км)")

        elif phase == "park_wait":
            pitch, throttle = 0.0, 0.0
            if t - t_wait_start >= WAIT_TIME:
                phase = "raise_apo"
                print(f"[{t:.1f} с] Подъем апоцентра до 300 км")

        elif phase == "raise_apo":
            pitch = 0.0
            throttle = 1.0 if (ORBIT_2 - apo) > 10_000.0 else 0.25
            if apo >= ORBIT_2:
                phase = "coast_2"
                print(f"[{t:.1f} с] Апоцентр 300 км набран")

        elif phase == "coast_2":
            pitch, throttle = 0.0, 0.0
            if h >= 250_000.0 and vr <= 3.0:
                phase = "circ_2"
                print(f"[{t:.1f} с] Скругление 300x300 км")

        elif phase == "circ_2":
            pitch, throttle = circularize_control(r, vr, vt, cur_max_thrust, mass)
            if abs(apo - peri) <= TOLERANCE and abs((peri + apo) / 2 - ORBIT_2) <= TOLERANCE:
                phase = "final_wait"
                t_wait_start = t
                print(f"[{t:.1f} с] Орбита 300x300 готова ({apo/1000:.1f} x {peri/1000:.1f} км)")

        elif phase == "final_wait":
            pitch, throttle = 0.0, 0.0
            if t - t_wait_start >= WAIT_TIME:
                phase = "done"
                print(f"[{t:.1f} с] ФИНИШ! Остаток топлива S0: {fuel_0:.1f} кг")


        # --- ШАГ ИНТЕГРИРОВАНИЯ РУНГЕ-КУТТЫ 4-ГО ПОРЯДКА (RK4) ---
        if phase == "stage_1":
            dry_mass = S1_DRY + S0_DRY + fuel_0
            fuel = fuel_1
        else:
            dry_mass = S0_DRY
            fuel = fuel_0

        k1_r, k1_vr, k1_vt, k1_f = derivatives(
            r, vr, vt, fuel, dry_mass, thrust_vac, isp_vac, isp_asl, throttle, pitch)
        k2_r, k2_vr, k2_vt, k2_f = derivatives(
            r + 0.5*dt*k1_r, vr + 0.5*dt*k1_vr, vt + 0.5*dt*k1_vt, max(0.0, fuel + 0.5*dt*k1_f),
            dry_mass, thrust_vac, isp_vac, isp_asl, throttle, pitch)
        k3_r, k3_vr, k3_vt, k3_f = derivatives(
            r + 0.5*dt*k2_r, vr + 0.5*dt*k2_vr, vt + 0.5*dt*k2_vt, max(0.0, fuel + 0.5*dt*k2_f),
            dry_mass, thrust_vac, isp_vac, isp_asl, throttle, pitch)
        k4_r, k4_vr, k4_vt, k4_f = derivatives(
            r + dt*k3_r, vr + dt*k3_vr, vt + dt*k3_vt, max(0.0, fuel + dt*k3_f),
            dry_mass, thrust_vac, isp_vac, isp_asl, throttle, pitch)

        r += (dt / 6.0) * (k1_r + 2*k2_r + 2*k3_r + k4_r)
        vr += (dt / 6.0) * (k1_vr + 2*k2_vr + 2*k3_vr + k4_vr)
        vt += (dt / 6.0) * (k1_vt + 2*k2_vt + 2*k3_vt + k4_vt)
        new_fuel = max(0.0, fuel + (dt / 6.0) * (k1_f + 2*k2_f + 2*k3_f + k4_f))

        if phase == "stage_1":
            fuel_1 = new_fuel
        else:
            fuel_0 = new_fuel

    # Запись телеметрии каждые 0.2 секунды
        if round(t / dt) % 4 == 0:
            speed = math.hypot(vr, vt)
            writer.writerow([
            round(t, 2), phase, round(h, 1), round(speed, 1),
            round(mass, 1), round(apo, 1), round(peri, 1),
            round(vr, 2), round(throttle, 3), round(pitch, 1)
            ])
        t += dt

print("max Q:", round(max_q / 1000, 2), "кПа на высоте", round(max_q_height / 1000, 2), "км, t =", round(max_q_time, 2), "с")
