import csv
import math
import time

MU = 3.5316e12
ORBIT_1 = 100_000
ORBIT_2 = 300_000


def get_pitch(h):
    if h <= 1000:
        return 90.0
    if h >= 45_000:
        return 0.0
    progress = (h - 1000) / 44_000
    return 90 * (1 - progress ** 0.65)


def circularize_control(r, vr, vt, max_thrust, mass):
    dv = math.sqrt(MU / r) - vt
    pitch = math.degrees(math.atan2(-vr, max(dv, 0.1)))
    error = math.hypot(vr, dv)
    throttle = min(1.0, 0.4 * mass * error / max(max_thrust, 1.0))
    return pitch, throttle


def on_orbit(apo, peri, target):
    mean = (apo + peri) / 2
    return abs(apo - peri) <= 750 and abs(mean - target) <= 750


def fly(conn, file):
    sc = conn.space_center
    ship = sc.active_vessel
    if ship.name != "Two-stage-Ikarus" or ship.situation.name != "pre_launch":
        raise RuntimeError("Нужен Two-stage-Ikarus на стартовом столе")
    control = ship.control
    ap = ship.auto_pilot
    frame = ship.orbit.body.non_rotating_reference_frame
    flight = ship.flight(frame)
    surface = ship.flight()
    met = conn.add_stream(getattr, ship, "met")
    position = conn.add_stream(ship.position, frame)
    velocity = conn.add_stream(ship.velocity, frame)
    altitude = conn.add_stream(getattr, flight, "mean_altitude")
    mass = conn.add_stream(getattr, ship, "mass")
    print(f"На столе: {mass():.2f} кг, {altitude():.2f} м")
    met(), position(), velocity()
    log = csv.writer(file)
    log.writerow("time,phase,altitude,speed,mass,apo,peri,vr,throttle,pitch".split(","))

    phase = "stage_1"
    next_t = 0.0
    wait_start = 0.0
    engine_started = False
    low_since = None
    step = 0
    try:
        control.sas = False
        ap.reference_frame = ship.surface_reference_frame
        ap.engaged = True
        ap.target_pitch_and_heading(90, 90)
        control.throttle = 1.0
        control.activate_next_stage()
        while True:
            t = met()
            if t < next_t:
                time.sleep(0.005)
                continue
            next_t = (int(t * 20) + 1) / 20
            step += 1
            if t > 2400 or sc.active_vessel != ship:
                raise RuntimeError("Тайм-аут или сменился корабль")
            h, m = altitude(), mass()
            p, v = position(), velocity()
            r, speed = math.hypot(*p), math.hypot(*v)
            vr = sum(x * y for x, y in zip(p, v)) / r
            vt = math.sqrt(max(0, speed ** 2 - vr ** 2))
            orbit = ship.orbit
            apo, peri = orbit.apoapsis_altitude, orbit.periapsis_altitude

            old_phase = phase
            pitch, throttle = 0.0, 0.0
            if phase == "stage_1":
                pitch = get_pitch(h)
                throttle = 0.7 if surface.dynamic_pressure >= 20_000 else 1.0
                if ship.thrust >= 100:
                    engine_started = True
                    low_since = None
                elif not engine_started:
                    if t > 5:
                        raise RuntimeError("Нет тяги на старте")
                elif low_since is None:
                    low_since = t
                elif t - low_since >= 0.4:
                    control.activate_next_stage()
                    phase = "stage_0"
                    throttle = 1.0
            elif phase == "stage_0":
                if apo >= ORBIT_1 + 1000:
                    phase = "coast_1"
                else:
                    pitch, throttle = get_pitch(h), 1.0
            elif phase == "coast_1" and h >= 70_000 and vr <= 3:
                phase = "circ_1"
                circ_start = t
                sc.rails_warp_factor = 0
            elif phase == "park_wait" and t - wait_start >= 60:
                phase = "raise_apo"
            elif phase == "coast_2" and h >= 250_000 and vr <= 3:
                phase = "circ_2"
                circ_start = t
                sc.rails_warp_factor = 0

            if phase in ("circ_1", "circ_2"):
                target = ORBIT_1 if phase == "circ_1" else ORBIT_2
                if on_orbit(apo, peri, target):
                    wait_start = t
                    phase = "park_wait" if phase == "circ_1" else "final_wait"
                else:
                    thrust = ship.available_thrust
                    if thrust < 1 or vt > math.sqrt(MU / r) + 30 or t - circ_start > 200:
                        raise RuntimeError("Скругление не удалось, проверь последние строки CSV")
                    pitch, throttle = circularize_control(r, vr, vt, thrust, m)
            elif phase == "raise_apo":
                if apo >= ORBIT_2:
                    phase = "coast_2"
                else:
                    throttle = 0.25 if ORBIT_2 - apo <= 10_000 else 1.0

            if throttle > 0.0:
                if not ap.engaged:
                    ap.engaged = True
                ap.target_pitch_and_heading(pitch, 90)
            else:
                if ap.engaged:
                    ap.engaged = False
            control.throttle = throttle

            if step % 4 == 0:
                log.writerow([t, phase, h, speed, m, apo, peri, vr, throttle, pitch])
            if phase != old_phase:
                print(f"{t:.1f} с  {phase}  Ap {apo/1000:.2f}  Pe {peri/1000:.2f} км")
                file.flush()
            if phase == "final_wait" and t - wait_start >= 60:
                if not on_orbit(apo, peri, ORBIT_2):
                    raise RuntimeError("Через минуту орбита вне допуска")
                break
    finally:
        control.throttle = 0.0
        ap.engaged = False


if __name__ == "__main__":
    import krpc
    with krpc.connect(name="Ikarus") as conn:
        with open("screenrecord.csv", "w", newline="", encoding="utf-8") as file:
            fly(conn, file)
