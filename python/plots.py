from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

root = Path(__file__).resolve().parent.parent
data = root / "data"
report = root / "report"
images = report / "graphs"


def read(name):
    a = np.genfromtxt(data / name, names=True, delimiter=",", dtype=None, encoding="utf-8-sig")
    if not np.all(np.diff(a["time"]) > 0):
        raise ValueError(f"В файле {name} время должно возрастать")
    return a


ksp = read("data_ksp.csv")
model = read("data_math_model.csv")

dt = 0.05
start = max(ksp["time"][0], model["time"][0] + dt)
end = int(min(ksp["time"][-1], model["time"][-1]))
seconds = np.arange(np.ceil(start), end + 1)


def prepare(a, shift):
    t = a["time"]
    tv = t + shift
    v = a["speed"]
    vr = a["vr"]
    vt = np.sqrt(np.maximum(0, v**2 - vr**2))

    # Путь равен интегралу скорости. Складываем площади трапеций.
    x = np.r_[start, tv[(tv > start) & (tv < end)], end]
    speed = np.interp(x, tv, v)
    ds = (speed[:-1] + speed[1:]) / 2 * np.diff(x)
    path = np.r_[0, np.cumsum(ds)]

    # При отделении ступени масса меняется скачком. Берём последний отсчёт.
    i = np.searchsorted(t, seconds, side="right") - 1
    return {
        "height": np.interp(seconds, t, a["altitude"]) / 1000,
        "path": np.interp(seconds, x, path) / 1000,
        "speed": np.interp(seconds, tv, v),
        "vt": np.interp(seconds, tv, vt),
        "vr": np.interp(seconds, tv, vr),
        "mass": a["mass"][i],
        "gas": a["throttle"][i] * 100
    }


k = prepare(ksp, 0)
m = prepare(model, dt)


def save(fig, name):
    # Один рисунок сохраняем и в отдельный PNG, и на страницу общего PDF.
    for ax in fig.axes:
        ax.set_xlabel("Время от старта, с")
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(images / (name + ".png"), dpi=180)
    pdf.savefig(fig)
    plt.close(fig)


def compare(number, key, title, unit):
    # Рисунки 1–7. Сравниваем значения на каждой целой секунде.
    fig, ax = plt.subplots(figsize=(9, 4))
    style = "steps-post" if key in ("mass", "gas") else "default"
    ax.plot(seconds, k[key], label="KSP", drawstyle=style)
    ax.plot(seconds, m[key], "--", label="Модель", drawstyle=style)
    ax.set(title=title, ylabel=unit)
    ax.legend()
    save(fig, f"{number:02}_{key}")


def difference(name, key, title, unit, scale, shift):
    # Здесь используем исходное время KSP, чтобы не потерять пик между секундами.
    tm = model["time"] + shift
    t = ksp["time"]
    mask = (t >= tm[0]) & (t <= tm[-1])
    t = t[mask]
    predicted = np.interp(t, tm, model[key])
    delta = (ksp[key][mask] - predicted) / scale

    # Ищем наибольшее расхождение по модулю, но на графике сохраняем знак.
    i = np.argmax(abs(delta))
    label = f"{delta[i]:.2f} {unit} при {t[i]:.2f} с".replace(".", ",")
    fig, ax = plt.subplots(figsize=(9, 4))
    ax.axhline(0, color="gray", linewidth=1)
    ax.plot(t, delta)
    ax.plot(t[i], delta[i], "ro", markersize=5, label=label)
    ax.set(title=title + " (KSP − модель)", ylabel="Разность, " + unit)
    ax.legend(loc="lower right")
    save(fig, name)
    mae = f"{np.mean(abs(delta)):.2f}".replace(".", ",")
    print(f"{title} — {label}. Среднее по модулю — {mae} {unit}.")


images.mkdir(parents=True, exist_ok=True)
plt.rcParams["pdf.fonttype"] = 42
with PdfPages(report / "graphs.pdf") as pdf:
    # 1. Высота над уровнем моря Кербина.
    compare(1, "height", "Высота над уровнем моря", "Высота, км")

    # 2. Путь вдоль траектории, включая движение по орбите.
    compare(2, "path", "Путь вдоль траектории", "Путь, км")

    # 3. Модуль скорости в невращающейся системе Кербина.
    compare(3, "speed", "Полная орбитальная скорость", "Скорость, м/с")

    # 4. Составляющая скорости вдоль местного горизонта.
    compare(4, "vt", "Модуль тангенциальной скорости", "Скорость, м/с")

    # 5. Радиальная скорость положительна при подъёме и отрицательна при снижении.
    compare(5, "vr", "Радиальная скорость", "Скорость, м/с")

    # 6. Снижение массы при расходе топлива и скачок при отделении ступени.
    compare(6, "mass", "Масса аппарата", "Масса, кг")

    # 7. Команда дросселя. Значение 0,7 соответствует 70 % газа.
    compare(7, "gas", "Положение дросселя", "Газ, %")

    # 8. На сколько километров аппарат в KSP выше или ниже расчётной высоты.
    difference("08_height_diff", "altitude", "Разность высот", "км", 1000, 0)

    # 9. Переход со 100 на 300 км. Берём участок, где оба аппарата уже на орбите.
    park_k = ksp["time"][ksp["phase"] == "park_wait"][0]
    park_m = model["time"][model["phase"] == "park_wait"][0]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for ax, a, title in zip(axes, [ksp, model], ["KSP", "Модель"]):
        t = a["time"]
        ax.plot(t, a["altitude"] / 1000, label="Высота")
        ax.plot(t, a["apo"] / 1000, "--", label="Апоцентр")
        ax.plot(t, a["peri"] / 1000, "-.", label="Перицентр")
        ax.set(title=title, xlim=(max(park_k, park_m), end), ylim=(75, 345))
        ax.legend(loc="upper center", ncol=3, fontsize=9, frameon=False)
    axes[0].set_ylabel("Высота, км")
    fig.suptitle("Переход с опорной орбиты на рабочую")
    save(fig, "09_orbits")

    # 10. Из скорости KSP вычитаем скорость модели с учётом шага 0,05 с.
    difference("10_speed_diff", "speed", "Разность скоростей", "м/с", 1, dt)

print("PDF и графики сохранены в", report)
