import csv
import os

import matplotlib.pyplot as plt


def load_csv(filename):
    data = {"time": [], "altitude": [], "speed": [], "mass": [], "apo": [], "peri": [], "vr": [], "throttle": [], "pitch": []}
    with open(filename, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            for key in data:
                data[key].append(float(row[key]))
    return data


model = load_csv("data/data_math_model.csv")
ksp_path = "data/data_ksp.csv"
has_ksp = os.path.exists(ksp_path)
ksp = load_csv(ksp_path) if has_ksp else None

fig, axs = plt.subplot_mosaic(
    [["altitude", "speed"], ["mass", "mass"]],
    figsize=(13, 8),
)
fig.suptitle("Сравнение математической модели и полета в KSP (100x100 -> 300x300 км)", fontsize=14)

# 1. Высота, апоцентр и перицентр от времени
axs["altitude"].plot(model["time"], [h / 1000 for h in model["altitude"]], label="Высота (Модель)", linewidth=2)
axs["altitude"].plot(model["time"], [a / 1000 for a in model["apo"]], "--", label="Апоцентр (Модель)")
axs["altitude"].plot(model["time"], [p / 1000 for p in model["peri"]], ":", label="Перицентр (Модель)")
if has_ksp:
    axs["altitude"].plot(ksp["time"], [h / 1000 for h in ksp["altitude"]], label="Высота (KSP)", linewidth=2)
axs["altitude"].set_title("Высота, апоцентр и перицентр")
axs["altitude"].set_xlabel("Время, с")
axs["altitude"].set_ylabel("Высота, км")
axs["altitude"].set_ylim(-50, 350)
axs["altitude"].grid(True)
axs["altitude"].legend()

# 2. Орбитальная и вертикальная скорость от времени
axs["speed"].plot(model["time"], model["speed"], label="Полная скорость (Модель)", linewidth=2)
axs["speed"].plot(model["time"], model["vr"], "--", label="Вертикальная скорость vr (Модель)")
if has_ksp:
    axs["speed"].plot(ksp["time"], ksp["speed"], label="Полная скорость (KSP)", linewidth=2)
axs["speed"].set_title("Скорость ракеты")
axs["speed"].set_xlabel("Время, с")
axs["speed"].set_ylabel("Скорость, м/с")
axs["speed"].grid(True)
axs["speed"].legend()

# 3. Масса ракеты от времени
axs["mass"].plot(model["time"], model["mass"], label="Масса (Модель)", color="green", linewidth=2)
if has_ksp:
    axs["mass"].plot(ksp["time"], ksp["mass"], "--", label="Масса (KSP)", color="darkgreen", linewidth=2)
axs["mass"].set_title("Изменение массы (ступенька = сброс 1-й ступени)")
axs["mass"].set_xlabel("Время, с")
axs["mass"].set_ylabel("Масса, кг")
axs["mass"].grid(True)
axs["mass"].legend()

plt.tight_layout()
os.makedirs("report", exist_ok=True)
plt.savefig("report/flight_plots.png", dpi=150)
plt.show()
