import pymurapi as mur
import time
import csv
import math
import threading
import sys

class PID:
    def __init__(self, Kp, Ki, Kd, dt, u_min=-100, u_max=100):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.u_min = u_min
        self.u_max = u_max
        self.integral = 0.0
        self.prev_error = 0.0

    def update(self, error):
        p = self.Kp * error
        if abs(error) > 1.0:
            self.integral = 0.0
        else:
            self.integral += error * self.dt
            max_integral = 40.0
            if self.integral > max_integral:
                self.integral = max_integral
            elif self.integral < -max_integral:
                self.integral = -max_integral
        i = self.Ki * self.integral
        d = self.Kd * (error - self.prev_error) / self.dt
        u = p + i + d
        u = max(self.u_min, min(self.u_max, u))
        self.prev_error = error
        return u, p, i, d

    def reset_integral(self):
        self.integral = 0.0
        self.prev_error = 0.0

def target_depth_sine(t, amplitude=0.5, period=20, center=3.0):
    return center + amplitude * math.sin(2 * math.pi * t / period)

def target_depth_step(t, switch_time=20, depth1=3.0, depth2=5.0):
    return depth1 if t < switch_time else depth2

def calculate_quality_metrics(csv_file):
    import numpy as np
    data = np.genfromtxt(csv_file, delimiter=',', names=True, skip_header=1)
    t = data['time']
    target = data['target']
    current = data['current']
    error = target - current
    final_error = error[-1]
    overshoot = 0.0
    settling_time = t[-1]
    for i in range(len(t)):
        if abs(error[i]) <= 0.05 * target[-1]:
            settling_time = t[i]
            break
    max_current = np.max(current)
    if max_current > target[-1]:
        overshoot = (max_current - target[-1]) / target[-1] * 100
    iae = np.trapz(np.abs(error), t)
    ise = np.trapz(error**2, t)
    print("\n=== Показатели качества регулирования ===")
    print(f"Перерегулирование: {overshoot:.2f}%")
    print(f"Время установления (5%): {settling_time:.2f} c")
    print(f"Установившаяся ошибка: {final_error:.3f} м")
    print(f"IAE: {iae:.3f} м·с")
    print(f"ISE: {ise:.3f} м²·с")

def console_input_handler(pid, mode, target_ref, running_flag, verbose_flag):
    while running_flag[0]:
        try:
            cmd = sys.stdin.readline().strip()
            if not cmd:
                continue
            parts = cmd.split()
            if parts[0] == 'p' and len(parts) == 2:
                pid.Kp = float(parts[1])
                print(f"Kp = {pid.Kp:.2f}")
            elif parts[0] == 'i' and len(parts) == 2:
                pid.Ki = float(parts[1])
                print(f"Ki = {pid.Ki:.3f}")
            elif parts[0] == 'd' and len(parts) == 2:
                pid.Kd = float(parts[1])
                print(f"Kd = {pid.Kd:.2f}")
            elif parts[0] == 'mode' and len(parts) == 2:
                mode[0] = parts[1]
                print(f"Режим: {mode[0]}")
            elif parts[0] == 'target' and len(parts) == 2:
                target_ref[0] = float(parts[1])
                pid.reset_integral()
                print(f"Цель: {target_ref[0]:.1f} м (интеграл сброшен)")
            elif parts[0] == 'reset':
                pid.reset_integral()
                print("Интеграл сброшен")
            elif parts[0] == 'quiet':
                verbose_flag[0] = False
                print("Вывод отключён")
            elif parts[0] == 'verbose':
                verbose_flag[0] = True
                print("Вывод включён")
            elif parts[0] == 'help':
                print("p <число>, i <число>, d <число>, target <м>, mode <hold/step/sine>, reset, quiet, verbose, help")
            else:
                print("? help")
        except:
            pass

def main():
    auv = mur.mur_init()
    dt = 0.1
    pid = PID(Kp=12.0, Ki=0.4, Kd=3.5, dt=dt, u_min=-100, u_max=100)
    mode = ['hold']
    target_ref = [3.0]
    running = [True]
    verbose = [False]   # по умолчанию тихо

    log_name = f"depth_log_{int(time.time())}.csv"
    log_file = open(log_name, 'w', newline='')
    writer = csv.writer(log_file)
    writer.writerow(["time","target","current","error","power","P","I","D"])

    start = time.time()
    threading.Thread(target=console_input_handler, args=(pid, mode, target_ref, running, verbose), daemon=True).start()

    last_print = 0
    print_interval = 0.5

    print("Готов. 'help' – команды. По умолчанию вывод отключён (quiet).")
    try:
        while True:
            t = time.time() - start
            cur = auv.get_depth()
            if mode[0] == 'sine':
                tar = target_depth_sine(t)
            elif mode[0] == 'step':
                tar = target_depth_step(t)
            else:
                tar = target_ref[0]
            err = tar - cur
            u, p, i, d = pid.update(err)
            power = -u
            auv.set_motor_power(1, power)
            auv.set_motor_power(3, power)
            writer.writerow([round(t,2), round(tar,2), round(cur,3), round(err,3), round(power,1), round(p,1), round(i,1), round(d,1)])
            if verbose[0] and t - last_print >= print_interval:
                print(f"t={t:5.1f}  Цель={tar:4.2f}  Тек={cur:4.2f}  Ош={err:4.2f}  Мотор={power:5.1f}")
                last_print = t
            time.sleep(dt)
    except KeyboardInterrupt:
        print("\nСтоп")
    finally:
        running[0] = False
        for i in range(6):
            auv.set_motor_power(i, 0)
        log_file.close()
        print(f"\nЛог: {log_name}")
        try:
            calculate_quality_metrics(log_name)
        except:
            print("Ошибка расчёта метрик")
        try:
            import matplotlib.pyplot as plt, numpy as np
            data = np.genfromtxt(log_name, delimiter=',', names=True, skip_header=1)
            plt.plot(data['time'], data['target'], 'g--', label='Target')
            plt.plot(data['time'], data['current'], 'b-', label='Current')
            plt.legend(); plt.grid(); plt.show()
        except:
            print("Matplotlib не установлен")

if __name__ == "__main__":
    main()
    
