"""Бортовые подсистемы учебного стенда. Все параметры заданы в конфигурации."""
import numpy as np


def generator_shaft_kw(energy):
    """Мощность на валу ДВС для заданной электрической отдачи генератора."""
    return energy['generator_w'] / (1000 * energy['generator_efficiency'])


def govern_drive(time, required_kw, cfg):
    """Регулятор виртуального привода и передача мощности через один редуктор."""
    drive = cfg['drive']
    limit = cfg['vehicle']['max_power_kw']
    ratio = drive['gear_ratio']
    target = drive['rotor_target_rpm'] * ratio
    demand = required_kw / limit
    engine = np.empty_like(time)
    engine[0] = target
    opening = np.empty_like(time)
    opening[0] = np.clip(demand[0], 0, 1)
    command = np.empty_like(time)
    error = np.empty_like(time)
    for i in range(len(time)):
        error[i] = (target - engine[i]) / target
        command[i] = np.clip(demand[i] + drive['governor_gain'] * error[i], 0, 1)
        if i + 1 < len(time):
            # Инерционный отклик привода на разность располагаемой и потребной мощности.
            equilibrium = target * max(0.05, 1 + drive['speed_response'] * (opening[i] - demand[i]))
            response = -np.expm1(-(time[i + 1] - time[i]) / drive['time_constant_s'])
            opening[i + 1] = opening[i] + response * (command[i] - opening[i])
            engine[i + 1] = engine[i] + response * (equilibrium - engine[i])
    gearbox_input_kw = np.maximum(0., limit * opening - generator_shaft_kw(cfg['energy']))
    output_kw = gearbox_input_kw * cfg['energy']['transmission_efficiency']
    rotor = engine / ratio
    return dict(engine_rpm=engine, rotor_rpm=rotor, rotor_target_rpm=np.full_like(time, target / ratio),
                rpm_error=target / ratio - rotor, throttle_pct=100*command,
                actual_throttle_pct=100*opening, required_throttle_pct=100*demand, rotor_power_kw=output_kw,
                gear_loss_kw=gearbox_input_kw-output_kw, rotor_torque_nm=output_kw*1000/(rotor*2*np.pi/60),
                power_margin_kw=limit-required_kw, saturated=(demand > 1).astype(float))


def electrical_bus(time, bank, ambient, energy, phase_s):
    """Интегрировать питание приборов, сервоприводов и вычислителя по интервалам."""
    computer = np.full_like(time, energy['computer_w'])
    servo = 80. + 20. * np.abs(bank)
    sensors = sum(energy.get('sensor_power_w', {}).values())
    instruments = sensors + energy.get('hotel_power_w', 0.)
    load = instruments + servo + computer
    output = energy['generator_w']
    capacity = energy['battery_wh']
    initial = energy['initial_soc'] * capacity
    # Positive flow discharges the battery. On a full battery the regulator
    # diverts excess generator output. Unserved loads are counted separately.
    load_steps = np.r_[instruments + 80. + computer[0], load[:-1],
                       instruments + 80. + computer[-1]]
    hours = np.r_[phase_s / 2, np.diff(time), phase_s / 2] / 3600.
    charge = initial
    remaining = np.empty(len(hours))
    shortfall = diverted = discharged = charged = 0.
    for i, change in enumerate((load_steps - output) * hours):
        target = charge - change
        shortfall += max(0., -target)
        diverted += max(0., target - capacity)
        after = np.clip(target, 0., capacity)
        discharged += max(0., charge - after)
        charged += max(0., after - charge)
        charge = remaining[i] = after
    stored = remaining[:-1]
    soc = stored / capacity
    voltage = 24. + 4.*soc
    demand = load - output
    battery_w = np.where(((stored >= capacity) & (demand < 0)) |
                         ((stored <= 0) & (demand > 0)), 0., demand)
    current = battery_w / voltage
    temp = ambient+5.+current**2*.08*(1-np.exp(-time/500))
    series = dict(computer_w=computer, sensor_w=np.full_like(load, sensors),
                  servo_w=servo, bus_load_w=load, generator_w=np.full_like(load,output),
                  bus_current=load/voltage, battery_power_w=battery_w,
                  battery_used_wh=initial-stored, battery_left_wh=stored, soc=soc,
                  current=current, voltage=voltage, temp_batt=temp)
    return series, dict(battery_used_wh=float(discharged), battery_charged_wh=float(charged),
                        battery_final_wh=float(charge), battery_shortfall_wh=float(shortfall),
                        regulator_diverted_wh=float(diverted), final_soc=float(charge/capacity),
                        generator_electric_wh=float(output * hours.sum()),
                        bus_energy_wh=float(load_steps @ hours),
                        sensor_power_w=float(sensors), sensor_energy_wh=float(sensors * hours.sum()),
                        computer_energy_wh=float(computer[0]*hours.sum()))
