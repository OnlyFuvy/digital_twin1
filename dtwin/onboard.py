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
    hotel = energy['hotel_power_w'] + servo + computer
    net = hotel - energy['generator_w']
    phase_net = energy['hotel_power_w'] + 80. + energy['computer_w'] - energy['generator_w']
    # Расчётный баланс без ограничителя сохраняет дефицит при исчерпании батареи.
    # Избыток мощности на полностью заряженной батарее отводится регулятором.
    capacity = energy['battery_wh']
    initial = energy['initial_soc'] * capacity
    pre = min(capacity, initial-phase_net*phase_s/7200)
    remaining = np.empty_like(time)
    remaining[0] = pre
    for i, delta in enumerate(np.diff(time), 1):
        remaining[i] = min(capacity, remaining[i-1]-net[i-1]*delta/3600)
    post = min(capacity, remaining[-1]-phase_net*phase_s/7200)
    soc = np.clip(remaining/capacity, 0, 1)
    voltage = 24. + 4.*soc
    current = net/voltage
    temp = ambient+5.+current**2*.08*(1-np.exp(-time/500))
    series = dict(computer_w=computer, servo_w=servo, bus_load_w=hotel, generator_w=np.full_like(time,energy['generator_w']),
                  battery_power_w=net, battery_used_wh=initial-np.clip(remaining,0,capacity),
                  battery_left_wh=np.clip(remaining,0,capacity), soc=soc, current=current, voltage=voltage,
                  temp_batt=temp)
    return series, dict(battery_used_wh=float(initial-max(post,0)), battery_final_wh=float(max(post,0)),
                        battery_shortfall_wh=float(max(0,-post,-min(remaining))),
                        final_soc=float(max(post,0)/capacity), computer_energy_wh=float(computer[0]*(time[-1]+phase_s)/3600))
