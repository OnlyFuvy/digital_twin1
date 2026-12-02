"""Загрузка конфигурации и проверка параметров до запуска расчёта."""
import copy
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load_config(path=None):
    data = json.loads(Path(path or ROOT / 'config/mission.json').read_text(encoding='utf-8'))
    # Совместимость с конфигурациями до появления отдельного компьютера и привода.
    defaults = json.loads((ROOT / 'config/mission.json').read_text(encoding='utf-8'))
    legacy_load = 'hotel_power_w' in data['energy'] and 'sensor_power_w' not in data['energy']
    if legacy_load and 'computer_w' not in data['energy']:
        data['energy']['hotel_power_w'] = max(0., data['energy']['hotel_power_w']-80.)
    for group in ('drive', 'energy', 'environment', 'sensors'):
        data[group] = {**defaults[group], **data.get(group, {})}
    if legacy_load:
        data['energy'].pop('sensor_power_w')
    validate(data)
    return data


def load_sensors(c=None):
    """Повысить частоты GNSS и дальномеров при росте скорости аппарата."""
    specs=json.loads((ROOT / 'config/sensors.json').read_text(encoding='utf-8'))['sensors']
    if c is not None:
        for s in specs:
            if s['type']=='IMU':s['rate_hz']=c['sensors']['imu_hz']
            elif s['type']=='GNSS' or s['id']=='GNSS_VEL':
                s['rate_hz']=max(s['rate_hz'],math.ceil(c['vehicle']['cruise_ms']/2.))
            elif s['type'].startswith('LIDAR') or s['id']=='RADAR_ALT':
                s['rate_hz']=max(s['rate_hz'],math.ceil(c['vehicle']['cruise_ms']/.75))
    return specs


def validate(c):
    def finite(value):
        if isinstance(value, dict):
            for v in value.values(): finite(v)
        elif isinstance(value, list):
            for v in value: finite(v)
        elif isinstance(value, (int, float)) and not math.isfinite(value):
            raise ValueError('Конфигурация содержит NaN или бесконечность')
    finite(c)
    r, v, e = c['route'], c['vehicle'], c['energy']
    for key in ('baseline_m', 'agl_m', 'half_width_m', 'spatial_step_m'):
        if r[key] <= 0: raise ValueError(f'route.{key} должен быть положительным')
    if 2*r['half_width_m'] >= r['baseline_m']/8:
        raise ValueError('Участки манёвров пересекаются')
    if r['spatial_step_m'] > r['half_width_m']/20:
        raise ValueError('Слишком крупный пространственный шаг')
    if len(r['extra_percent']) != 7 or sorted(r['types']) != sorted(['no_fly','over','over','over','bridge','lateral','lateral']):
        raise ValueError('Нужны семь препятствий: запретная зона, три верхних, мост и два боковых')
    if len(r['sides']) != 7 or any(s not in (-1, 1) for s in r['sides']):
        raise ValueError('Стороны облёта задаются семью значениями -1 или 1')
    if any(p <= 0 for p in r['extra_percent']): raise ValueError('Добавки пути должны быть положительными')
    for key, value in v.items():
        if value <= 0: raise ValueError(f'vehicle.{key} должен быть положительным')
    if sum(v[k] for k in ('empty_mass_kg','payload_kg','battery_mass_kg','fuel_kg')) > v['max_mass_kg']:
        raise ValueError('Превышена максимальная взлётная масса')
    if not 0 < e['reserve_fraction'] < 1 or not 0 <= e['initial_soc'] <= 1:
        raise ValueError('Некорректный запас топлива или SOC')
    for key in ('bsfc_kg_kwh','battery_wh','transmission_efficiency'):
        if e[key] <= 0: raise ValueError(f'energy.{key} должен быть положительным')
    if not 0 < e['transmission_efficiency'] <= 1:
        raise ValueError('КПД трансмиссии должен находиться в интервале (0; 1]')
    if not 0 < e['generator_efficiency'] <= 1:
        raise ValueError('КПД генератора должен быть больше нуля и не выше единицы')
    density=e.get('fuel_density_kg_l',.75)
    if not isinstance(density,(int,float)) or density<=0:
        raise ValueError('Плотность топлива должна быть положительным числом')
    capacity=e.get('tank_capacity_l')
    if capacity is not None:
        if not isinstance(capacity,(int,float)) or capacity<=0:
            raise ValueError('Объём бака должен быть положительным числом или null, если неизвестен')
        if v['fuel_kg']/density>capacity:
            raise ValueError('Заправка превышает указанный объём топливного бака')
    if c['sensors']['imu_hz'] < 100: raise ValueError('Частота IMU должна быть не менее 100 Гц')
    if c['sensors']['dropout_end_s'] < c['sensors']['dropout_start_s']:
        raise ValueError('Конец отказа GNSS раньше начала')
    if not 0<v['max_bank_deg']<70:raise ValueError('Допустимый крен должен находиться между 0 и 70 градусами')
    if not -100<c['environment']['temperature_c']<60:raise ValueError('Температура вне области применимости модели')
    if len(c['environment']['wind_ms'])!=3:raise ValueError('Вектор ветра должен содержать три компоненты')
    if any(c['drive'][k] <= 0 for k in ('gear_ratio','rotor_target_rpm','speed_response','time_constant_s')) or c['drive']['governor_gain'] < 0:
        raise ValueError('Некорректные параметры привода или регулятора')
    if 'sensor_power_w' in e:
        expected = {s['id'] for s in load_sensors() if s['kind'] == 'physical_model'}
        if set(e['sensor_power_w']) != expected or any(type(w) not in (int, float) or w < 0 for w in e['sensor_power_w'].values()):
            raise ValueError('Укажите мощность каждого физического канала в ваттах')
        if 'hotel_power_w' in e:
            raise ValueError('Задайте либо отдельные датчики, либо архивную совокупную нагрузку')
    if min(e['computer_w'], e['generator_w'], e.get('hotel_power_w', 0)) < 0:
        raise ValueError('Мощность оборудования должна быть неотрицательной')
    env=c['environment']
    if len(env['magnetic_enu_ut']) != 3 or any(env[k]<0 for k in ('interference_ut','interference_hz','wire_coupling_ut_per_a')):
        raise ValueError('Проверьте параметры магнитного поля')
    if not 0 < c['sensors']['ultrasound_min_m'] < c['sensors']['ultrasound_max_m']:
        raise ValueError('Некорректный диапазон ультразвукового датчика')
    return c


def scenario(base, name):
    c = copy.deepcopy(base)
    if name != 'nominal':
        raise ValueError(f'Неизвестный сценарий {name}')
    c['sensors']['dropout_start_s'] = 0
    c['sensors']['dropout_end_s'] = 0
    validate(c)
    return c
