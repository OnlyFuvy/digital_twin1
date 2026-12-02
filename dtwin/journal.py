"""Таблица на сетке 10 Гц. Каждая колонка имеет название, размерность и источник."""
import csv
import gzip
import json
from pathlib import Path
import numpy as np

# Ключ массива, название для экрана, единица измерения.
STATE = {
    'Полёт': [('x','Восток','м'), ('y','Север','м'), ('z','Высота AMSL','м'),
              ('terrain','Рельеф','м'), ('canopy','Высота покрова','м'), ('agl','Высота AGL','м'),
              ('speed','Скорость по плану','м/с'), ('airspeed','Воздушная скорость','м/с'),
              ('climb','Вертикальная скорость','м/с'), ('roll','Крен','°'), ('pitch','Тангаж','°'),
              ('yaw','Курс','°'), ('mass_kg','Масса','кг')],
    'Привод и управление': [('rotor_target_rpm','Уставка винта','об/мин'), ('rotor_rpm','Обороты винта','об/мин'),
              ('engine_rpm','Обороты ДВС','об/мин'), ('rpm_error','Ошибка регулирования','об/мин'),
              ('required_throttle_pct','Заявка мощности','%'), ('throttle_pct','Команда регулятора','%'),
              ('actual_throttle_pct','Открытие привода','%'), ('saturated','Превышение мощности','0/1'),
              ('power_kw','Потребная мощность ДВС','кВт'), ('power_margin_kw','Запас мощности','кВт'),
              ('gear_loss_kw','Потери редуктора','кВт'), ('rotor_power_kw','Мощность винта','кВт'),
              ('rotor_torque_nm','Момент винта','Н·м')],
    'Питание и среда': [('fuel_kg','Топливо','кг'), ('fuel_flow_kgs','Расход топлива','кг/с'),
              ('bus_load_w','Потребители','Вт'), ('sensor_w','Измерительные приборы','Вт'), ('bus_current','Ток нагрузки','А'), ('computer_w','Бортовой компьютер','Вт'), ('servo_w','Сервоприводы','Вт'),
              ('generator_w','Выход генератора','Вт'), ('generator_shaft_kw','Привод генератора','кВт'), ('battery_power_w','Мощность батареи','Вт'), ('voltage','Шина','В'),
              ('current','Ток батареи','А'), ('battery_used_wh','Баланс АКБ с вылета (+расход, −заряд)','Вт·ч'),
              ('battery_left_wh','Энергия батареи','Вт·ч'), ('soc_pct','Заряд','%'), ('temp_batt','Батарея','°C'),
              ('ambient_c','Температура воздуха','°C'), ('rho','Плотность воздуха','кг/м³')],
}
COMPONENTS = {'IMU':['ax','ay','az','gx','gy','gz'], 'GNSS':['x','y','z'], 'GNSS_VEL':['vx','vy','vz'],
              'MAG':['Bx','By','Bz'], 'POWER':['shaft','voltage','current']}
NAMES = {'IMU':'Инерциальный модуль','GNSS':'Спутниковая позиция','BARO':'Давление','MAG':'Магнитное поле',
         'ULTRASOUND':'Ультразвук вниз','LIDAR_FRONT':'Дальность вперёд','RADAR_ALT':'Радиовысота',
         'RPM':'Обороты двигателя','POWER':'Мощность и питание','ADC':'Код АЦП','TEMP':'Температура',
         'CURRENT':'Ток сервоприводов','VOLTAGE':'Напряжение','FUEL':'Расход топлива','SOC':'Оценка заряда',
         'AIRSPEED':'Воздушная скорость','VIBRO':'Вибрация','GNSS_VEL':'Спутниковая скорость','BARO_ALT':'Баровысота'}


def make_journal(route, streams, nav, config):
    time = np.arange(int(np.floor(route['t'][-1]*10))+1)/10
    series = [time]
    columns = [dict(key='t_s', name='Время', unit='с', group='Время')]
    def append(key, name, unit, group, values):
        columns.append(dict(key=key,name=name,unit=unit,group=group))
        series.append(values)
    values = dict(route, climb=route['velocity'][:,2], soc_pct=100*route['soc'])
    values.update(zip(('roll','pitch','yaw'),np.rad2deg(route['euler']).T))
    for group, fields in STATE.items():
        for key, label, unit in fields:
            if key == 'saturated':
                indices = np.searchsorted(route['t'],time,side='right')-1
                data = values[key][indices]
            else:
                data = np.interp(time,route['t'],values[key])
            append(key,label,unit,group,data)
    for sid, stream in streams.items():
        # Последний полученный отсчёт. Потери сигнала и медленные каналы сохраняют свою семантику.
        idx = np.searchsorted(stream['t'], time, side='right')-1
        quality = stream['quality'][idx]
        kind = stream['spec']['type']
        for i, (component, unit) in enumerate(zip(COMPONENTS.get(kind,['value']), stream['units'])):
            key = sid+'_'+component
            append(key,sid+' · '+(NAMES[kind] if component=='value' else component),unit,sid,
                   np.where(quality==0,stream['values'][idx,i],np.nan))
        append(sid+'_q',sid+' · качество','код',sid,quality)
        append(sid+'_t',sid+' · время отсчёта','с',sid,stream['t'][idx])
    # Бортовой компьютер формирует диагностическое слово на каждом такте 10 Гц.
    # Биты независимы: два отказа могут наблюдаться одновременно.
    index = {column['key']:i for i,column in enumerate(columns)}
    gnss_lost = (series[index['GNSS1_q']] != 0) & (series[index['GNSS2_q']] != 0)
    limited = series[index['saturated']].astype(bool)
    empty = series[index['battery_left_wh']] <= 0
    faults = gnss_lost.astype(int) + 2*limited + 4*empty
    good = sum(series[index[sid+'_q']] == 0 for sid in streams)
    append('computer_flags','Биты: GNSS 1, привод 2, АКБ 4','код','Бортовой компьютер',faults)
    append('valid_channels','Достоверные каналы','шт.','Бортовой компьютер',good)
    env = config['environment']
    for axis,field in zip('ENU',env['magnetic_enu_ut']):
        external = np.full_like(time,field)
        if axis=='E':
            external += env['interference_ut']*np.sin(2*np.pi*env['interference_hz']*time)
        append('field_'+axis,'Внешнее поле '+axis,'мкТл','Магнитное поле',external)
    append('bus_field','Наводка по Z у MAG1','мкТл','Магнитное поле',
           series[index['bus_current']]*env['wire_coupling_ut_per_a'])
    if nav:
        for key,label in [('error','Ошибка БИНС с коррекцией'),('pure_error','Ошибка чистой БИНС')]:
            append(key,label,'м','Навигация',np.interp(time,nav['t'],nav[key]))
    return columns, np.column_stack(series)


def save_journal(directory, columns, values):
    directory = Path(directory)
    np.savetxt(directory/'telemetry_10hz.csv',values,delimiter=',',fmt='%.9g',
               header=','.join(c['key'] for c in columns),comments='')
    (directory/'telemetry_columns.json').write_text(json.dumps(columns,ensure_ascii=False,indent=2),encoding='utf-8')


def read_journal(directory):
    directory = Path(directory)
    columns = json.loads((directory/'telemetry_columns.json').read_text(encoding='utf-8'))
    path = directory/'telemetry_10hz.csv'
    opener = open
    if not path.exists():
        path = path.with_suffix('.csv.gz')
        opener = gzip.open
    with opener(path,'rt',encoding='utf-8') as handle:
        if next(csv.reader([handle.readline()])) != [c['key'] for c in columns]:
            raise ValueError('Заголовок таблицы не совпадает с описанием колонок')
        data = np.loadtxt(handle,delimiter=',',ndmin=2)
    return columns,data
