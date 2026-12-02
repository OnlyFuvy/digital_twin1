"""Локальный пульт воспроизведения с общей шкалой времени и журналом 10 Гц."""
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox, font
from concurrent.futures import ThreadPoolExecutor
import json
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from .config import ROOT, load_config, load_sensors, scenario
from .journal import read_journal
from .scene import route_scene, sensor_scene, attitude_view
from .plots import NAVY, TEAL, ORANGE

PAGE = 65
STEP_MS = 100
PLAY_LABEL = 'Запустить визуализацию · 0,1 с'


def chart_groups(columns, data):
    """Отобрать изменяющиеся измерения; полная запись доступна в таблице."""
    lookup = {field['key']: i for i, field in enumerate(columns)}
    ranges = ('LIDAR_FRONT_value', 'US_DOWN_value', 'RADAR_ALT_value')
    curated = {
        'Обзор': ('agl', 'speed', 'power_kw', 'fuel_kg'),
        'Полёт': ('z', 'terrain', 'agl', 'airspeed', 'climb', 'roll', 'pitch'),
        'Дальномеры': ranges,
        'Привод и управление': ('throttle_pct', 'actual_throttle_pct', 'rotor_rpm', 'rpm_error', 'rotor_torque_nm'),
        'Питание и среда': ('fuel_kg', 'bus_load_w', 'battery_power_w', 'soc_pct', 'temp_batt'),
        'Навигация': ('error', 'pure_error'),
    }
    for group in ('IMU1', 'MAG1', 'GNSS1', 'FUEL_FLOW', 'TEMP_IMU'):
        curated[group] = [field['key'] for field in columns if field['group'] == group
                          and not field['key'].endswith(('_q', '_t'))]
    charts = {}
    for group, keys in curated.items():
        selected = []
        for key in keys:
            if key not in lookup:
                continue
            idx = lookup[key]
            values = data[:, idx]
            finite = values[np.isfinite(values)]
            if finite.size and (finite.size != len(values) or
                                not np.allclose(finite, finite[0], rtol=1e-10, atol=1e-12)):
                selected.append(idx)
        if selected:
            charts[group] = selected
    return charts


def range_text(key, value):
    if np.isfinite(value):
        return f'{value:.2f} м'
    return ('нет отражения в пределах 200 м' if key == 'LIDAR_FRONT'
            else 'нет эха в диапазоне 0,3–5 м')


class Workbench:
    def __init__(self, root, directory):
        self.root=root
        root.title('ВТ-440 · Цифровой двойник')
        root.geometry('1240x800')
        root.minsize(800,550)
        self.heading_font=font.nametofont('TkDefaultFont').copy()
        self.heading_font.configure(size=13,weight='bold')
        self.title_font=self.heading_font.copy()
        self.title_font.configure(size=21)
        style=ttk.Style(root)
        if 'clam' in style.theme_names():style.theme_use('clam')
        style.configure('TNotebook.Tab',padding=(12,7))
        style.configure('Treeview',rowheight=25)
        style.configure('TButton',padding=(8,5))
        style.configure('Readout.TLabel',foreground=NAVY)
        root.option_add('*tearOff',False)
        self.executor=ThreadPoolExecutor(max_workers=1)
        self.playing=False
        self.job=None
        self.timer=None
        bar=ttk.Frame(root,padding=(16,10))
        bar.pack(fill='x')
        ttk.Label(bar,text='ВТ-440',font=self.title_font,foreground=NAVY).pack(side='left')
        self.status=ttk.Label(bar);self.status.pack(side='left',padx=18)
        self.run=ttk.Button(bar,text='Рассчитать',command=self.calculate);self.run.pack(side='right')
        ttk.Label(bar,text='Штатный полёт').pack(side='right',padx=8)
        self.book=ttk.Notebook(root);self.book.pack(fill='both',expand=True,padx=12)
        self.tabs=[]
        for title in ('Полёт в 3D','Датчики в 3D','Графики','Таблица 0,1 с','Параметры расчёта'):
            frame=ttk.Frame(self.book,padding=7);self.book.add(frame,text=title);self.tabs.append(frame)
        bar=ttk.Frame(root,padding=(14,8));bar.pack(side='bottom',fill='x',before=self.book)
        self.play=ttk.Button(bar,text=PLAY_LABEL,command=self.toggle);self.play.pack(side='left')
        for label,step in (('−0,1 с',-1),('+0,1 с',1)):
            ttk.Button(bar,text=label,command=lambda n=step:self.seek(self.i+n)).pack(side='left')
        ttk.Button(bar,text='В начало',command=lambda:self.seek(0)).pack(side='left',padx=5)
        self.scale=ttk.Scale(bar,command=self.scrub);self.scale.pack(side='left',fill='x',expand=True,padx=8)
        self.clock=ttk.Label(bar,width=18);self.clock.pack(side='right')
        self.load(directory)
        self.book.bind('<<NotebookTabChanged>>',lambda e:self.update_time())
        root.protocol('WM_DELETE_WINDOW',self.close)

    def load(self, directory):
        self.loading=True
        self.directory=Path(directory)
        self.report=json.loads((self.directory/'results.json').read_text(encoding='utf-8'))
        self.cols,self.data=read_journal(self.directory)
        self.keys={c['key']:i for i,c in enumerate(self.cols)}
        self.groups=list(dict.fromkeys(c['group'] for c in self.cols[1:]))
        self.time=self.data[:,0]
        self.i=0
        self.pause()
        self.scale.configure(from_=0,to=len(self.time)-1);self.scale.set(0)
        for tab in self.tabs:
            for widget in tab.winfo_children():widget.destroy()
        self.plots=[];self.last_page=None
        self.build_route()
        self.sensors_fig=Figure(figsize=(9,6))
        cfg=self.report['configuration']
        self.specs=self.report.get('sensor_layout') or load_sensors(cfg)
        self.sensor_group=self.selector(self.tabs[1],[c['id'] for c in self.specs],self.update_time)
        self.sensor_value=ttk.Label(self.sensor_group.master)
        self.sensor_value.pack(side='left',padx=12)
        sensor_scene(self.sensors_fig,self.specs)
        self.embed(self.sensors_fig,self.tabs[1])
        self.chart_fields=chart_groups(self.cols, self.data)
        self.chart_group=self.selector(self.tabs[2],list(self.chart_fields),self.draw_charts)
        self.chart_readout=ttk.Label(self.tabs[2],anchor='w',wraplength=1000)
        self.chart_readout.pack(fill='x',pady=3)
        self.chart_fig=Figure(figsize=(10,6),layout='constrained')
        self.chart_canvas=self.embed(self.chart_fig,self.tabs[2])
        self.chart_background=None
        self.chart_canvas.mpl_connect('draw_event',self.cache_chart)
        self.draw_charts()
        self.build_table()
        self.build_config(cfg)
        self.scale.set(0)
        state='Проверки пройдены' if self.report['passed'] else 'Отклонён · '+', '.join(k for k,v in self.report['checks'].items() if not v)
        self.status.configure(text=f"{self.report.get('scenario_label','')} {state}   ·   {cfg['environment']['temperature_c']:g} °C   ·   {cfg['vehicle']['fuel_kg']:g} кг")
        self.loading=False
        self.update_time()

    def embed(self, fig, parent):
        canvas=FigureCanvasTkAgg(fig,master=parent)
        toolbar=NavigationToolbar2Tk(canvas,parent,pack_toolbar=False)
        toolbar.pack(side='bottom',fill='x')
        canvas.get_tk_widget().pack(fill='both',expand=True)
        canvas.draw_idle()
        return canvas

    def selector(self, parent, options, action):
        bar=ttk.Frame(parent);bar.pack(fill='x')
        box=ttk.Combobox(bar,values=options,state='readonly',width=27);box.current(0);box.pack(side='left')
        box.bind('<<ComboboxSelected>>',lambda e:action())
        return box

    def build_route(self):
        parent=self.tabs[0]
        side=ttk.Frame(parent,padding=12);side.pack(side='right',fill='y')
        ttk.Label(side,text='Показания в момент времени',font=self.heading_font).pack(anchor='w')
        self.readout=ttk.Label(side,font='TkFixedFont',justify='left',style='Readout.TLabel');self.readout.pack(anchor='w',pady=10)
        self.route_fig=Figure(figsize=(8,5))
        ax=self.route_fig.add_axes([.02,.01,.96,.98],projection='3d')
        self.marker=route_scene(ax,*[self.data[::3,self.keys[k]] for k in ('x','y','z')],self.report['route']['obstacles'])
        self.attitude=attitude_view(self.route_fig)
        self.route_canvas=self.embed(self.route_fig,parent)

    def draw_charts(self):
        self.chart_background=None
        self.chart_fig.clear()
        group = self.chart_group.get()
        groups = {}
        for i in self.chart_fields.get(group, []):
            c = self.cols[i]
            panel = c['key'] if group in ('Обзор', 'Навигация') else c['unit']
            groups.setdefault(panel, []).append((i, c))
        self.plots=[]
        self.points=[]
        ncols = 1 if len(groups) <= 2 else 2
        nrows = (len(groups) + ncols - 1) // ncols
        for j,(unit,items) in enumerate(groups.items()):
            ax=self.chart_fig.add_subplot(nrows,ncols,j+1)
            for i,c in items:
                name=c['name'].split(' · ')[-1]
                line,=ax.plot(self.time,self.data[:,i],lw=.85,label=name)
                point,=ax.plot([],[],'o',color=line.get_color(),ms=6,mec='white',mew=.7,zorder=5,animated=True)
                self.points.append((i,point))
            ax.set(xlabel='Время, с',ylabel=items[0][1]['unit'])
            ax.legend(fontsize=7,ncol=2);ax.tick_params(labelsize=8);ax.grid(alpha=.16)
            if not any(np.isfinite(self.data[:,i]).any() for i,_ in items):
                ax.text(.5,.5,'Нет достоверных измерений',ha='center',transform=ax.transAxes)
            self.plots.append(ax.axvline(self.time[self.i],color=ORANGE,lw=1,animated=True))
        self.update_charts()

    def cache_chart(self,event):
        self.chart_background=self.chart_canvas.copy_from_bbox(self.chart_fig.bbox)
        self.paint_chart_markers()

    def paint_chart_markers(self):
        for line in self.plots:
            line.axes.draw_artist(line)
        for _,point in self.points:
            point.axes.draw_artist(point)

    def update_charts(self):
        t=self.time[self.i]
        readings=[]
        for line in self.plots:
            line.set_xdata([t,t])
        for i,point in self.points:
            value=self.data[self.i,i]
            point.set_data([t],[value])
            column=self.cols[i]
            value_text=f'{value:.5g} {column["unit"]}' if np.isfinite(value) else 'нет данных'
            readings.append(f'{column["name"]}: {value_text}')
        if self.chart_group.get() == 'Дальномеры':
            for sid in ('LIDAR_FRONT', 'US_DOWN'):
                idx = self.keys.get(sid + '_value')
                if idx is not None and not np.isfinite(self.data[self.i, idx]):
                    readings.append(sid + ' — ' + range_text(sid, np.nan))
        self.chart_readout.configure(text='    '.join(readings))
        if self.chart_background is None or self.chart_fig.stale:
            self.chart_canvas.draw_idle()
        else:
            self.chart_canvas.restore_region(self.chart_background)
            self.paint_chart_markers()
            self.chart_canvas.blit()

    def build_table(self):
        parent=self.tabs[3]
        self.table_group=self.selector(parent,['Все колонки']+self.groups,self.change_columns)
        bar=self.table_group.master
        ttk.Button(bar,text='‹ 65 строк',command=lambda:self.seek(self.i-PAGE)).pack(side='left',padx=5)
        ttk.Button(bar,text='65 строк ›',command=lambda:self.seek(self.i+PAGE)).pack(side='left')
        for label,seconds in (('−1 мин',-60),('+1 мин',60)):
            ttk.Button(bar,text=label,command=lambda s=seconds:self.jump_seconds(s)).pack(side='left',padx=3)
        ttk.Button(bar,text='Сохранить CSV',command=self.export).pack(side='right',padx=5)
        ttk.Label(parent,text='Качество: 0 — годен, 1 — сигнал потерян, 2 — вне диапазона').pack(anchor='w',pady=3)
        pane=ttk.Frame(parent);pane.pack(fill='both',expand=True,pady=7)
        self.table=ttk.Treeview(pane,show='headings',selectmode='browse')
        v=ttk.Scrollbar(pane,orient='vertical',command=self.table.yview)
        h=ttk.Scrollbar(pane,orient='horizontal',command=self.table.xview)
        self.table.configure(yscrollcommand=v.set,xscrollcommand=h.set)
        self.table.grid(row=0,column=0,sticky='nsew');v.grid(row=0,column=1,sticky='ns');h.grid(row=1,column=0,sticky='ew')
        pane.columnconfigure(0,weight=1);pane.rowconfigure(0,weight=1)
        self.table.bind('<Double-1>',self.jump_to_row)
        self.change_columns()

    def jump_seconds(self,seconds):
        target=round(self.time[self.i]+seconds,1)
        self.seek(int(np.searchsorted(self.time,target)))

    def jump_to_row(self,event):
        row=self.table.identify_row(event.y)
        if row:self.seek(int(row))

    def change_columns(self):
        group=self.table_group.get()
        self.visible=[i for i,c in enumerate(self.cols) if i==0 or group=='Все колонки' or c['group']==group]
        self.table.configure(columns=[self.cols[i]['key'] for i in self.visible])
        for i in self.visible:
            c=self.cols[i];label=f"{c['name']}, {c['unit']}"
            self.table.heading(c['key'],text=label)
            self.table.column(c['key'],width=max(85,8*len(label)),stretch=False,anchor='center')
        self.last_page=None
        self.update_table()

    def update_table(self):
        first=(self.i//PAGE)*PAGE
        if first!=self.last_page:
            self.table.delete(*self.table.get_children())
            for j in range(first,min(first+PAGE,len(self.time))):
                vals=['—' if not np.isfinite(v) else f'{v:.7g}' for v in self.data[j,self.visible]]
                self.table.insert('','end',iid=str(j),values=vals)
            self.last_page=first
        self.table.selection_set(str(self.i));self.table.see(str(self.i))

    def build_config(self,cfg):
        text=tk.Text(self.tabs[4],wrap='word',padx=14,pady=10,font='TkFixedFont')
        scroll=ttk.Scrollbar(self.tabs[4],command=text.yview);scroll.pack(side='right',fill='y')
        text.configure(yscrollcommand=scroll.set);text.pack(fill='both',expand=True)
        text.insert('end',json.dumps(cfg,ensure_ascii=False,indent=2));text.configure(state='disabled')

    def update_time(self):
        if self.loading:return
        t=self.time[self.i];r=self.data[self.i];k=self.keys
        self.clock.configure(text=f'{t:.1f} / {self.time[-1]:.1f} с')
        tab=self.book.index('current')
        if tab==0:
            self.marker.set_data_3d([r[k['x']]/1000],[r[k['y']]/1000],[r[k['z']]])
            self.attitude([r[k[f]] for f in ('roll','pitch','yaw')])
            fields=['agl','speed','climb','roll','pitch','yaw','throttle_pct','rotor_rpm','rotor_torque_nm','power_kw',
                    'fuel_kg','soc_pct','battery_used_wh','computer_w','computer_flags','ambient_c']
            self.readout.configure(text='\n'.join(f"{self.cols[k[f]]['name']}  {r[k[f]]:.2f} {self.cols[k[f]]['unit']}" for f in fields if f in k))
            self.route_canvas.draw_idle()
        elif tab==1:
            sid=self.sensor_group.get()
            items=[]
            for j,c in enumerate(self.cols):
                if c['group']==sid:
                    if sid in ('LIDAR_FRONT','US_DOWN') and c['key']==sid+'_value':
                        items.append(range_text(sid, r[j]))
                        continue
                    value=f'{r[j]:.5g}' if np.isfinite(r[j]) else '—'
                    items.append(f"{c['name'].split(' · ')[-1]} {value} {c['unit']}")
            self.sensor_value.configure(text='   '.join(items),wraplength=760)
        elif tab==2:
            self.update_charts()
        elif tab==3:self.update_table()

    def scrub(self,value):
        self.i=min(len(self.time)-1,max(0,round(float(value))))
        self.update_time()

    def seek(self,index):
        self.scale.set(min(len(self.time)-1,max(0,index)))

    def pause(self):
        self.playing=False;self.play.configure(text=PLAY_LABEL)
        if self.timer is not None:self.root.after_cancel(self.timer);self.timer=None

    def toggle(self):
        if self.playing:self.pause();return
        if self.i==len(self.time)-1:self.seek(0)
        self.playing=True;self.play.configure(text='Пауза')
        self.timer=self.root.after(STEP_MS,self.tick)

    def tick(self):
        self.timer=None
        if not self.playing:
            return
        self.seek(self.i+1)
        if self.i>=len(self.time)-1:self.pause()
        elif self.playing:self.timer=self.root.after(STEP_MS,self.tick)

    def export(self):
        path=filedialog.asksaveasfilename(defaultextension='.csv',initialfile='telemetry_10hz.csv')
        if path:
            np.savetxt(path,self.data,fmt='%.9g',delimiter=',',header=','.join(c['key'] for c in self.cols),comments='')

    def calculate(self):
        from .simulation import simulate
        self.pause();name='nominal'
        directory=ROOT/'results'/'run'/name
        self.run.configure(state='disabled');self.status.configure(text='Идёт расчёт…')
        self.job=self.executor.submit(simulate,scenario(load_config(),name),directory)
        def check():
            if not self.job.done():
                self.root.after(200,check);return
            self.run.configure(state='normal')
            try:
                self.job.result()
                self.job=None
                self.load(directory)
            except Exception as exc:
                self.status.configure(text='Ошибка расчёта');messagebox.showerror('Расчёт',str(exc))
        self.root.after(200,check)

    def close(self):
        self.pause();self.executor.shutdown(wait=False,cancel_futures=True);self.root.destroy()


def open_workbench(directory):
    root=tk.Tk()
    Workbench(root,directory)
    root.mainloop()
