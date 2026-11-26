"""Пространственные виды маршрута и отсека оборудования в связанных осях."""
from collections import defaultdict
import numpy as np
from matplotlib import pyplot as plt
from mpl_toolkits.mplot3d import proj3d
from .route import terrain
from .journal import NAMES
from .plots import TEAL, NAVY, ORANGE

SENSOR_LABELS = {
    'GNSS': 'Спутниковый приёмник', 'BARO': 'Барометр', 'MAG': 'Магнитометр',
    'ULTRASOUND': 'Ультразвуковой дальномер', 'LIDAR_FRONT': 'Передний лидар',
    'RADAR_ALT': 'Радиовысотомер', 'RPM': 'Датчик оборотов двигателя',
    'FUEL': 'Расходомер топлива', 'VIBRO': 'Датчик вибрации',
    'TEMP_BATT': 'Температура АКБ', 'TEMP_IMU': 'Температура инерциального модуля',
}



def route_scene(ax, x, y, z, obstacles):
    gx, gy = np.meshgrid(np.linspace(x.min(), x.max(), 72), np.linspace(y.min()-550, y.max()+550, 28))
    ax.plot_surface(gx/1000,gy/1000,terrain(gx,gy),cmap='YlGn',alpha=.46,linewidth=0)
    ax.plot(x/1000,y/1000,z,color=TEAL,lw=2.1)
    for ob in obstacles:
        ox,oy=ob['x_m'],ob['y_m']
        ax.text(ox/1000,oy/1000,terrain(ox,oy)+ob['height_m'],str(ob['id']),color=NAVY)
    marker,=ax.plot([x[0]/1000],[y[0]/1000],[z[0]],'o',color=ORANGE,markersize=7)
    ax.set(xlabel='Восток, км',ylabel='Север, км',zlabel='AMSL, м')
    ax.set_box_aspect((3.2,1.5,1))
    ax.view_init(28,-66)
    return marker


def sensor_scene(fig, specs):
    ax=fig.add_axes([.25,.12,.50,.74],projection='3d')
    # Полупрозрачная оболочка показывает ориентацию отсека. Точки берутся из конфигурации.
    u,v=np.meshgrid(np.linspace(0,2*np.pi,32),np.linspace(0,np.pi,15))
    ax.plot_wireframe(.42*np.cos(u)*np.sin(v),.22*np.sin(u)*np.sin(v),.28*np.cos(v),
                      color='#95a8b2',alpha=.22,rstride=3,cstride=4,linewidth=.6)
    groups=defaultdict(list)
    for spec in specs:
        kind = spec['type']
        name = SENSOR_LABELS.get(spec['id']) or SENSOR_LABELS.get(kind) or NAMES.get(kind, 'Архивный канал')
        groups[tuple(spec[k] for k in ('x','y','z'))].append(f"{spec['id']} ({name})")
    points=np.array(list(groups))
    ax.scatter(*points.T,s=30,color=TEAL,depthshade=False)
    ax.set(xlabel='X вперёд, м',ylabel='Y влево, м',zlabel='Z вверх, м')
    ax.set_box_aspect((1.6,1,1.5));ax.view_init(23,-59)
    notes = []
    for point, names in groups.items():
        note=ax.annotate('\n'.join(names),xy=(0,0),xycoords='data',xytext=(0,0),
                         textcoords=fig.transFigure,va='center',fontsize=8,color=NAVY,
                         annotation_clip=False,arrowprops=dict(arrowstyle='-',color='#869aa2',lw=.65))
        notes.append(note)
    def position_labels(event=None):
        px,py,_=proj3d.proj_transform(*points.T,ax.get_proj())
        ordered=np.argsort(px)
        for side,indices in enumerate(np.array_split(ordered,2)):
            indices=indices[np.argsort(py[indices])]
            counts=[len(groups[tuple(points[i])])+0.8 for i in indices]
            cursor=.11
            for i,count in zip(indices,counts):
                height=.79*count/sum(counts)
                notes[i].xy=(px[i],py[i])
                notes[i].set_position((.025 if side==0 else .975, cursor+height/2))
                cursor+=height
                notes[i].set_ha('left' if side==0 else 'right')
    position_labels()
    fig.canvas.mpl_connect('motion_notify_event',lambda event: position_labels() if event.button else None)
    fig.canvas.mpl_connect('button_release_event',position_labels)
    return ax


def save_scenes(route, specs, directory):
    fig=plt.figure(figsize=(10.5,5.8))
    ax=fig.add_subplot(projection='3d')
    route_scene(ax,*[route[k] for k in ('x','y','z')],route['obstacles'])
    fig.savefig(directory/'terrain_3d.png',dpi=145,bbox_inches='tight')
    plt.close(fig)
    fig=plt.figure(figsize=(11.2,6.6));sensor_scene(fig,specs)
    fig.suptitle('Размещение каналов относительно центра масс',color=NAVY)
    fig.text(.5,.03,'Совпадающие координаты подписаны вместе. Контур отсека условный.',ha='center',fontsize=10)
    fig.savefig(directory/'sensors_3d.png',dpi=150)
    plt.close(fig)


def attitude_view(fig):
    """Условная фигурка в связанных осях, размеры приведены к радиусу винта."""
    from .sensors import rotations
    ax=fig.add_axes([.018,.60,.26,.31],projection='3d',facecolor='#f4f8fa')
    ax.set(xlim=(-1.25,1.25),ylim=(-1.1,1.1),zlim=(-.65,.65))
    ax.set_box_aspect((2.5,2.2,1.3));ax.view_init(20,-65);ax.set_axis_off()
    ax.set_title('Положение корпуса',fontsize=10,color=NAVY,pad=0)
    pieces=[
        ([(.58,0,0),(.2,.24,.21),(-.4,.2,.12),(-.48,0,-.12),(.29,0,-.22),(.58,0,0)],TEAL),
        ([(.58,0,0),(.2,-.24,.21),(-.4,-.2,.12),(-.48,0,-.12)],TEAL),
        ([(-.32,0,.02),(-1.1,0,.16),(-1.12,0,.43)],NAVY),
        ([(0,0,.1),(0,0,.32)],NAVY),
        ([(-.94,0,.32),(.94,0,.32)],NAVY),
        ([(0,-.94,.32),(0,.94,.32)],NAVY)]
    lines=[ax.plot([],[],[],lw=2,color=color)[0] for _,color in pieces]
    def update(angles_deg):
        rotation=rotations(np.deg2rad(np.array([angles_deg])))[0]
        for line,(points,_) in zip(lines,pieces):
            line.set_data_3d(*(rotation@np.asarray(points).T))
    return update
