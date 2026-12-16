"""Live Chinese-language presentation dashboard for the Office inspection demo."""

from collections import deque
from io import BytesIO
import json
import math
from pathlib import Path
import signal
import tkinter as tk

from PIL import Image, ImageOps
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from dual_inspection.office import BAYS, HOMES, ROUTES, STATIONS


BG = '#111722'
SURFACE = '#1c2634'
PANEL = '#223040'
WHITE = '#eff4fa'
MUTED = '#b2c2d2'
GOLD = '#efbc55'
GREEN = '#60d9a6'
BLUE = '#63bdf9'
RED = '#ff7c70'
ROBOTS = {'robot1': ('01', BLUE), 'robot2': ('02', '#ffa466')}
FONT = 'Noto Sans CJK SC'
NEAREST = getattr(Image, 'Resampling', Image).NEAREST
PHASES = {
    'initializing': '启动中', 'idle': '待命', 'going_to_station': '前往巡检点',
    'inspecting': '到点核验', 'going_to_bay': '前往候车点', 'waiting_for_route': '等待调度',
    'waiting_for_corridor': '等待主通道', 'approaching_corridor': '前往主通道入口',
    'approaching_bypass': '前往绕行入口', 'crossing_corridor': '通过主通道',
    'crossing_bypass': '沿南侧绕行', 'confirming_exit': '确认驶离',
}


class Dashboard(Node):
    def __init__(self, window):
        super().__init__('inspection_dashboard')
        self.window = window
        self.shutdown_requested = False
        self.rendered = set()
        self.pending = None
        self.status = {}
        self.trails = {name: deque(maxlen=700) for name in ROBOTS}
        map_file = Path(self.declare_parameter('map_file', '').value)
        self.auto_inject = self.declare_parameter('auto_inject', True).value
        setup = yaml.safe_load(map_file.read_text())
        image = Image.open(map_file.parent / setup['image']).convert('L')
        # Dark walls on a high-contrast map with subdued free space.
        self.image = ImageOps.colorize(image, black='#1c2937', white='#526475')
        self.ox, self.oy, _ = setup['origin']
        self.resolution = setup['resolution']
        self.map_size = None
        self.photo = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/inspection/status', self.on_status, qos)
        self.client = self.create_client(Trigger, '/inspection/request_priority')
        self.build_window()
        self.set_status()
        window.update_idletasks()
        window.deiconify()
        window.protocol('WM_DELETE_WINDOW', self.close)
        window.after(25, self.poll)

    def close(self):
        self.window.destroy()

    def build_window(self):
        w = self.window
        w.title('Office 双机器人巡检')
        w.configure(bg=BG)
        screen_width, screen_height = w.winfo_screenwidth(), w.winfo_screenheight()
        width, height = min(1280, screen_width - 40), min(800, screen_height - 75)
        left, top = (screen_width - width) // 2, (screen_height - height) // 2
        w.geometry(f'{width}x{height}+{left}+{top}')
        w.minsize(900, 600)
        header = tk.Frame(w, bg=BG, padx=22, pady=12)
        header.pack(fill='x')
        self.label(header, 'Office 双机器人巡检', 22, bold=True, bg=BG).pack(side='left')
        self.headline = self.label(header, '', 14, fg=GREEN, bg=BG)
        self.headline.pack(side='right')

        body = tk.Frame(w, bg=BG, padx=16, pady=4)
        body.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(body, bg=SURFACE, bd=0, highlightthickness=0, width=560)
        self.canvas.pack(side='left', fill='both', expand=True)
        self.canvas.bind('<Configure>', lambda _: self.draw_map())

        right = tk.Frame(body, bg=BG)
        right.pack(side='right', fill='y', padx=(12, 0))
        self.robot_cards = {}
        for name, (number, color) in ROBOTS.items():
            card = self.card(right, 88)
            self.label(card, f'机器人 {number}    /{name}', 12, fg=color, bg=PANEL, bold=True).pack(anchor='w')
            state = self.label(card, '', 11, bg=PANEL)
            state.pack(anchor='w', pady=(2, 0))
            queue = self.label(card, '', 10, fg=MUTED, bg=PANEL)
            queue.pack(anchor='w')
            self.robot_cards[name] = (state, queue)

        card = self.card(right, 126 if self.auto_inject else 151)
        self.label(card, 'E3 设备间加检', 12, bold=True, bg=PANEL).pack(anchor='w')
        self.priority_text = self.label(card, '', 11, bg=PANEL)
        self.priority_text.pack(anchor='w', pady=(2, 0))
        self.priority_cost = self.label(card, '', 10, fg=MUTED, bg=PANEL)
        self.priority_cost.pack(anchor='w')
        self.button = tk.Button(card, text='下发 E3 加检', font=(FONT, 10, 'bold'),
                                bg=GOLD, fg=BG, activebackground='#ffe0a2',
                                relief='flat', padx=12, command=self.request_priority)
        if not self.auto_inject:
            self.button.pack(anchor='w', pady=(4, 0))
        self.request_result = self.label(card, '', 10, fg=GOLD, bg=PANEL)
        self.request_result.pack(anchor='w')

        card = self.card(right, 119)
        self.label(card, '共享通道调度', 12, bold=True, bg=PANEL).pack(anchor='w')
        self.corridor = self.label(card, '', 10, fg=GOLD, bg=PANEL)
        self.corridor.pack(anchor='w', pady=(2, 0))
        self.traffic = self.label(card, '', 11, bg=PANEL)
        self.traffic.pack(anchor='w')
        self.traffic_cost = self.label(card, '', 10, fg=MUTED, bg=PANEL)
        self.traffic_cost.pack(anchor='w')
        self.footer = self.label(w, '', 11, fg=MUTED, bg=BG)
        self.footer.pack(fill='x', padx=22, pady=7)

    @staticmethod
    def label(parent, text, size, fg=WHITE, bg=SURFACE, bold=False):
        return tk.Label(parent, text=text, anchor='w', justify='left', fg=fg, bg=bg,
                        font=(FONT, size, 'bold' if bold else 'normal'))

    @staticmethod
    def card(parent, height):
        outer = tk.Frame(parent, bg=PANEL, width=325, height=height, padx=13, pady=7)
        outer.pack(fill='x', pady=(0, 8))
        outer.pack_propagate(False)
        return outer

    def request_priority(self):
        if self.pending is not None or not self.client.service_is_ready():
            return
        self.request_result.configure(text='正在提交加检')
        self.pending = self.client.call_async(Trigger.Request())
        self.pending.add_done_callback(self.on_request)
        self.set_status()

    def on_request(self, future):
        try:
            response = future.result()
            message = '加检已提交' if response.success else '当前任务已接收加检或已结束'
        except Exception as error:
            self.get_logger().warning(str(error))
            message = '提交失败，请重试'
        self.pending = None
        self.request_result.configure(text=message)
        self.set_status()

    def poll(self):
        if self.shutdown_requested or not rclpy.ok():
            self.close()
            return
        rclpy.spin_once(self, timeout_sec=0.0)
        self.window.after(25, self.poll)

    def on_status(self, message):
        self.status = json.loads(message.data)
        for name, robot in self.status['robots'].items():
            if not self.status.get('ready'):
                continue
            points = self.trails[name]
            position = robot['position']
            if position and (not points or math.dist(points[-1], position) >= 0.08):
                points.append(position)
        self.set_status()
        self.draw_map()
        milestones = {
            'live status': True,
            'priority decision': bool(self.status.get('priority')),
            'traffic decision': bool(self.status.get('traffic_decision')),
            'mission complete': self.status.get('finished'),
        }
        for milestone, visible in milestones.items():
            if visible and milestone not in self.rendered:
                self.rendered.add(milestone)
                self.get_logger().info(f'Dashboard rendered {milestone}')

    def set_status(self):
        data = self.status
        completed = set(data.get('completed', []))
        done = len(completed.intersection(STATIONS))
        active = data.get('ready') and not (data['finished'] or data['stopped'])
        if data.get('stopped'):
            headline, color = '任务中止', RED
        elif data.get('finished'):
            headline, color = '巡检完成 · 双车归位', GREEN
        elif data.get('start_in_seconds') is not None:
            headline, color = f'双车就绪 · {math.ceil(data["start_in_seconds"])} 秒后开始', GREEN
        else:
            headline, color = ('巡检进行中', BLUE) if active else ('等待双车就绪', MUTED)
        if data.get('ready'):
            headline += f'    {data.get("elapsed_seconds", 0):.1f} s'
        self.headline.configure(text=headline, fg=color)
        self.footer.configure(text=f'巡检点 {done} / {len(STATIONS)}    ·    已归位 {len(completed.intersection(HOMES))} / 2')
        def names(name):
            return f'机器人 {ROBOTS[name][0]}'

        def station_label(station):
            return '返回起点' if station in HOMES else station or '—'

        for name, (state_text, queue_text) in self.robot_cards.items():
            robot = data.get('robots', {}).get(name, {})
            phase = '已归位' if name in completed else PHASES.get(robot.get('phase'), '等待就绪')
            task = station_label(robot.get('task'))
            state = f'{phase}    {task}' if task != '—' else phase
            if robot.get('hold_seconds') is not None:
                state += f'    剩 {math.ceil(robot["hold_seconds"])} s'
            state_text.configure(text=state)
            queue = '  ›  '.join(station_label(task) for task in robot.get('queue', []))
            queue_text.configure(text='队列  ' + queue if queue else '队列空闲')
        priority = data.get('priority')
        if priority:
            robot = names(priority['robot'])
            response = data.get('priority_response_seconds')
            self.priority_text.configure(text=f'{robot} 接单' if response is None else f'{robot} 已完成 E3')
            costs = priority['estimate_seconds']
            self.priority_cost.configure(text=f'预计完成    01  {costs["robot1"]:.1f} s    02  {costs["robot2"]:.1f} s')
            if response is not None:
                self.request_result.configure(text=f'实测加检响应用时 {response:.1f} s')
        else:
            self.priority_text.configure(text='等待自动下发' if self.auto_inject else '等待现场下发')
        self.button.configure(state='normal' if active and not priority and self.pending is None else 'disabled')
        owner = data.get('corridor')
        self.corridor.configure(text=f'主通道    {names(owner)} 占用' if owner else '主通道    空闲')
        decision = data.get('traffic_decision')
        if decision:
            route = '改走南侧' if decision['decision'] == 'bypass' else '在候车点等待'
            self.traffic.configure(text=f'{names(decision["robot"])} {route}')
            detour = decision['detour_seconds']
            extra = f'多用 {detour:.1f} s' if detour >= 0 else f'省 {-detour:.1f} s'
            self.traffic_cost.configure(text=f'决策时预计    等待 {decision["wait_seconds"]:.1f} s    绕行{extra}')
        else:
            self.traffic.configure(text='等待跨区车辆申请通行')

    def draw_map(self):
        c = self.canvas
        width, height = c.winfo_width(), c.winfo_height()
        if width < 20 or height < 20:
            return
        z = min((width - 34) / self.image.width, (height - 82) / self.image.height)
        size = tuple(round(dimension * z) for dimension in self.image.size)
        if size != self.map_size:
            with BytesIO() as raster:
                self.image.resize(size, NEAREST).save(raster, format='PPM')
                self.photo = tk.PhotoImage(data=raster.getvalue(), format='PPM')
            self.map_size = size
        left, top = (width - size[0]) / 2, 41 + (height - 76 - size[1]) / 2

        def project(x, y):
            return left + (x - self.ox) * z / self.resolution, top + size[1] - (y - self.oy) * z / self.resolution

        c.delete('all')
        c.create_image(left, top, image=self.photo, anchor='nw')
        c.create_text(20, 22, text='L1 办公楼', anchor='w', fill=WHITE, font=(FONT, 13, 'bold'))
        for name, route in ROUTES.items():
            color = GOLD if name == 'corridor' else BLUE
            a, b = [project(*point) for point in route]
            c.create_line(*a, *b, width=5, fill=color, capstyle='round')
        completed = self.status.get('completed', [])
        for name, (x, y, _) in STATIONS.items():
            cx, cy = project(x, y)
            color = GREEN if name in completed else RED if name == 'E3' else WHITE
            c.create_oval(cx-5, cy-5, cx+5, cy+5, fill=color, outline=BG, width=2)
            c.create_text(cx+8, cy-8, text=name, anchor='sw', fill=color, font=(FONT, 10, 'bold'))
        for name, (number, color) in ROBOTS.items():
            for bays in BAYS.values():
                x, y = project(*bays[name][:2])
                c.create_rectangle(x-4, y-4, x+4, y+4, outline=color, width=2)
            points = self.trails[name]
            if len(points) > 1:
                c.create_line(*[pixel for point in points for pixel in project(*point)],
                              fill=color, width=2, capstyle='round')
            if not self.status.get('ready') and self.status.get('start_in_seconds') is None:
                continue
            position = self.status.get('robots', {}).get(name, {}).get('position')
            if position is None:
                continue
            x, y = project(*position)
            c.create_oval(x-12, y-12, x+12, y+12, fill=color, outline=WHITE, width=2)
            c.create_text(x, y, text=number, fill=BG, font=(FONT, 9, 'bold'))
        c.create_text(20, height-17, anchor='w', fill=MUTED, font=(FONT, 10),
                      text='黄色 主通道    蓝色 南侧绕行    方框 候车点    绿色 已完成')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    window = tk.Tk()
    window.withdraw()
    dashboard = Dashboard(window)

    def request_close(_signum, _frame):
        dashboard.shutdown_requested = True

    signal.signal(signal.SIGINT, request_close)
    signal.signal(signal.SIGTERM, request_close)
    try:
        window.mainloop()
    finally:
        dashboard.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
