"""ASA-Lab Analyzer PRO — research prototype.
ESP32 firmware protocol: DATA,t,h,mode,r,g,b,c,G_over_C_percent,uno_online,optical_ready
The original 11-field frame and extended 21-field thermal frame are accepted.
Optional setpoint commands sent via ESP32; confirmed by live Arduino telemetry.
"""
import csv
import json
import math
import queue
import statistics
import secrets
import threading
import time
import urllib.request
import urllib.error
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit('Missing dependency: py -m pip install pyserial openpyxl')

APP_VERSION = 'SW3 Adaptive'
HEADERS = ['Timestamp', 'Sample_ID', 'Notes', 'Temperature_C', 'Humidity_percent',
           'State_code', 'State', 'Red', 'Green', 'Blue', 'Clear', 'G_over_C_percent',
           'Uno_connected', 'Optical_ready', 'Absorbance_est', 'SA_est_mg_L', 'Target_C', 'PWM', 'Mist_ON', 'Experiment_elapsed_s', 'Target_RH_percent']
STATES = {0:'NORMAL', 3:'SENSOR FAULT', 4:'HIGH TEMPERATURE',
          5:'HIGH HUMIDITY', 6:'CRITICAL', 7:'LOW TEMPERATURE',
          8:'STOPPED', 9:'BOOST', 10:'PID', 11:'PID - RH ERROR', 12:'BOOST - RH ERROR'}
BG, PAPER, INK, DIM, GREEN, RED, GOLD, BORDER = (
    '#f4f5f2', '#ffffff', '#263329', '#67766a', '#357a50', '#bb463f', '#a57727', '#d4dbd2')


def finite(v):
    return isinstance(v, (int, float)) and math.isfinite(v)


def number(v):
    try:
        n = float(v)
        return n if finite(n) else float('nan')
    except (TypeError, ValueError):
        return float('nan')


def parse_data(raw):
    if not raw.startswith('DATA,'):
        return None
    fields = raw.strip().split(',')
    if len(fields) not in (11, 21, 24):
        return None
    try:
        values = [int(fields[i]) for i in (3, 4, 5, 6, 7, 9, 10)]
        mode, r, g, b, c, online, optical = values
        if any(v < 0 or v > 65535 for v in (r, g, b, c)) or online not in (0,1) or optical not in (0,1):
            return None
        data = dict(t=number(fields[1]), h=number(fields[2]), mode=mode,
                    r=r, g=g, b=b, c=c, ratio=number(fields[8]),
                    online=online, optical=optical)
        if len(fields)>=21:
            pwm,mist,elapsed,next_sample,eid,seconds,enabled = (int(fields[i]) for i in (13,14,15,16,17,19,20))
            if not 0<=pwm<=255 or mist not in (0,1) or enabled not in (0,1) or eid<0 or seconds<0:
                return None
            data.update(target=number(fields[11]),rh_target=number(fields[12]),pwm=pwm,mist=mist,
                        elapsed=elapsed,next_sample=next_sample,event_id=eid,event=fields[18],
                        uno_seconds=seconds,optical_enabled=enabled)
        if len(fields)==24:
            ack_id,ready=int(fields[21]),int(fields[23]);result=fields[22]
            if not 0<=ack_id<=0xffffffff or ready not in (0,1) or not result or any(c not in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ_' for c in result):return None
            data.update(ack_id=ack_id,ack_result=result,control_ready=bool(ready))
        return data
    except ValueError:
        return None


def absorbance(signal_ratio, blank_ratio):
    if not (finite(signal_ratio) and finite(blank_ratio)) or signal_ratio <= 0 or blank_ratio <= 0:
        return None
    return -math.log10(signal_ratio / blank_ratio)


def linear_fit(points):
    if len(points) < 3 or len({x for x, _ in points}) < 3:
        raise ValueError('At least three DISTINCT, KNOWN concentrations are required.')
    xs, ys = zip(*points)
    xm, ym = statistics.mean(xs), statistics.mean(ys)
    xx = sum((x-xm)**2 for x in xs)
    if xx <= 0:
        raise ValueError('Concentration range is too narrow.')
    slope = sum((x-xm)*(y-ym) for x, y in points)/xx
    intercept = ym-slope*xm
    total = sum((y-ym)**2 for y in ys)
    if total <= 1e-15 or abs(slope) < 1e-10:
        raise ValueError('Response does not change meaningfully with concentration.')
    residual = sum((y-(slope*x+intercept))**2 for x, y in points)
    return slope, intercept, 1-residual/total


def pretty(v, decimals=2):
    return f'{v:.{decimals}f}' if finite(v) else '—'


class Analyzer:
    def __init__(self, root):
        self.root = root
        root.title('ASA-Lab Analyzer PRO | Optical Laboratory')
        root.geometry('1120x800')
        root.minsize(880, 630)
        root.configure(bg=BG)
        self.q = queue.Queue(maxsize=1200)
        self.port_var = tk.StringVar()
        self.connection_mode = tk.StringVar(value='Wi-Fi')
        self.wifi_ip = tk.StringVar(value='192.168.4.1')
        self.status = tk.StringVar(value='Offline — choose Wi-Fi or USB')
        self.sample_id = tk.StringVar(value='S-001')
        self.notes = tk.StringVar()
        self.conc = tk.StringVar(value='')
        self.auto_seconds = tk.StringVar(value='2')
        self.graph_kind = tk.StringVar(value='Temperature (°C)')
        self.live = {k: tk.StringVar(value='—') for k in
                     ('t','h','r','g','b','c','ratio','a','sa','state','link','optical')}
        self.target_entry = tk.StringVar(value='25.0')
        self.rh_entry = tk.StringVar(value='65.0')
        self.target_status = tk.StringVar(value='Actual target: —')
        self.pending_target = None
        self.target_notice = ""
        self.current = None
        self.current_at = 0
        self.serial_port = None
        self.reader_thread = None
        self.connection_name = ''
        self.reader_stop = threading.Event()
        self.connected = False
        self.recording = False
        self.last_record = 0
        self.rows = []
        self.recent = deque(maxlen=600)
        self.history = deque(maxlen=600)
        self.blank = None
        self.standards = []  # {concentration, absorbance, ratio, time}
        self.fit_params = None  # (slope, intercept, r2)
        self.last_state = None
        self.last_thermal_event = None
        self.last_uno_seconds = None
        self.session_events = []
        self.calibration_dirty = False
        self._style()
        self._build()
        self.refresh_ports()
        root.after(140, self.poll)
        root.after(1100, self.tick)
        root.protocol('WM_DELETE_WINDOW', self.close)

    def _style(self):
        st=ttk.Style(self.root)
        st.theme_use('clam')
        st.configure('TFrame', background=BG)
        st.configure('Card.TFrame', background=PAPER)
        st.configure('TLabel', background=BG, foreground=INK, font=('Segoe UI', 10))
        st.configure('Card.TLabel', background=PAPER, foreground=INK, font=('Segoe UI', 10))
        st.configure('Title.TLabel', background=BG, foreground=INK, font=('Segoe UI Semibold', 19))
        st.configure('Sub.TLabel', background=BG, foreground=DIM, font=('Segoe UI', 9))
        st.configure('Metric.TLabel', background=PAPER, foreground=INK, font=('Segoe UI Semibold', 22))
        st.configure('MetricName.TLabel', background=PAPER, foreground=DIM, font=('Segoe UI', 9))
        st.configure('TButton', font=('Segoe UI', 9), padding=(10,7))
        st.configure('TNotebook', background=BG)
        st.configure('TNotebook.Tab', font=('Segoe UI', 10), padding=(16,10))
        st.configure('Treeview', rowheight=26, font=('Segoe UI',9))
        st.configure('Treeview.Heading', font=('Segoe UI Semibold',9))

    def _build(self):
        top=ttk.Frame(self.root,padding=(16,12,16,8));top.pack(fill='x')
        ttk.Label(top,text='ASA-Lab Analyzer',style='Title.TLabel').pack(side='left',padx=(0,20))
        ttk.Label(top,text='Connection:').pack(side='left',padx=(0,4))
        self.mode_box=ttk.Combobox(top,textvariable=self.connection_mode,
                                  values=['Wi-Fi','USB'],state='readonly',width=7)
        self.mode_box.pack(side='left',padx=(0,6))
        self.mode_box.bind('<<ComboboxSelected>>',self.update_connection_ui)
        self.wifi_label=ttk.Label(top,text='ESP32 IP:')
        self.wifi_label.pack(side='left')
        self.wifi_entry=ttk.Entry(top,textvariable=self.wifi_ip,width=15)
        self.wifi_entry.pack(side='left',padx=(5,6))
        self.port_box=ttk.Combobox(top,textvariable=self.port_var,state='readonly',width=10)
        self.refresh_btn=ttk.Button(top,text='Refresh ports',command=self.refresh_ports)
        self.conn_btn=ttk.Button(top,text='Connect Wi-Fi',command=self.toggle)
        self.conn_btn.pack(side='left',padx=3)
        ttk.Label(top,text='Live data • Setpoint control',style='Sub.TLabel').pack(side='right')
        self.update_connection_ui()

        self.tabs=ttk.Notebook(self.root)
        self.tabs.pack(fill='both',expand=True,padx=14,pady=(0,8))
        live=ttk.Frame(self.tabs,padding=14)
        calibration=ttk.Frame(self.tabs,padding=14)
        results=ttk.Frame(self.tabs,padding=14)
        events=ttk.Frame(self.tabs,padding=14)
        self.tabs.add(live,text='Live measurement')
        self.tabs.add(calibration,text='Calibration')
        self.tabs.add(results,text='Samples & export')
        self.tabs.add(events,text='Events & guide')
        self._build_live(live)
        self._build_calibration(calibration)
        self._build_results(results)
        self._build_events(events)
        ttk.Label(self.root,textvariable=self.status,padding=(15,6)).pack(fill='x')

    def _build_live(self, parent):
        ttk.Label(parent,text='Live measurement · Thermal & Optical',style='Title.TLabel').pack(anchor='w',pady=(0,7))
        ttk.Label(parent,text='Data from ESP32 via Wi-Fi or USB  |  monitoring and environmental setpoint control',style='Sub.TLabel').pack(anchor='w',pady=(0,10))
        cards=ttk.Frame(parent);cards.pack(fill='x')
        metrics=[('RED','r'),('GREEN','g'),('BLUE','b'),('CLEAR','c'),('G / C (%)','ratio'),('Absorbance*','a')]
        for i,(label,key) in enumerate(metrics):
            card=ttk.Frame(cards,style='Card.TFrame',padding=(15,11))
            card.grid(row=i//3,column=i%3,sticky='nsew',padx=4,pady=4)
            cards.columnconfigure(i%3,weight=1)
            ttk.Label(card,text=label,style='MetricName.TLabel').pack(anchor='w')
            ttk.Label(card,textvariable=self.live[key],style='Metric.TLabel').pack(anchor='w',pady=(4,0))
        row=ttk.Frame(parent);row.pack(fill='x',pady=(12,6))
        for label,key in [('TEMP °C','t'),('HUMIDITY %','h'),('STORAGE','state'),('SA mg/L*','sa')]:
            f=ttk.Frame(row,style='Card.TFrame',padding=9);f.pack(side='left',expand=True,fill='x',padx=4)
            ttk.Label(f,text=label,style='MetricName.TLabel').pack(anchor='w')
            ttk.Label(f,textvariable=self.live[key],style='Card.TLabel').pack(anchor='w')
        indicators=ttk.Frame(parent);indicators.pack(fill='x',pady=(3,5))
        ttk.Label(indicators,text='UNO:').pack(side='left')
        ttk.Label(indicators,textvariable=self.live['link']).pack(side='left',padx=(0,18))
        ttk.Label(indicators,text='OPTICAL:').pack(side='left')
        ttk.Label(indicators,textvariable=self.live['optical']).pack(side='left')
        setrow=ttk.Frame(parent);setrow.pack(fill='x',pady=(3,3))
        ttk.Label(setrow,text='Target °C (25–45):').pack(side='left')
        ttk.Entry(setrow,textvariable=self.target_entry,width=8).pack(side='left',padx=5)
        self.target_btn=ttk.Button(setrow,text='Apply target',command=self.set_target,state='disabled')
        self.target_btn.pack(side='left')
        self.start_btn=ttk.Button(setrow,text='START',command=lambda:self.request_control('START'),state='disabled')
        self.start_btn.pack(side='left',padx=(8,3))
        self.stop_btn=ttk.Button(setrow,text='STOP',command=lambda:self.request_control('STOP'),state='disabled')
        self.stop_btn.pack(side='left',padx=3)
        ttk.Label(setrow,textvariable=self.target_status,style='Sub.TLabel',wraplength=420).pack(side='left',padx=10)
        rhrow=ttk.Frame(parent);rhrow.pack(fill='x',pady=(3,3))
        ttk.Label(rhrow,text='Target RH % (40–80):').pack(side='left')
        ttk.Entry(rhrow,textvariable=self.rh_entry,width=8).pack(side='left',padx=5)
        self.rh_btn=ttk.Button(rhrow,text='Apply RH',command=self.set_rh,state='disabled')
        self.rh_btn.pack(side='left')
        controls=ttk.Frame(parent);controls.pack(fill='x',pady=(5,2))
        ttk.Label(controls,text='Graph:').pack(side='left',padx=(0,5))
        cb=ttk.Combobox(controls,textvariable=self.graph_kind,state='readonly',width=25,
                        values=['Optical G/C (%)','Absorbance (estimated)','Temperature (°C)','Humidity (%)'])
        cb.pack(side='left');cb.bind('<<ComboboxSelected>>',lambda e:self.draw_graph())
        ttk.Button(controls,text='Clear trend',command=self.clear_trend).pack(side='right')
        self.chart=tk.Canvas(parent,height=245,bg=PAPER,highlightthickness=1,highlightbackground=BORDER)
        self.chart.pack(fill='both',expand=True,pady=(6,6))
        self.chart.bind('<Configure>',lambda e:self.draw_graph())
        ttk.Label(parent,text='*Absorbance requires a matched blank. SA concentration requires validated known standards; shown estimates are research-only.',style='Sub.TLabel').pack(anchor='w')

    def _build_calibration(self, parent):
        ttk.Label(parent,text='Salicylic acid calibration',style='Title.TLabel').pack(anchor='w',pady=(0,6))
        ttk.Label(parent,text='1. Place a matrix-matched blank in the same cuvette/optical setup. Capture after signal stabilizes.',wraplength=1000).pack(anchor='w',pady=(5,8))
        bl=ttk.Frame(parent);bl.pack(fill='x')
        ttk.Button(bl,text='Capture blank (last 5 readings)',command=self.capture_blank).pack(side='left',padx=(0,12))
        self.blank_label=ttk.Label(bl,text='Blank: not recorded')
        self.blank_label.pack(side='left')
        ttk.Label(parent,text='2. Only use accurately PREPARED known concentrations. Do not enter guessed mg/L values.',wraplength=1000).pack(anchor='w',pady=(20,8))
        control=ttk.Frame(parent);control.pack(fill='x',pady=(0,5))
        ttk.Label(control,text='Standard (mg/L):').pack(side='left')
        ttk.Entry(control,textvariable=self.conc,width=14).pack(side='left',padx=8)
        ttk.Button(control,text='Add standard (last 5)',command=self.add_standard).pack(side='left',padx=4)
        ttk.Button(control,text='Fit calibration',command=self.fit).pack(side='left',padx=4)
        ttk.Button(control,text='Remove selected',command=self.remove_standard).pack(side='left',padx=4)
        self.cal_label=ttk.Label(parent,text='No calibration fitted.');self.cal_label.pack(anchor='w',pady=7)
        self.std_list=tk.Listbox(parent,height=6,font=('Consolas',10),bg=PAPER,fg=INK,selectbackground='#cde1cd')
        self.std_list.pack(fill='x',pady=(2,10))
        self.cal_chart=tk.Canvas(parent,height=185,bg=PAPER,highlightthickness=1,highlightbackground=BORDER)
        self.cal_chart.pack(fill='both',expand=True,pady=(2,10))
        self.cal_chart.bind('<Configure>',lambda e:self.draw_cal_graph())
        bottom=ttk.Frame(parent);bottom.pack(fill='x')
        ttk.Button(bottom,text='Save calibration JSON',command=self.save_calibration).pack(side='left',padx=(0,7))
        ttk.Button(bottom,text='Load calibration JSON',command=self.load_calibration).pack(side='left',padx=7)
        ttk.Button(bottom,text='Reset calibration',command=self.reset_calibration).pack(side='right')
        ttk.Label(parent,text='A = −log10[(G/C sample)/(G/C blank)]. Matrix effects, linearity and repeatability must be validated before pharmaceutical use.',style='Sub.TLabel',wraplength=950).pack(anchor='w',pady=(10,0))

    def _build_results(self, parent):
        ttk.Label(parent,text='Sample acquisition and export',style='Title.TLabel').pack(anchor='w',pady=(0,12))
        meta=ttk.Frame(parent);meta.pack(fill='x',pady=(0,9))
        ttk.Label(meta,text='Sample ID:').pack(side='left')
        ttk.Entry(meta,textvariable=self.sample_id,width=17).pack(side='left',padx=(6,16))
        ttk.Label(meta,text='Notes:').pack(side='left')
        ttk.Entry(meta,textvariable=self.notes,width=35).pack(side='left',padx=6,fill='x',expand=True)
        actions=ttk.Frame(parent);actions.pack(fill='x',pady=6)
        ttk.Button(actions,text='Capture sample',command=self.capture_sample).pack(side='left',padx=(0,5))
        self.record_btn=ttk.Button(actions,text='Start auto-record',command=self.toggle_recording)
        self.record_btn.pack(side='left',padx=5)
        ttk.Label(actions,text='Every (s):').pack(side='left',padx=(12,4))
        ttk.Entry(actions,textvariable=self.auto_seconds,width=6).pack(side='left',padx=(0,6))
        ttk.Button(actions,text='Export CSV',command=self.save_csv).pack(side='right',padx=4)
        ttk.Button(actions,text='Export Excel',command=self.save_xlsx).pack(side='right',padx=4)
        above=ttk.Frame(parent);above.pack(fill='x',pady=(4,4))
        self.count_label=ttk.Label(above,text='Recorded samples: 0');self.count_label.pack(side='left')
        ttk.Button(above,text='Clear table',command=self.clear_samples).pack(side='right')
        tableframe=ttk.Frame(parent);tableframe.pack(fill='both',expand=True)
        self.table=ttk.Treeview(tableframe,columns=HEADERS,show='headings',height=12)
        vs=ttk.Scrollbar(tableframe,orient='vertical',command=self.table.yview)
        hs=ttk.Scrollbar(tableframe,orient='horizontal',command=self.table.xview)
        self.table.configure(yscrollcommand=vs.set,xscrollcommand=hs.set)
        self.table.grid(row=0,column=0,sticky='nsew');vs.grid(row=0,column=1,sticky='ns');hs.grid(row=1,column=0,sticky='ew')
        tableframe.rowconfigure(0,weight=1);tableframe.columnconfigure(0,weight=1)
        for h in HEADERS:
            self.table.heading(h,text=h)
            self.table.column(h,width=130 if h in ('Sample_ID','Notes','State') else 105,minwidth=75,anchor='center')
        ttk.Label(parent,text='Auto-record only captures while readings are fresh and connected. Export retains raw RGB/Clear and experiment metadata.',style='Sub.TLabel').pack(anchor='w',pady=(9,0))

    def _build_events(self,parent):
        ttk.Label(parent,text='Events and acquisition guide',style='Title.TLabel').pack(anchor='w',pady=(0,12))
        self.event_list=tk.Listbox(parent,height=12,font=('Consolas',10),bg=PAPER,fg=INK)
        self.event_list.pack(fill='both',expand=True)
        buttons=ttk.Frame(parent);buttons.pack(fill='x',pady=9)
        ttk.Button(buttons,text='Export events CSV',command=self.export_events).pack(side='left')
        ttk.Button(buttons,text='Clear events',command=lambda:(self.session_events.clear(),self.event_list.delete(0,'end'))).pack(side='left',padx=8)
        ttk.Label(parent,text=(
          'Wi-Fi: connect laptop to ASA-Lab-Storage, select Wi-Fi, ESP32 IP 192.168.4.1, then Connect Wi-Fi. '
          'No Internet indication is normal on this local network.\n'
          'USB alternative: select USB, ESP32 COM port, and Connect USB. Close Serial Monitor first.\n'
          'Optical: use fixed LED distance, cuvette orientation, and consistent FeCl3 matrix. '
          'Capture a matched blank before any absorbance.\n'
          'Standards: only enter concentrations established from measured mass/volumes, not serial dilutions of an unknown stock.\n'
          'Storage: Apply target changes temperature (25–45 °C) and resets the timer. Apply RH changes humidity (40–80%) without resetting the timer. START/STOP available through ESP32; RESET remains local to Uno. No Android push notifications.'),
          wraplength=950,justify='left').pack(anchor='w',pady=13)

    def refresh_ports(self):
        ports=list(list_ports.comports())
        names=[p.device for p in ports]
        self.port_box.configure(values=names)
        existing=self.port_var.get()
        preferred=next((p.device for p in ports if 'CH340' in p.description.upper() or '1A86:7523' in p.hwid.upper()),None)
        if existing in names:
            self.port_var.set(existing)
        else:
            self.port_var.set(preferred or (names[0] if names else ''))

    def update_connection_ui(self, event=None):
        # Only hide or reveal connection options while disconnected.
        if self.connected:
            return
        mode=self.connection_mode.get()
        if mode=='Wi-Fi':
            self.port_box.pack_forget()
            self.refresh_btn.pack_forget()
            self.wifi_label.pack(side='left',before=self.conn_btn)
            self.wifi_entry.pack(side='left',padx=(5,6),before=self.conn_btn)
        else:
            self.wifi_label.pack_forget()
            self.wifi_entry.pack_forget()
            self.port_box.pack(side='left',padx=(0,5),before=self.conn_btn)
            self.refresh_btn.pack(side='left',padx=3,before=self.conn_btn)
        self.conn_btn.configure(text='Connect '+mode)

    def toggle(self):
        if self.connected:
            self.disconnect()
            return
        mode=self.connection_mode.get()
        if mode=='USB':
            port=self.port_var.get()
            if not port:
                messagebox.showerror('USB','Choose the ESP32 COM port.');return
            try:
                self.serial_port=serial.Serial(port,115200,timeout=0.25)
            except Exception as exc:
                messagebox.showerror('USB error',str(exc));return
            self.connection_name=f'USB {port}'
            target=self.serial_port
            worker=self.reader
        else:
            ip=self.wifi_ip.get().strip()
            # IP field accepts an IPv4 address, not an arbitrary remote URL.
            parts=ip.split('.')
            if len(parts)!=4 or not all(p.isdigit() and 0<=int(p)<=255 for p in parts):
                messagebox.showerror('Wi-Fi','Enter ESP32 IP address, e.g. 192.168.4.1');return
            self.connection_name=f'Wi-Fi {ip}'
            target=f'http://{ip}/analyzer'
            worker=self.wifi_reader
        self.reader_stop.clear()
        # Drop stale data from any previous transport.
        while True:
            try:self.q.get_nowait()
            except queue.Empty:break
        self.connected=True
        self.mode_box.configure(state='disabled')
        self.wifi_entry.configure(state='disabled')
        self.port_box.configure(state='disabled')
        self.conn_btn.configure(text='Disconnect')
        self.status.set(f'Connecting {self.connection_name} — waiting for live data')
        self.reader_thread=threading.Thread(target=worker,args=(target,),daemon=True)
        self.reader_thread.start()
        self.event(f'{self.connection_name} selected')

    def disconnect(self):
        was_connected=self.connected
        old_name=self.connection_name
        self.reader_stop.set()
        self.connected=False
        self.recording=False
        self.record_btn.configure(text='Start auto-record')
        p=self.serial_port
        self.serial_port=None
        if p is not None:
            try:p.close()
            except Exception:pass
        self.mode_box.configure(state='readonly')
        self.port_box.configure(state='readonly')
        self.wifi_entry.configure(state='normal')
        self.update_connection_ui()
        self.current_at=0
        self.pending_target=None
        self.disable_controls()
        self.target_status.set('Disconnected; check live state; use physical cutoff if needed')
        self.last_thermal_event=None
        self.last_uno_seconds=None
        self.status.set('Disconnected')
        if was_connected:self.event(f'{old_name} disconnected')

    def reader(self, port):
        try:
            while not self.reader_stop.is_set():
                raw=port.readline().decode('utf-8',errors='replace').strip()
                if raw.startswith('CONTROL_REJECTED,'):
                    try:self.q.put_nowait(('control_error',(int(raw.split(',')[1]),'ESP32 rejected command')))
                    except (queue.Full,ValueError,IndexError):pass
                d=parse_data(raw)
                if d is not None:
                    try:self.q.put_nowait(('data', d))
                    except queue.Full:pass
        except (serial.SerialException, OSError) as exc:
            if not self.reader_stop.is_set():
                try:self.q.put_nowait(('error',str(exc)))
                except queue.Full:pass

    def wifi_reader(self, url):
        # Bypass system HTTP proxy, as ESP32 AP is a local-only network.
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        failures=0
        while not self.reader_stop.is_set():
            try:
                req=urllib.request.Request(url,headers={'Cache-Control':'no-cache'})
                with opener.open(req, timeout=3) as reply:
                    raw=reply.read(512).decode('utf-8',errors='replace').strip()
                d=parse_data(raw)
                if d is None:raise ValueError('Invalid DATA frame from ESP32; re-upload matching ESP32 firmware')
                failures=0
                try:self.q.put_nowait(('data', d))
                except queue.Full:pass
            except (OSError, ValueError, urllib.error.URLError) as exc:
                failures+=1
                if failures==2:
                    try:self.q.put_nowait(('error',f'Wi-Fi request failed: {exc}. Check ASA-Lab-Storage and ESP32 firmware.'))
                    except queue.Full:pass
                    return
            self.reader_stop.wait(1.0)

    def poll(self):
        latest=None
        # Bound work per tick: prevents UI freeze on bursty serial data.
        for _ in range(160):
            try:typ,payload=self.q.get_nowait()
            except queue.Empty:break
            if typ=='error':
                if self.connected:
                    self.disconnect()
                    self.status.set('Connection error: '+payload)
                continue
            if typ=='control_error':
                rid,reason=payload
                if self.pending_target and self.pending_target['id']==rid:
                    self.pending_target=None
                    self.target_notice=' · '+reason
                    self.target_status.set('Not confirmed: '+reason)
                    self.event(reason)
                continue
            latest=payload
        if latest is not None and self.connected:
            self.apply(latest)
        self.root.after(140,self.poll)

    def disable_controls(self):
        for btn in (self.target_btn,self.rh_btn,self.start_btn,self.stop_btn):btn.configure(state='disabled')

    def set_target(self):
        try:
            n=float(self.target_entry.get())
            if not math.isfinite(n) or not 25<=n<=45:raise ValueError()
        except ValueError:
            messagebox.showerror('Setpoint','Enter a temperature from 25 to 45 °C.');return
        n=round(n,1)
        if messagebox.askyesno('Setpoint',f'Apply {n:.1f} °C? A changed target restarts the experiment timer.'):
            self.request_control('SETTEMP',n)

    def set_rh(self):
        try:
            n=float(self.rh_entry.get())
            if not math.isfinite(n) or not 40<=n<=80:raise ValueError()
        except ValueError:
            messagebox.showerror('Humidity setpoint','Enter relative humidity from 40 to 80%.');return
        n=round(n,1)
        if messagebox.askyesno('Humidity setpoint',f'Apply {n:.1f}% RH?'):
            self.request_control('SETRH',n)

    def request_control(self, action, n=None):
        d=self.current or {}
        if not self.connected or not d.get('online') or not d.get('control_ready') or time.monotonic()-self.current_at>5:return
        if action!='STOP' and (self.pending_target or not finite(d.get('t')) or d['t']>=50 or d.get('mode')==3):return
        if action=='START':
            if d.get('mode')!=8:return
            if not messagebox.askyesno('Start heater','Confirm fan, independent protection and supervision before START.'):return
        rid=secrets.randbelow(0xffffffff)+1
        self.target_notice=''
        self.pending_target=dict(id=rid,action=action,value=n,until=time.monotonic()+10)
        self.target_btn.configure(state='disabled');self.rh_btn.configure(state='disabled');self.start_btn.configure(state='disabled')
        self.target_status.set(f'Waiting for Arduino: {action}')
        transport=self.connection_mode.get();ip=self.wifi_ip.get().strip();port=self.serial_port
        arg=f'{n:.1f}' if action in ('SETTEMP','SETRH') else '-'
        def worker():
            try:
                if transport=='USB':port.write(f'CTRL,{rid},{action},{arg}\n'.encode('ascii'))
                else:
                    data=f'id={rid}&action={action}&target={arg}'.encode('ascii')
                    req=urllib.request.Request(f'http://{ip}/control',data=data,headers={'Content-Type':'application/x-www-form-urlencoded','X-ASA-Control':'control'},method='POST')
                    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
                    with opener.open(req,timeout=4) as response:
                        if response.status!=202:raise OSError('Command not queued')
            except Exception as exc:
                try:self.q.put_nowait(('control_error',(rid,f'{action}: {exc}')))
                except queue.Full:pass
        threading.Thread(target=worker,daemon=True).start()

    def tick(self):
        if self.pending_target and time.monotonic()>self.pending_target['until']:
            self.pending_target=None
            self.target_notice=' · No ACK; check GPIO27 shared bus / D3 / D10'
            self.target_status.set('No confirmation; check return UART and live state')
        if not self.connected or time.monotonic()-self.current_at>5:self.disable_controls()
        if self.connected and self.current_at and time.monotonic()-self.current_at>5.0:
            self.status.set(f'{self.connection_name}: no fresh DATA for >5 s — check device and network')
        self.root.after(1100,self.tick)

    def event(self, msg):
        stamp=datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        self.session_events.append((stamp,msg))
        self.event_list.insert('end',f'{stamp}  {msg}')
        self.event_list.yview_moveto(1)

    def signal_recent(self, count=5):
        if not self.connected or time.monotonic()-self.current_at>3.5:
            raise ValueError('No fresh sensor readings. Check the connection first.')
        readings=[d for d in self.recent if d['optical'] and finite(d['ratio']) and d['ratio']>0]
        if len(readings)<count:
            raise ValueError(f'Need {count} valid optical readings first; currently {len(readings)}.')
        recent=readings[-count:]
        if time.monotonic()-recent[-1]['arrival']>3.5:
            raise ValueError('Optical readings are stale.')
        if recent[-1]['arrival'] - recent[0]['arrival'] > 15:
            raise ValueError('Need 5 closely spaced readings from the same sample.')
        # use last 5 signals to limit noise and avoid accidental single-reading calibration
        return statistics.mean(d['ratio'] for d in recent),statistics.pstdev(d['ratio'] for d in recent)

    def apply(self, d):
        d=dict(d)
        d['arrival']=time.monotonic()
        d['stamp']=datetime.now().isoformat(timespec='seconds')
        self.current_at=d['arrival']
        self.current=d
        actual=d.get('target');actual_rh=d.get('rh_target')
        ready=bool(d['online'] and d.get('control_ready'))
        can_set=bool(ready and finite(actual) and finite(d['t']) and d['t']<50 and d['mode']!=3)
        pending=self.pending_target
        if pending and d['online'] and d.get('ack_id')==pending['id']:
            action=pending['action'];result=d.get('ack_result')
            if result!='OK':
                self.pending_target=None;self.target_notice=' · '+str(result).replace('_',' ');self.event(f'{action}: {result}')
            elif ((action=='SETTEMP' and finite(actual) and abs(actual-pending['value'])<0.05) or
                  (action=='SETRH' and finite(actual_rh) and abs(actual_rh-pending['value'])<0.05) or
                  (action=='START' and d['mode'] in (9,10,11,12)) or
                  (action=='STOP' and d['mode'] in (8,3) and d.get('pwm')==0)):
                self.pending_target=None;self.target_notice=' · Confirmed '+action;self.event(f'Arduino confirmed {action}')
        self.target_btn.configure(state='normal' if can_set and not self.pending_target else 'disabled')
        self.rh_btn.configure(state='normal' if can_set and finite(actual_rh) and not self.pending_target else 'disabled')
        self.start_btn.configure(state='normal' if can_set and d['mode']==8 and not self.pending_target else 'disabled')
        self.stop_btn.configure(state='normal' if ready else 'disabled')
        if not self.pending_target:
            self.target_status.set((f'Actual targets: {pretty(actual,1)} °C / {pretty(actual_rh,1)}% RH'+(self.target_notice if ready else ' · Control unavailable')) if d['online'] else 'Actual target: —')
        self.history.append(d)
        if d['optical'] and finite(d['ratio']) and d['ratio']>0:
            self.recent.append(d)
        a=absorbance(d['ratio'],self.blank) if d['optical'] else None
        d['absorbance']=a
        if self.fit_params and a is not None:
            m,b,_=self.fit_params
            d['sa']=(a-b)/m if abs(m)>1e-10 else None
        else:d['sa']=None
        state=STATES.get(d['mode'],'UNKNOWN') if d['online'] else 'NO UNO DATA'
        if d['online'] and d['mode'] in (9,10,11,12) and finite(d.get('target')) and finite(d['t']) and d['t']>=d['target']+3:state='HIGH TEMPERATURE'
        if state!=self.last_state:
            self.event('Storage: '+state)
            self.last_state=state
        if d['online'] and 'event_id' in d:
            seconds=d['uno_seconds']
            if self.last_uno_seconds is not None and seconds<self.last_uno_seconds:
                self.last_thermal_event=None
            self.last_uno_seconds=seconds
            key=(d['event_id'],d['event'])
            if key!=self.last_thermal_event:
                self.event('Arduino: '+d['event'].replace('_',' '))
                self.last_thermal_event=key
        values={'t':pretty(d['t'],1) if d['online'] else '—',
                'h':pretty(d['h'],1) if d['online'] else '—',
                'state':state, 'r':pretty(d['r'],0) if d['optical'] else '—',
                'g':pretty(d['g'],0) if d['optical'] else '—',
                'b':pretty(d['b'],0) if d['optical'] else '—',
                'c':pretty(d['c'],0) if d['optical'] else '—',
                'ratio':pretty(d['ratio'],2) if d['optical'] else '—',
                'a':pretty(a,4), 'sa':pretty(d['sa'],2),
                'link':'ONLINE' if d['online'] else 'OFFLINE',
                'optical':'READY' if d['optical'] else ('PAUSED' if d.get('optical_enabled')==0 else 'ERROR')}
        for k,v in values.items():self.live[k].set(v)
        if self.recording:
            try:interval=max(0.5,float(self.auto_seconds.get()))
            except ValueError:interval=2
            if time.monotonic()-self.last_record>=interval:
                self._store_sample(d)
                self.last_record=time.monotonic()
        extra=''
        if d['online'] and 'pwm' in d:
            nxt=f'{max(0,d["next_sample"])} s' if d['next_sample']>=0 else '—'
            extra=f'  |  Target {pretty(d["target"],1)} °C  |  PWM {d["pwm"]}  |  Mist {"ON" if d["mist"] else "OFF"}  |  Next sample {nxt}'
        self.status.set(f'{self.connection_name} live  •  {d["stamp"][11:]}  •  optical {values["optical"]}'+extra)
        self.draw_graph()

    def clear_trend(self):
        self.recent.clear()
        self.history.clear()
        self.draw_graph()

    def _plot(self, canvas, points, title, unit='', target=None):
        canvas.delete('all')
        w=max(canvas.winfo_width(),600);h=max(canvas.winfo_height(),140)
        left, right, top, bottom=66,w-28,35,h-35
        canvas.create_text(18,12,text=title,anchor='w',fill=INK,font=('Segoe UI Semibold',11))
        if not points:
            canvas.create_text(w/2,h/2,text='Waiting for valid measurements...',fill=DIM,font=('Segoe UI',11))
            return
        ys=[v for _,v in points]
        scale=ys+[v for v in (target or []) if finite(v)]
        lo,hi=min(scale),max(scale)
        margin=max(0.4,(hi-lo)*0.18)
        lo-=margin;hi+=margin
        for i in range(5):
            val=lo+(hi-lo)*i/4
            y=bottom-(bottom-top)*i/4
            canvas.create_line(left,y,right,y,fill='#e0e6df',dash=(2,3))
            canvas.create_text(left-8,y,anchor='e',text=f'{val:.2f}',fill=DIM,font=('Segoe UI',8))
        if target:
            segment=[]
            for idx,v in enumerate(target):
                if finite(v):
                    segment.extend([left+(right-left)*idx/max(1,len(points)-1),bottom-(v-lo)/(hi-lo)*(bottom-top)])
                else:
                    if len(segment)>2:canvas.create_line(*segment,fill=GOLD,width=1,dash=(5,3))
                    segment=[]
            if len(segment)>2:canvas.create_line(*segment,fill=GOLD,width=1,dash=(5,3))
            canvas.create_text(left,22,anchor='w',text='Dashed: setpoint',fill=GOLD,font=('Segoe UI',8))
        coords=[]
        for idx,(_,yval) in enumerate(points):
            x=left+(right-left)*idx/max(1,len(points)-1)
            y=bottom-(yval-lo)/(hi-lo)*(bottom-top)
            coords.extend([x,y])
        if len(points)>1:canvas.create_line(*coords,fill=GREEN,width=2)
        canvas.create_oval(coords[-2]-3,coords[-1]-3,coords[-2]+3,coords[-1]+3,fill=GREEN,outline='')
        canvas.create_text(right,16,anchor='e',text=f'Latest: {ys[-1]:.3f} {unit}  |  {len(points)} pts',fill=GREEN,font=('Segoe UI',9))
        canvas.create_text(left,bottom+17,anchor='w',text='Older',fill=DIM,font=('Segoe UI',9))
        canvas.create_text(right,bottom+17,anchor='e',text='Latest',fill=DIM,font=('Segoe UI',9))

    def draw_graph(self):
        mode=self.graph_kind.get()
        key={'Optical G/C (%)':'ratio','Absorbance (estimated)':'absorbance',
             'Temperature (°C)':'t','Humidity (%)':'h'}[mode]
        points=[];targets=[]
        history = self.history if key in ('t','h') else self.recent
        for d in history:
            if key in ('t','h') and not d['online']:continue
            if key=='absorbance':v=absorbance(d['ratio'],self.blank)
            else:v=d.get(key)
            if finite(v):
                points.append((d['arrival'],v));targets.append(d.get('target') if key=='t' else None)
        self._plot(self.chart,points[-120:],mode,target=targets[-120:] if key=='t' else None)

    def capture_blank(self):
        try:mean,sd=self.signal_recent()
        except ValueError as exc:messagebox.showwarning('Blank',str(exc));return
        self.blank=mean
        self.standards.clear();self.fit_params=None
        self.blank_label.configure(text=f'Blank G/C = {mean:.4f}%  |  SD={sd:.4f}% (n=5)')
        self.std_list.delete(0,'end')
        self.cal_label.configure(text='Blank updated — standards and fit reset.')
        self.event(f'Blank acquired: {mean:.4f}%, SD={sd:.4f}%')
        self.draw_cal_graph();self.draw_graph()

    def add_standard(self):
        if self.blank is None:
            messagebox.showwarning('Standard','Capture a matched blank first.');return
        try:c=float(self.conc.get())
        except ValueError:messagebox.showerror('Concentration','Enter a KNOWN concentration (mg/L).');return
        if not finite(c) or c<0:
            messagebox.showerror('Concentration','Concentration must be a known nonnegative number.');return
        try:ratio,sd=self.signal_recent()
        except ValueError as exc:messagebox.showwarning('Standard',str(exc));return
        a=absorbance(ratio,self.blank)
        if a is None:return
        self.standards.append(dict(c=c,a=a,ratio=ratio,sd=sd,stamp=datetime.now().isoformat(timespec='seconds')))
        self.fit_params=None
        self._standards_refresh()
        self.cal_label.configure(text='Standard captured. Fit calibration after collecting 3+ distinct known concentrations.')
        self.event(f'Standard {c:g} mg/L: A={a:.5f} (n=5)')
        self.draw_cal_graph()

    def _standards_refresh(self):
        self.std_list.delete(0,'end')
        for i,s in enumerate(self.standards,1):
            self.std_list.insert('end',f'{i:02d}  {s["c"]:9.3f} mg/L  |  A = {s["a"]:.5f}  |  G/C = {s["ratio"]:.3f}%  |  SD = {s["sd"]:.3f}')

    def remove_standard(self):
        selected=self.std_list.curselection()
        if selected:
            del self.standards[selected[0]]
            self.fit_params=None
            self._standards_refresh()
            self.cal_label.configure(text='Standards changed — refit required.')
            self.draw_cal_graph()

    def fit(self):
        try:m,b,r2=linear_fit([(s['c'],s['a']) for s in self.standards])
        except ValueError as exc:messagebox.showwarning('Calibration',str(exc));return
        self.fit_params=(m,b,r2)
        self.cal_label.configure(text=f'A = {m:.6f} × C + {b:.6f}   |   R² = {r2:.4f}   |   RESEARCH ONLY — VALIDATE')
        self.event(f'Calibration fitted: m={m:.6f}, b={b:.6f}, R²={r2:.4f}')
        self.draw_cal_graph()

    def draw_cal_graph(self):
        canvas=self.cal_chart
        canvas.delete('all')
        w=max(canvas.winfo_width(),650);h=max(canvas.winfo_height(),185)
        canvas.create_text(18,10,text='CALIBRATION CURVE  |  Absorbance vs known mg/L',anchor='w',fill=INK,font=('Segoe UI Semibold',10))
        if not self.standards:
            canvas.create_text(w/2,h/2,text='Capture a blank and known standards to draw the curve',fill=DIM)
            return
        xs=[s['c'] for s in self.standards];ys=[s['a'] for s in self.standards]
        xmin=min(0,min(xs));xmax=max(xs)+max(1,(max(xs)-xmin)*.09)
        ymin=min(0,min(ys));ymax=max(ys)+max(.03,(max(ys)-ymin)*.12)
        if xmax<=xmin:xmax=xmin+1
        if ymax<=ymin:ymax=ymin+1
        x0,x1,y0,y1=65,w-28,h-33,31
        def xplot(x):return x0+(x-xmin)/(xmax-xmin)*(x1-x0)
        def yplot(y):return y0-(y-ymin)/(ymax-ymin)*(y0-y1)
        canvas.create_line(x0,y0,x1,y0,fill=DIM);canvas.create_line(x0,y0,x0,y1,fill=DIM)
        for i in range(5):
            x=xmin+(xmax-xmin)*i/4
            px=xplot(x)
            canvas.create_text(px,y0+15,text=f'{x:.1f}',fill=DIM,font=('Segoe UI',8))
            y=ymin+(ymax-ymin)*i/4
            py=yplot(y)
            canvas.create_text(x0-7,py,text=f'{y:.2f}',anchor='e',fill=DIM,font=('Segoe UI',8))
        for s in self.standards:
            x,y=xplot(s['c']),yplot(s['a'])
            canvas.create_oval(x-4,y-4,x+4,y+4,fill=GREEN,outline='')
        if self.fit_params:
            m,b,_=self.fit_params
            canvas.create_line(xplot(xmin),yplot(m*xmin+b),xplot(xmax),yplot(m*xmax+b),fill=GOLD,width=2)

    def reset_calibration(self):
        if self.blank is None and not self.standards:return
        if not messagebox.askyesno('Reset calibration','Clear the blank and all standards?'):return
        self.blank=None;self.standards.clear();self.fit_params=None
        self.blank_label.configure(text='Blank: not recorded')
        self.cal_label.configure(text='No calibration fitted.')
        self._standards_refresh();self.draw_cal_graph();self.draw_graph()

    def save_calibration(self):
        if self.blank is None:
            messagebox.showwarning('Save','No calibration blank available.');return
        path=filedialog.asksaveasfilename(defaultextension='.json',initialfile='ASA_Lab_Calibration.json',filetypes=[('JSON','*.json')])
        if not path:return
        obj=dict(format='ASA-Lab-calibration-v1',saved=datetime.now().isoformat(timespec='seconds'),
                 method='-log10((G/C sample)/(G/C blank))',blank=self.blank,standards=self.standards,
                 fit=list(self.fit_params) if self.fit_params else None,validated=False)
        try:Path(path).write_text(json.dumps(obj,indent=2),encoding='utf-8')
        except OSError as exc:messagebox.showerror('Save error',str(exc));return
        self.event('Calibration saved: '+Path(path).name)

    def load_calibration(self):
        path=filedialog.askopenfilename(filetypes=[('JSON','*.json')]);
        if not path:return
        try:
            obj=json.loads(Path(path).read_text(encoding='utf-8'))
            if obj.get('format')!='ASA-Lab-calibration-v1':raise ValueError('Unknown format')
            blank=float(obj['blank'])
            if not finite(blank) or blank<=0:raise ValueError('Invalid blank')
            standards=[]
            for s in obj['standards']:
                rec=dict(c=float(s['c']),a=float(s['a']),ratio=float(s['ratio']),
                         sd=float(s.get('sd',0)),stamp=str(s.get('stamp','')))
                if not all(finite(rec[k]) for k in ('c','a','ratio','sd')):raise ValueError('Invalid standard')
                standards.append(rec)
            fit=linear_fit([(s['c'],s['a']) for s in standards]) if obj.get('fit') else None
        except (OSError,ValueError,KeyError,TypeError) as exc:
            messagebox.showerror('Invalid calibration',str(exc));return
        self.blank=blank;self.standards=standards;self.fit_params=fit
        self.blank_label.configure(text=f'Blank G/C = {blank:.4f}% (loaded)')
        self._standards_refresh()
        if fit:
            m,b,r2=fit
            self.cal_label.configure(text=f'A = {m:.6f} × C + {b:.6f} | R² = {r2:.4f} | VALIDATION REQUIRED')
        else:self.cal_label.configure(text='Loaded blank and standards. Fit calibration to estimate concentration.')
        self.draw_cal_graph();self.draw_graph();self.event('Calibration loaded: '+Path(path).name)

    def _store_sample(self,d):
        if not d or not self.connected or time.monotonic()-self.current_at>3.5:
            return False
        if not d['online'] and not d['optical']:return False
        name=self.sample_id.get().strip() or 'UNLABELLED'
        note=self.notes.get().strip()
        state=STATES.get(d['mode'],'UNKNOWN') if d['online'] else 'NO UNO DATA'
        row=[d['stamp'],name,note, d['t'] if d['online'] and finite(d['t']) else None,
             d['h'] if d['online'] and finite(d['h']) else None,d['mode'] if d['online'] else None,state,
             d['r'] if d['optical'] else None,d['g'] if d['optical'] else None,
             d['b'] if d['optical'] else None,d['c'] if d['optical'] else None,
             d['ratio'] if d['optical'] else None,d['online'],d['optical'],
             d['absorbance'],d['sa'],d.get('target') if d['online'] else None,
             d.get('pwm') if d['online'] else None,d.get('mist') if d['online'] else None,
             d.get('elapsed') if d['online'] and d.get('elapsed',-1)>=0 else None,
             d.get('rh_target') if d['online'] else None]
        self.rows.append(row)
        shown=[pretty(v,4) if isinstance(v,float) else ('—' if v is None else str(v)) for v in row]
        self.table.insert('',0,values=shown)
        self.count_label.configure(text=f'Recorded samples: {len(self.rows)}')
        return True

    def capture_sample(self):
        if not self._store_sample(self.current):
            messagebox.showwarning('Capture','Need fresh connected measurements.');return
        self.event('Captured sample '+(self.sample_id.get().strip() or 'UNLABELLED'))

    def toggle_recording(self):
        if not self.recording:
            try:seconds=float(self.auto_seconds.get())
            except ValueError:seconds=0
            if not finite(seconds) or seconds<0.5:
                messagebox.showwarning('Recording','Enter a valid interval of at least 0.5 seconds.');return
            if not self.connected or self.current is None or time.monotonic()-self.current_at>3.5:
                messagebox.showwarning('Recording','Connect the ESP32 and wait for fresh data first.');return
            self.recording=True
            self.last_record=0
        else:self.recording=False
        self.record_btn.configure(text='Stop auto-record' if self.recording else 'Start auto-record')
        self.event('Auto-record '+('started' if self.recording else 'stopped'))

    def clear_samples(self):
        if not self.rows:return
        if not messagebox.askyesno('Clear samples','Clear ALL captured samples? Export first if needed.'):return
        self.rows.clear()
        for item in self.table.get_children():self.table.delete(item)
        self.count_label.configure(text='Recorded samples: 0')

    def save_csv(self):
        if not self.rows:
            messagebox.showwarning('Export','No samples recorded yet.');return
        path=filedialog.asksaveasfilename(defaultextension='.csv',initialfile='ASA_Lab_Results.csv',filetypes=[('CSV','*.csv')])
        if not path:return
        try:
            with open(path,'w',newline='',encoding='utf-8-sig') as f:
                wr=csv.writer(f);wr.writerow(HEADERS)
                wr.writerows([self._sanitize(row) for row in self.rows])
        except OSError as exc:messagebox.showerror('Export',str(exc));return
        self.event('CSV exported: '+Path(path).name)
        messagebox.showinfo('Export','CSV saved successfully.')

    @staticmethod
    def _sanitize(row):
        return [v if not isinstance(v,float) or finite(v) else None for v in row]

    def save_xlsx(self):
        if not self.rows:
            messagebox.showwarning('Export','No samples recorded yet.');return
        try:
            from openpyxl import Workbook
            from openpyxl.chart import LineChart, Reference
            from openpyxl.styles import Alignment, Font, PatternFill
        except ImportError:
            messagebox.showerror('Missing package','Run: py -m pip install openpyxl');return
        path=filedialog.asksaveasfilename(defaultextension='.xlsx',initialfile='ASA_Lab_Results.xlsx',filetypes=[('Excel workbook','*.xlsx')])
        if not path:return
        try:
            wb=Workbook();ws=wb.active;ws.title='Measurements'
            ws.append(HEADERS)
            for row in self.rows:ws.append(self._sanitize(row))
            ws.freeze_panes='D2';ws.auto_filter.ref=ws.dimensions
            widths=[23,17,35,18,20,13,22,12,12,12,12,20,17,16,22,20,14,12,14,24,20]
            for i,width in enumerate(widths,1):ws.column_dimensions[__import__('openpyxl').utils.get_column_letter(i)].width=width
            for cell in ws[1]:
                cell.fill=PatternFill('solid',fgColor='263329')
                cell.font=Font(color='FFFFFF',bold=True)
                cell.alignment=Alignment(horizontal='center')
            for row in ws.iter_rows(min_row=2):
                for cell in row:cell.alignment=Alignment(vertical='center')
            cal=wb.create_sheet('Calibration')
            cal.append(['Research-use calibration only — not validated for pharmaceutical quality decisions'])
            cal.append(['Blank G/C (%)',self.blank]);cal.append(['Slope',self.fit_params[0] if self.fit_params else None])
            cal.append(['Intercept',self.fit_params[1] if self.fit_params else None])
            cal.append(['R squared',self.fit_params[2] if self.fit_params else None])
            cal.append([]);cal.append(['Known mg/L','Absorbance','G/C %','Signal SD','Timestamp'])
            for s in self.standards:cal.append([s['c'],s['a'],s['ratio'],s['sd'],s['stamp']])
            for col in ('A','B','C','D','E'):cal.column_dimensions[col].width=27
            ev=wb.create_sheet('Events');ev.append(['Timestamp','Event'])
            for event in self.session_events:ev.append(event)
            ev.column_dimensions['A'].width=25;ev.column_dimensions['B'].width=55
            if len(self.rows)>1:
                # Chart the optical response stored in column L, when available.
                chart=LineChart();chart.title='Optical G/C trend';chart.y_axis.title='G/C %';chart.x_axis.title='Sample row'
                chart.add_data(Reference(ws,min_col=12,min_row=1,max_row=ws.max_row),titles_from_data=True)
                ws.add_chart(chart,'V3')
            wb.save(path)
        except (OSError,ValueError) as exc:messagebox.showerror('Export',str(exc));return
        self.event('Excel exported: '+Path(path).name)
        messagebox.showinfo('Export','Excel workbook saved with Measurements, Calibration and Events.')

    def export_events(self):
        if not self.session_events:
            messagebox.showwarning('Events','No events yet.');return
        path=filedialog.asksaveasfilename(defaultextension='.csv',initialfile='ASA_Lab_Events.csv',filetypes=[('CSV','*.csv')])
        if not path:return
        try:
            with open(path,'w',newline='',encoding='utf-8-sig') as f:
                wr=csv.writer(f);wr.writerow(['Timestamp','Event']);wr.writerows(self.session_events)
        except OSError as exc:messagebox.showerror('Export',str(exc));return

    def close(self):
        if self.rows and not messagebox.askyesno('Exit','Exit? Unsaved sample measurements will be lost.'):return
        if self.connected:self.disconnect()
        self.root.destroy()


def main():
    root=tk.Tk()
    Analyzer(root)
    root.mainloop()

if __name__=='__main__':main()
