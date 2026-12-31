#!/usr/bin/env python3
"""DigiCam-FPV single-window desktop receiver. Python 3.9+.
Install: python -m pip install opencv-python numpy pillow
Run: python DigiCam-FPV-VRX.py
"""
import argparse
import json
import os
import queue
import socket
import struct
import threading
import time
import tkinter as tk
from tkinter import ttk
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageTk

MODES = {"QQVGA": (160, 120), "QVGA": (320, 240), "CIF": (400, 296),
         "HVGA": (480, 320), "VGA": (640, 480), "SVGA": (800, 600),
         "XGA": (1024, 768), "SXGA": (1280, 1024), "UXGA": (1600, 1200)}
DEFAULTS = dict(enhancement=1, gamma=180, brightness=100, contrast=110,
                gain=120, saturation=100, sharpen=0, denoise=0, auto_light=0,
                show_fps=1, stretch=0)
LIMITS = dict(gamma=(10, 400), brightness=(0, 200), contrast=(0, 200),
              gain=(0, 300), saturation=(0, 200), sharpen=(0, 100))
SETTINGS_FILE = Path(__file__).resolve().with_name('digifpv_settings.json')
BG, PANEL, CARD, LINE = '#080b12', '#101520', '#171d2b', '#283246'
FG, MUTED, BLUE, PINK, GREEN = '#edf2ff', '#9aa9c2', '#4169e1', '#ed24c5', '#52e6a2'


def load_settings(path=SETTINGS_FILE):
    result = DEFAULTS.copy()
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
        for key in result:
            if key in data:
                low, high = LIMITS.get(key, (0, 1))
                result[key] = max(low, min(high, int(data[key])))
    except (OSError, ValueError, TypeError):
        pass
    return result


def newer(a, b):
    return b is None or 0 < ((a - b) & 65535) < 32768


def parse_pair(parts):
    if len(parts) != 2 or parts[0] not in MODES:
        return None
    try:
        q = int(parts[1])
    except ValueError:
        return None
    return (parts[0], q) if 0 <= q <= 63 else None


class Enhancer:
    def __init__(self):
        self.values = np.arange(256, dtype=np.float32)
        self.lut_key = None
        self.lut = None
        self.auto_gain = 1.0
        self.counter = 0

    def apply(self, img, s):
        if not s['enhancement']:
            self.auto_gain, self.counter = 1.0, 0
            return img
        if s['auto_light']:
            self.counter += 1
            if self.counter >= 10:
                target = np.clip(80.0 / max(float(img[::8, ::8].mean()), 1), .7, 2.5)
                self.auto_gain = .8 * self.auto_gain + .2 * target
                self.counter = 0
        else:
            self.auto_gain, self.counter = 1.0, 0
        key = (max(.1, s['gamma']/100), s['brightness']-100,
               s['contrast']/100, round(s['gain']/100*self.auto_gain, 2))
        if key != self.lut_key:
            gamma, bright, contrast, gain = key
            values = np.clip(self.values*gain, 0, 255)
            values = 255*np.power(values/255, 1/gamma)
            self.lut = np.clip((values-128)*contrast+128+bright, 0, 255).astype(np.uint8)
            self.lut_key = key
        if s['denoise']:
            img = cv2.GaussianBlur(img, (3, 3), 0)
        img = cv2.LUT(img, self.lut)
        if s['saturation'] != 100:
            sat = s['saturation']/100
            gray = cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
            img = cv2.addWeighted(img, sat, gray, 1-sat, 0)
        if s['sharpen']:
            strength = s['sharpen']/100
            img = cv2.addWeighted(img, 1+strength, cv2.GaussianBlur(img, (3, 3), 0), -strength, 0)
        return img


class Receiver:
    """UDP receive, discovery, decode and control run off the Tk thread.
    Single-slot buffers deliberately discard old frames instead of queueing video.
    """
    def __init__(self, host, video_port, control_port, settings):
        self.host = socket.gethostbyname(host)
        self.video_port, self.control_port = video_port, control_port
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.jpeg = self.image = None
        self.settings = settings.copy()
        self.link = (False, 0)
        self.rx_frames = self.rx_bytes = 0
        self.decode_ms = self.filter_ms = 0.0
        self.requests, self.results = queue.Queue(), queue.Queue()
        self.error = ''
        self.video = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.video.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2*1024*1024)
            self.video.bind(('0.0.0.0', video_port))
            self.video.settimeout(.1)
            self.discovery = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.discovery.settimeout(.5)
        except BaseException:
            self.video.close()
            raise
        self.workers = [threading.Thread(target=f, daemon=True, name=f.__name__)
                        for f in (self.receive, self.discover, self.decode, self.control)]
        for t in self.workers:
            t.start()

    def update_settings(self, s):
        with self.lock:
            self.settings = s.copy()

    def snapshot(self):
        with self.lock:
            return self.link, self.rx_frames, self.rx_bytes, self.decode_ms, self.filter_ms, self.error

    def take_image(self):
        with self.lock:
            img, self.image = self.image, None
            return img

    def discover(self):
        last_ack = 0.0
        while not self.stop.is_set():
            start = time.monotonic()
            try:
                self.discovery.sendto(b'DIGIFPV_DISCOVER', (self.host, self.control_port))
                msg, addr = self.discovery.recvfrom(128)
                if msg == b'DIGIFPV_ACK' and addr == (self.host, self.control_port):
                    last_ack = time.monotonic()
                    with self.lock:
                        if not self.link[0]:
                            self.link = (True, self.link[1]+1)
            except (socket.timeout, OSError):
                pass
            with self.lock:
                if self.link[0] and time.monotonic()-last_ack > 5:
                    self.link = (False, self.link[1])
            self.stop.wait(max(0, 1-(time.monotonic()-start)))

    def receive(self):
        frames, last_id, last_complete = {}, None, 0.0
        last_cleanup = time.monotonic()
        while not self.stop.is_set():
            try:
                data, addr = self.video.recvfrom(1500)
            except socket.timeout:
                continue
            except OSError as exc:
                if not self.stop.is_set():
                    with self.lock:
                        self.error = f'Video socket: {exc}'
                return
            if addr[0] != self.host or len(data) <= 6:
                continue
            fid, index, total = struct.unpack_from('<HHH', data)
            if not 1 <= total <= 2048 or index >= total or len(data) > 1406:
                continue
            now = time.monotonic()
            with self.lock:
                self.rx_bytes += len(data)
            if last_id is not None and now-last_complete > 1:
                last_id = None
                frames.clear()
            if now-last_cleanup >= .05:
                frames = {k: v for k,v in frames.items() if now-v[0] <= .15 and newer(k,last_id)}
                last_cleanup = now
            if not newer(fid, last_id):
                continue
            created, count, parts = frames.setdefault(fid, (now, total, {}))
            if total != count or now-created > .15:
                frames.pop(fid, None)
                continue
            parts[index] = data[6:]
            if len(parts) == count:
                jpeg = b''.join(parts[i] for i in range(count))
                frames.pop(fid, None)
                last_id, last_complete = fid, now
                with self.lock:
                    self.rx_frames += 1
                    self.jpeg = (jpeg, now)
                    self.ready.set()
            while len(frames) > 8:
                frames.pop(next(iter(frames)))

    def decode(self):
        enhancer = Enhancer()
        while not self.stop.is_set():
            if not self.ready.wait(.1):
                continue
            with self.lock:
                item, self.jpeg = self.jpeg, None
                self.ready.clear()
                settings = self.settings.copy()
            if item is None:
                continue
            jpeg, arrived = item
            try:
                start = time.perf_counter()
                img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                decoded = time.perf_counter()
                if img is None:
                    continue
                img = enhancer.apply(img, settings)
                rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                finished = time.perf_counter()
                with self.lock:
                    self.decode_ms = (decoded-start)*1000
                    self.filter_ms = (finished-decoded)*1000
                    self.image = (rgb, arrived)
            except (cv2.error, ValueError):
                continue

    def exchange(self, command, link):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect((self.host, self.control_port))
                with self.lock:
                    if self.link != link or self.stop.is_set():
                        return None, 'Connection changed', False
                sock.send(command.encode('ascii'))
                deadline = time.monotonic()+5
                while not self.stop.is_set():
                    with self.lock:
                        if self.link != link:
                            return None, 'Connection changed', False
                    remaining = deadline-time.monotonic()
                    if remaining <= 0:
                        break
                    sock.settimeout(min(.2, remaining))
                    try:
                        parts = sock.recv(128).decode('ascii', 'replace').split()
                    except socket.timeout:
                        continue
                    if parts and parts[0] == 'DIGIFPV_OK':
                        pair = parse_pair(parts[1:])
                        return (pair, 'Confirmed by VTX', False) if pair else (None, 'Invalid VTX reply', True)
                    if len(parts) >= 2 and parts[0] == 'DIGIFPV_ERR':
                        if parts[1] == 'APPLY_FAILED':
                            pair = parse_pair(parts[2:])
                            return pair, 'Apply failed; VTX rolled back', pair is None
                        return None, 'VTX error: '+parts[1], parts[1] == 'NOT_RECEIVER'
                return None, 'No control reply; check firmware/link', True
        except OSError as exc:
            return None, f'Control socket: {exc}', True

    def control(self):
        while not self.stop.is_set():
            try:
                req = self.requests.get(timeout=.2)
            except queue.Empty:
                continue
            token, link, kind, command = req
            self.results.put((req, self.exchange(command, link)))

    def close(self):
        self.stop.set()
        self.ready.set()
        self.video.close()
        self.discovery.close()
        for t in self.workers:
            t.join(timeout=.5)


class App:
    def __init__(self, root, receiver, settings):
        self.root, self.rx, self.settings = root, receiver, settings
        self.closed = self.full = False
        self.controls_visible = True
        self.photo = self.last_image = None
        self.last_arrival = 0.0
        self.paint_dirty = True
        self.link = (False, -1)
        self.actual = None
        self.pending = {}
        self.inflight = None
        self.want_get = False
        self.seq = 0
        self.last_edit = 0.0
        self.syncing = False
        self.display_count = 0
        self.stats_time = time.monotonic()
        self.previous = (0,0,0)
        self.display_fps = 0.0
        root.title('DigiCam-FPV | Ground Station')
        root.configure(bg=BG)
        root.geometry('1240x780')
        root.minsize(800, 520)
        self.style()
        self.build()
        root.protocol('WM_DELETE_WINDOW', self.close)
        for key, action in [('F11', self.toggle_full), ('Escape', self.exit_full),
                            ('f', self.toggle_full), ('h', lambda:self.flip('show_fps')),
                            ('e', lambda:self.flip('enhancement')), ('g', self.refresh),
                            ('s', self.save), ('r', self.reset), ('q', self.close)]:
            root.bind(f'<{key}>', lambda event, fn=action: fn())
        self.tick()

    def style(self):
        st = ttk.Style(self.root)
        st.theme_use('clam')
        st.configure('.', background=PANEL, foreground=FG, font=('Segoe UI', 10))
        st.configure('TFrame', background=PANEL)
        st.configure('TLabel', background=PANEL, foreground=FG)
        st.configure('Muted.TLabel', foreground=MUTED)
        st.configure('TButton', background=CARD, foreground=FG, padding=(9,7), bordercolor=LINE)
        st.map('TButton', background=[('active', '#263650'), ('disabled', PANEL)], foreground=[('disabled', MUTED)])
        st.configure('Accent.TButton', background=BLUE, foreground='white', bordercolor=BLUE)
        st.map('Accent.TButton', background=[('active', '#587cf0'), ('disabled', CARD)])
        st.configure('TCheckbutton', background=PANEL, foreground=FG, indicatorcolor=CARD)
        st.map('TCheckbutton', background=[('active', PANEL)], indicatorcolor=[('selected', BLUE)])
        st.configure('TCombobox', fieldbackground=CARD, background=CARD, foreground=FG, arrowcolor=FG, padding=5)
        st.map('TCombobox', fieldbackground=[('readonly', CARD)], foreground=[('readonly', FG)])
        st.configure('Horizontal.TScale', background=PANEL, troughcolor=LINE, sliderlength=15)
        st.configure('Vertical.TScrollbar', background=CARD, troughcolor=PANEL, arrowcolor=MUTED)
        self.root.option_add('*TCombobox*Listbox.background', CARD)
        self.root.option_add('*TCombobox*Listbox.foreground', FG)
        self.root.option_add('*TCombobox*Listbox.selectBackground', BLUE)

    def label(self, parent, text, color=FG, size=10, bold=False, **kw):
        return tk.Label(parent, text=text, bg=kw.pop('bg', PANEL), fg=color,
                        font=('Segoe UI', size, 'bold' if bold else 'normal'), **kw)

    def build(self):
        self.header = tk.Frame(self.root, bg=PANEL, padx=16, pady=12)
        self.header.pack(fill='x')
        self.label(self.header,'DigiCam', BLUE, 20, True).pack(side='left')
        self.label(self.header,'-FPV', PINK, 20, True).pack(side='left')
        self.label(self.header,'  /  DIGITAL GROUND STATION', MUTED, 10).pack(side='left', padx=8)
        self.link_label = self.label(self.header,'SEARCHING FOR VTX', MUTED, 10, True)
        self.link_label.pack(side='right')
        self.body = tk.Frame(self.root, bg=BG)
        self.body.pack(fill='both', expand=True)
        self.body.columnconfigure(0, weight=1)
        self.body.rowconfigure(0, weight=1)
        self.video_panel = tk.Frame(self.body, bg='#000000')
        self.video_panel.grid(row=0, column=0, sticky='nsew', padx=(12,6), pady=12)
        self.video = tk.Canvas(self.video_panel,bg='black',highlightthickness=0)
        self.video.pack(fill='both',expand=True)
        self.video.bind('<Configure>', lambda e: setattr(self,'paint_dirty',True))
        self.video.bind('<Double-Button-1>', lambda e: self.toggle_full())
        self.image_item = self.video.create_image(0,0,anchor='center')
        self.message_item = self.video.create_text(0,0,text='Waiting for video signal…',fill=MUTED,font=('Segoe UI',16),justify='center')
        self.fps_item = self.video.create_text(14,12,anchor='nw',fill=GREEN,font=('Consolas',14,'bold'),text='')
        self.full_btn = ttk.Button(self.video_panel,text='Full screen  [F11]',style='Accent.TButton',command=self.toggle_full)
        self.full_btn.place(relx=1,x=-12,y=12,anchor='ne')
        self.side = tk.Frame(self.body,bg=PANEL,width=320)
        self.side.grid(row=0,column=1,sticky='nsew',padx=(6,12),pady=12)
        self.side.grid_propagate(False)
        self.side.columnconfigure(0,weight=1); self.side.rowconfigure(0,weight=1)
        self.scroller = tk.Canvas(self.side,bg=PANEL,highlightthickness=0,width=290)
        self.scroller.grid(row=0,column=0,sticky='nsew')
        scrollbar=ttk.Scrollbar(self.side,orient='vertical',command=self.scroller.yview)
        scrollbar.grid(row=0,column=1,sticky='ns')
        self.scroller.configure(yscrollcommand=scrollbar.set)
        panel=tk.Frame(self.scroller,bg=PANEL,padx=13,pady=10)
        self.scroll_item=self.scroller.create_window(0,0,window=panel,anchor='nw')
        panel.bind('<Configure>',lambda e:self.scroller.configure(scrollregion=self.scroller.bbox('all')))
        self.scroller.bind('<Configure>',lambda e:self.scroller.itemconfigure(self.scroll_item,width=e.width))
        # Bind only the sidebar, not the whole application; scrolling over video does nothing.
        def wheel(e):
            if getattr(e,'num',None) in (4,5): delta=-1 if e.num==4 else 1
            else: delta=-int(e.delta/120) if abs(e.delta)>=120 else (-1 if e.delta>0 else 1)
            self.scroller.yview_scroll(delta,'units')
        self.section(panel,'01  /  VTX CAMERA',BLUE)
        self.confirmed=self.label(panel,'Confirmed: —',GREEN,10,True,anchor='w')
        self.confirmed.pack(fill='x',pady=(0,5))
        self.camera_status=self.label(panel,'Waiting for discovery…',MUTED,9,anchor='w',justify='left',wraplength=255)
        self.camera_status.pack(fill='x',pady=(0,8))
        self.mode_var=tk.StringVar(value='CIF  ·  400 × 296')
        self.mode_labels={f'{name}  ·  {w} × {h}':name for name,(w,h) in MODES.items()}
        self.mode_values={v:k for k,v in self.mode_labels.items()}
        self.label(panel,'Resolution',MUTED,10,anchor='w').pack(fill='x')
        self.mode_box=ttk.Combobox(panel,textvariable=self.mode_var,values=list(self.mode_labels),state='disabled')
        self.mode_box.pack(fill='x',pady=(3,8))
        self.mode_box.bind('<<ComboboxSelected>>',lambda e:self.edit('resolution',self.mode_labels[self.mode_var.get()]))
        self.quality_var=tk.DoubleVar(value=5)
        self.quality_text=self.label(panel,'JPEG quality: 5',FG,10,anchor='w')
        self.quality_text.pack(fill='x')
        self.quality_scale=ttk.Scale(panel,from_=0,to=63,variable=self.quality_var,command=self.quality_edit,state='disabled')
        self.quality_scale.pack(fill='x',pady=(2,0))
        self.label(panel,'0 = best quality   ·   63 = smallest JPEG',MUTED,9,anchor='w').pack(fill='x',pady=(0,7))
        buttons=tk.Frame(panel,bg=PANEL);buttons.pack(fill='x')
        self.read_btn=ttk.Button(buttons,text='Read VTX',command=self.refresh,state='disabled')
        self.read_btn.pack(side='left',fill='x',expand=True,padx=(0,4))
        self.apply_btn=ttk.Button(buttons,text='Apply now',style='Accent.TButton',command=self.apply_now,state='disabled')
        self.apply_btn.pack(side='left',fill='x',expand=True)
        self.label(panel,'Auto apply after 0.6 s · brief video pause possible',MUTED,9,wraplength=255,justify='left',anchor='w').pack(fill='x',pady=(6,0))
        self.section(panel,'02  /  PICTURE ENHANCEMENT',PINK)
        self.vars={};self.value_labels={};self.scales={}
        self.check(panel,'Enable enhancement','enhancement')
        self.check(panel,'Automatic low-light gain','auto_light')
        for text,key,lo,hi in [('Gamma','gamma',10,400),('Brightness','brightness',0,200),('Contrast','contrast',0,200),('Digital gain','gain',0,300),('Saturation','saturation',0,200),('Sharpen','sharpen',0,100)]:
            self.local_slider(panel,text,key,lo,hi)
        self.check(panel,'Noise reduction','denoise')
        self.section(panel,'03  /  DISPLAY',BLUE)
        self.check(panel,'Show FPS overlay','show_fps')
        self.check(panel,'Stretch video to fill (no crop)','stretch')
        row=tk.Frame(panel,bg=PANEL);row.pack(fill='x',pady=(12,2))
        ttk.Button(row,text='Save',command=self.save).pack(side='left',fill='x',expand=True,padx=(0,4))
        ttk.Button(row,text='Reset picture',command=self.reset).pack(side='left',fill='x',expand=True)
        self.save_status=self.label(panel,'Settings saved locally',MUTED,9,anchor='w');self.save_status.pack(fill='x',pady=5)
        def bind_tree(w):
            if not isinstance(w, (ttk.Combobox, ttk.Scale)):
                for event in ('<MouseWheel>','<Button-4>','<Button-5>'):
                    w.bind(event,wheel,add='+')
            for child in w.winfo_children(): bind_tree(child)
        bind_tree(self.side)
        self.footer=tk.Frame(self.root,bg=PANEL,padx=14,pady=8)
        self.footer.pack(fill='x')
        self.stats_labels={}
        for key,title in [('rx','RX FPS'),('display','DISPLAY FPS'),('bitrate','UDP Mbps'),('size','VIDEO SIZE'),('decode','DECODE ms'),('filter','FILTER ms')]:
            box=tk.Frame(self.footer,bg=PANEL);box.pack(side='left',expand=True,fill='x')
            self.label(box,title,MUTED,8,True).pack(anchor='w')
            val=self.label(box,'—',FG,13,True);val.pack(anchor='w');self.stats_labels[key]=val
        self.hide_btn=ttk.Button(self.footer,text='Hide controls',command=self.toggle_controls);self.hide_btn.pack(side='right')

    def section(self,parent,text,color):
        tk.Frame(parent,bg=LINE,height=1).pack(fill='x',pady=(12,9))
        self.label(parent,text,color,10,True,anchor='w').pack(fill='x',pady=(0,8))

    def check(self,parent,text,key):
        var=tk.IntVar(value=self.settings[key]);self.vars[key]=var
        ttk.Checkbutton(parent,text=text,variable=var,command=lambda:self.local_change(key,var.get())).pack(anchor='w',pady=3)

    def local_slider(self,parent,text,key,lo,hi):
        row=tk.Frame(parent,bg=PANEL);row.pack(fill='x',pady=(4,0))
        self.label(row,text,MUTED,10).pack(side='left')
        lbl=self.label(row,self.format_value(key,self.settings[key]),FG,10,True);lbl.pack(side='right')
        self.value_labels[key]=lbl
        var=tk.IntVar(value=self.settings[key]);self.vars[key]=var
        scale=ttk.Scale(parent,from_=lo,to=hi,variable=var,command=lambda value,k=key:self.local_change(k,int(round(float(value)))))
        scale.pack(fill='x');self.scales[key]=scale

    @staticmethod
    def format_value(key,val):
        if key=='brightness':return f'{val-100:+d}'
        if key=='sharpen':return f'{val}%'
        return f'{val/100:.2f}×'

    def local_change(self,key,value):
        low,high=LIMITS.get(key,(0,1));value=max(low,min(high,int(value)))
        self.settings[key]=value
        if key in self.value_labels:self.value_labels[key].configure(text=self.format_value(key,value))
        self.rx.update_settings(self.settings)
        if key in ('stretch','show_fps'):self.paint_dirty=True

    def flip(self,key):
        self.vars[key].set(1-self.settings[key]);self.local_change(key,self.vars[key].get())

    def reset(self):
        for key,value in DEFAULTS.items():
            self.vars[key].set(value);self.local_change(key,value)
        self.save_status.configure(text='Local defaults restored; VTX unchanged')

    def save(self):
        try:
            tmp=SETTINGS_FILE.with_suffix('.json.tmp')
            tmp.write_text(json.dumps(self.settings,indent=2)+'\n',encoding='utf-8')
            os.replace(tmp,SETTINGS_FILE)
            self.save_status.configure(text='Local settings saved')
        except OSError as exc:
            self.save_status.configure(text='Save failed: '+str(exc)[:100])

    def quality_edit(self,value):
        q=max(0,min(63,int(round(float(value)))))
        self.quality_text.configure(text=f'JPEG quality: {q}')
        if not self.syncing and self.link[0]:self.edit('quality',q)

    def edit(self,field,value):
        if self.syncing or not self.link[0]:return
        self.pending[field]=value;self.last_edit=time.monotonic()
        self.camera_status.configure(text='Camera edit pending…')

    def refresh(self):
        if self.link[0]:self.want_get=True

    def apply_now(self):
        if not self.link[0]:return
        if self.actual is None:
            self.pending.update(resolution=self.mode_labels[self.mode_var.get()],quality=int(round(self.quality_var.get())))
        else:
            for k,v,a in [('resolution',self.mode_labels[self.mode_var.get()],self.actual[0]),('quality',int(round(self.quality_var.get())),self.actual[1])]:
                if v!=a:self.pending[k]=v
        self.last_edit=0

    def send(self,kind,cmd):
        self.seq+=1
        self.inflight=(self.seq,self.link,kind,cmd)
        self.rx.requests.put(self.inflight)
        self.camera_status.configure(text='Reading camera…' if kind=='GET' else 'Applying camera settings…')

    def camera_tick(self,link):
        if link!=self.link:
            self.link=link;self.actual=None;self.pending.clear();self.want_get=link[0]
            self.paint_dirty=True
            self.confirmed.configure(text='Confirmed: —')
            self.camera_status.configure(text='Reading VTX…' if link[0] else 'Waiting for VTX discovery…')
            self.link_label.configure(text='VTX CONNECTED' if link[0] else 'SEARCHING FOR VTX',fg=GREEN if link[0] else MUTED)
        while True:
            try:req,(pair,status,recheck)=self.rx.results.get_nowait()
            except queue.Empty:break
            if req!=self.inflight:continue
            self.inflight=None
            if req[1]!=self.link or not self.link[0]:continue
            self.actual=pair
            self.camera_status.configure(text=status)
            if pair:
                self.confirmed.configure(text=f'Confirmed: {pair[0]}  /  JPEG {pair[1]}')
                self.syncing=True
                try:
                    if 'resolution' not in self.pending:self.mode_var.set(self.mode_values[pair[0]])
                    if 'quality' not in self.pending:
                        self.quality_var.set(pair[1]);self.quality_text.configure(text=f'JPEG quality: {pair[1]}')
                finally:self.syncing=False
            else:self.confirmed.configure(text='Confirmed: unknown')
            if req[2]=='SET' and recheck:self.want_get=True
        self.mode_box.configure(state='readonly' if link[0] else 'disabled')
        self.quality_scale.configure(state='normal' if link[0] else 'disabled')
        for b in (self.read_btn,self.apply_btn):b.configure(state='normal' if link[0] and self.inflight is None else 'disabled')
        if not link[0] or self.inflight is not None:return
        if self.want_get:
            self.want_get=False;self.send('GET','DIGIFPV_GET')
        elif self.pending and time.monotonic()-self.last_edit>=.6:
            changes,self.pending=self.pending,{}
            if self.actual:
                for key,val in zip(('resolution','quality'),self.actual):
                    if changes.get(key)==val:changes.pop(key)
            if changes:self.send('SET',f"DIGIFPV_SET {changes.get('resolution','KEEP')} {changes.get('quality','KEEP')}")
            else:self.camera_status.configure(text='Confirmed by VTX')

    def toggle_controls(self):
        if self.full:return
        self.controls_visible=not self.controls_visible
        if self.controls_visible:self.side.grid()
        else:self.side.grid_remove()
        self.hide_btn.configure(text='Hide controls' if self.controls_visible else 'Show controls')
        self.paint_dirty=True

    def toggle_full(self):
        if self.full:self.exit_full();return
        self.full=True
        self.header.pack_forget();self.footer.pack_forget();self.side.grid_remove()
        self.video_panel.grid_configure(padx=0,pady=0)
        self.root.attributes('-fullscreen',True)
        self.full_btn.configure(text='Exit full screen  [Esc]')
        self.paint_dirty=True

    def exit_full(self):
        if not self.full:return
        self.full=False
        self.root.attributes('-fullscreen',False)
        self.header.pack(fill='x',before=self.body);self.footer.pack(fill='x',after=self.body)
        if self.controls_visible:self.side.grid()
        self.video_panel.grid_configure(padx=(12,6),pady=12)
        self.full_btn.configure(text='Full screen  [F11]');self.paint_dirty=True

    def paint(self,now):
        w,h=self.video.winfo_width(),self.video.winfo_height()
        if w<2 or h<2:return
        self.video.coords(self.image_item,w//2,h//2);self.video.coords(self.message_item,w//2,h//2)
        valid=self.last_image is not None and now-self.last_arrival<=1.0
        if valid:
            img=self.last_image;ih,iw=img.shape[:2]
            if self.settings['stretch']:dw,dh=w,h
            else:
                scale=min(w/iw,h/ih);dw,dh=max(1,int(iw*scale)),max(1,int(ih*scale))
            if (dw,dh)!=(iw,ih):img=cv2.resize(img,(dw,dh),interpolation=cv2.INTER_LINEAR)
            self.photo=ImageTk.PhotoImage(Image.fromarray(img))
            self.video.itemconfigure(self.image_item,image=self.photo,state='normal')
            self.video.itemconfigure(self.message_item,state='hidden')
            self.video.itemconfigure(self.fps_item,text=f'{self.display_fps:.0f} FPS',state='normal' if self.settings['show_fps'] else 'hidden')
        else:
            self.video.itemconfigure(self.image_item,state='hidden');self.photo=None
            self.video.itemconfigure(self.fps_item,state='hidden')
            self.video.itemconfigure(self.message_item,state='normal',text='DigiCam-FPV\n\n'+('Video signal lost' if self.link[0] else 'Connect to DigiCam-FPV VTX Wi-Fi'))
        self.paint_dirty=False

    def tick(self):
        if self.closed:return
        now=time.monotonic()
        link,rx,byte_count,decode,filter_ms,error=self.rx.snapshot()
        self.camera_tick(link)
        if error:self.link_label.configure(text=error,fg=PINK)
        item=self.rx.take_image()
        if item is not None:
            self.last_image,self.last_arrival=item
            if now-self.last_arrival<=1:
                self.display_count+=1;self.paint_dirty=True
        if self.last_image is not None and now-self.last_arrival>1:
            self.last_image=None;self.paint_dirty=True
        elapsed=now-self.stats_time
        if elapsed>=1:
            old_rx,old_bytes,old_display=self.previous
            self.display_fps=(self.display_count-old_display)/elapsed
            size='—' if self.last_image is None else f'{self.last_image.shape[1]} × {self.last_image.shape[0]}'
            vals=dict(rx=f'{(rx-old_rx)/elapsed:.1f}',display=f'{self.display_fps:.1f}',bitrate=f'{(byte_count-old_bytes)*8/elapsed/1e6:.2f}',size=size,decode=f'{decode:.2f}',filter=f'{filter_ms:.2f}')
            for k,v in vals.items():self.stats_labels[k].configure(text=v)
            self.previous=(rx,byte_count,self.display_count);self.stats_time=now
            self.video.itemconfigure(self.fps_item,text=f'{self.display_fps:.0f} FPS')
        if self.paint_dirty:self.paint(now)
        self.root.after(8,self.tick)

    def close(self):
        if self.closed:return
        self.closed=True;self.save();self.rx.close();self.root.destroy()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host',default='192.168.4.1',help='VTX IP address')
    p.add_argument('--video-port',type=int,default=1234)
    p.add_argument('--control-port',type=int,default=1235)
    args=p.parse_args()
    cv2.setUseOptimized(True);cv2.setNumThreads(2)
    settings=load_settings()
    try:rx=Receiver(args.host,args.video_port,args.control_port,settings)
    except OSError as exc:p.exit(1,f'Cannot start receiver: {exc}\nClose any other VRX using UDP port {args.video_port}.\n')
    try:
        root=tk.Tk();app=App(root,rx,settings);root.mainloop()
    finally:rx.close()


if __name__=='__main__':main()
