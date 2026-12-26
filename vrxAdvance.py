
import socket
import cv2
import numpy as np
import threading
import time
import struct
import json
import os
import queue

# =====================================================
# NETWORK CONFIGURATION
# =====================================================

VTX_IP = "192.168.4.1"

UDP_IP = "0.0.0.0"
UDP_PORT = 1234
DISCOVERY_PORT = 1235

DISCOVERY_MSG = b"DIGIFPV_DISCOVER"
ACK_MSG = b"DIGIFPV_ACK"

HEARTBEAT_INTERVAL = 1.0
FRAME_TIMEOUT = 0.15
MAX_PENDING_FRAMES = 8
CAMERA_DEBOUNCE = 0.6  # seconds after the last slider movement
CAMERA_REPLY_TIMEOUT = 5.0

# =====================================================
# APPLICATION CONFIGURATION
# =====================================================

WINDOW = "DIGI-FPV"
CONTROL = "DIGI-FPV Settings"
CAMERA_CONTROL = "DIGI-FPV VTX Camera"

SETTINGS_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "digifpv_settings.json"
)

cv2.setUseOptimized(True)
cv2.setNumThreads(2)

# =====================================================
# DEFAULT PICTURE SETTINGS
# =====================================================

DEFAULT_SETTINGS = {
    "enhancement": 1,
    "gamma": 180,
    "brightness": 100,
    "contrast": 110,
    "gain": 120,
    "saturation": 100,
    "sharpen": 0,
    "denoise": 0,
    "auto_light": 0,
    "show_fps": 1
}

settings = DEFAULT_SETTINGS.copy()

# =====================================================
# LOAD SAVED SETTINGS
# =====================================================

def load_settings():

    try:

        with open(SETTINGS_FILE, "r") as file:

            saved = json.load(file)

        for key in DEFAULT_SETTINGS:

            if key in saved:
                settings[key] = int(saved[key])

        print("Saved settings loaded.")

    except (OSError, ValueError, TypeError):

        print("Using default settings.")


def save_settings():

    try:

        with open(SETTINGS_FILE, "w") as file:

            json.dump(
                settings,
                file,
                indent=4
            )

        print("Settings saved.")

    except OSError as error:

        print("Settings save failed:", error)


load_settings()

# =====================================================
# VIDEO UDP SOCKET
# =====================================================

video_socket = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

video_socket.setsockopt(
    socket.SOL_SOCKET,
    socket.SO_RCVBUF,
    2 * 1024 * 1024
)

video_socket.bind(
    (UDP_IP, UDP_PORT)
)

video_socket.settimeout(0.1)

# =====================================================
# DISCOVERY UDP SOCKET
# =====================================================

discovery_socket = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

discovery_socket.settimeout(0.5)

# =====================================================
# SHARED VARIABLES
# =====================================================

stop_event = threading.Event()

frame_lock = threading.Lock()
frame_event = threading.Event()

latest_jpeg = None

received_frames = 0
received_bytes = 0
displayed_frames = 0

connected = False
connection_generation = 0

# =====================================================
# AUTOMATIC VTX DISCOVERY THREAD
# =====================================================

def discovery_thread():

    global connected, connection_generation

    last_ack = 0.0

    print("Searching for DIGI-FPV VTX...")

    while not stop_event.is_set():

        cycle_start = time.monotonic()

        try:

            # Send discovery / heartbeat
            discovery_socket.sendto(
                DISCOVERY_MSG,
                (VTX_IP, DISCOVERY_PORT)
            )

            # Wait for acknowledgement
            data, address = discovery_socket.recvfrom(128)

            if data == ACK_MSG and address[0] == VTX_IP:

                last_ack = time.monotonic()

                if not connected:

                    connection_generation += 1
                    connected = True

                    print("VTX connected:", address[0])

                    print(
                        "RX IP:",
                        discovery_socket.getsockname()[0]
                    )

        except socket.timeout:

            pass

        except OSError:

            if stop_event.is_set():
                break

        # Check connection timeout
        if connected:

            if time.monotonic() - last_ack > 5.0:

                connected = False

                print("VTX disconnected.")
                print("Searching again...")

        elapsed = time.monotonic() - cycle_start

        stop_event.wait(
            max(0, HEARTBEAT_INTERVAL - elapsed)
        )

# =====================================================
# FRAME ID COMPARISON
# =====================================================

def is_newer(frame_id, previous_id):

    if previous_id is None:
        return True

    difference = (
        frame_id - previous_id
    ) & 0xFFFF

    return 0 < difference < 32768

# =====================================================
# HIGH-SPEED UDP RECEIVER THREAD
# =====================================================

def receiver_thread():

    global latest_jpeg
    global received_frames
    global received_bytes

    frames = {}

    last_frame_id = None
    last_frame_time = 0.0

    last_cleanup = time.monotonic()

    while not stop_event.is_set():

        try:

            data, address = video_socket.recvfrom(1500)

        except socket.timeout:

            continue

        except OSError:

            break

        if len(data) < 6:
            continue

        # Accept video from the ESP32 only
        if address[0] != VTX_IP:
            continue

        received_bytes += len(data)

        # Decode original 6-byte packet header
        frame_id, packet_id, total_packets = \
            struct.unpack_from("<HHH", data)

        payload = data[6:]

        if not 0 < total_packets <= 2048:
            continue

        if packet_id >= total_packets:
            continue

        now = time.monotonic()

        # Resynchronize after transmitter restart
        if now - last_frame_time > 1.0:

            last_frame_id = None

        # Ignore outdated frames
        if not is_newer(frame_id, last_frame_id):
            continue

        if frame_id not in frames:

            frames[frame_id] = {
                "packets": {},
                "total": total_packets,
                "time": now
            }

        frame = frames[frame_id]

        if frame["total"] != total_packets:
            continue

        frame["packets"][packet_id] = payload

        # Complete JPEG frame received
        if len(frame["packets"]) == total_packets:

            jpeg = b"".join(
                frame["packets"][i]
                for i in range(total_packets)
            )

            frames.pop(frame_id, None)

            # Retain newest frame only
            with frame_lock:

                latest_jpeg = jpeg
                frame_event.set()

            received_frames += 1

            last_frame_id = frame_id
            last_frame_time = now

        # Remove incomplete frames
        if now - last_cleanup >= 0.05:

            for fid in list(frames):

                if now - frames[fid]["time"] > FRAME_TIMEOUT:

                    frames.pop(fid, None)

            last_cleanup = now

        # Limit pending frame memory
        while len(frames) > MAX_PENDING_FRAMES:

            oldest = next(iter(frames))

            frames.pop(oldest, None)

# =====================================================
# DISPLAY WINDOWS
# =====================================================

cv2.namedWindow(
    WINDOW,
    cv2.WINDOW_NORMAL
)

cv2.resizeWindow(
    WINDOW,
    960,
    720
)

cv2.namedWindow(
    CONTROL,
    cv2.WINDOW_NORMAL
)

cv2.resizeWindow(
    CONTROL,
    480,
    500
)

# =====================================================
# REAL-TIME PICTURE CONTROLS
# =====================================================

controls = [
    ("Enhancement", "enhancement", 1),
    ("Gamma x100", "gamma", 400),
    ("Brightness", "brightness", 200),
    ("Contrast x100", "contrast", 200),
    ("Gain x100", "gain", 300),
    ("Saturation x100", "saturation", 200),
    ("Sharpen", "sharpen", 100),
    ("Denoise", "denoise", 1),
    ("Auto Light", "auto_light", 1),
    ("Show FPS", "show_fps", 1)
]


def create_control(label, name, maximum):

    settings[name] = max(
        0,
        min(maximum, settings[name])
    )

    def callback(value):

        settings[name] = value

    cv2.createTrackbar(
        label,
        CONTROL,
        settings[name],
        maximum,
        callback
    )


for label, name, maximum in controls:

    create_control(
        label,
        name,
        maximum
    )

# =====================================================
# LIVE VTX CAMERA CONTROL (separate from local enhancement)
# =====================================================

# Order matches the firmware's supported resolution names.
CAMERA_MODES = (
    ("QQVGA", "160x120"),
    ("QVGA", "320x240"),
    ("CIF", "400x296"),
    ("HVGA", "480x320"),
    ("VGA", "640x480"),
    ("SVGA", "800x600"),
    ("XGA", "1024x768"),
    ("SXGA", "1280x1024"),
    ("UXGA", "1600x1200"),
)
CAMERA_NAMES = tuple(mode[0] for mode in CAMERA_MODES)
RESOLUTION_SLIDER = "Resolution (0-8)"
QUALITY_SLIDER = "JPEG (0 best, 63 smallest)"

camera_requests = queue.Queue()
camera_results = queue.Queue()


def parse_camera_pair(tokens):
    if len(tokens) != 2 or tokens[0] not in CAMERA_NAMES:
        return None
    try:
        quality = int(tokens[1])
    except ValueError:
        return None
    if not 0 <= quality <= 63:
        return None
    return (CAMERA_NAMES.index(tokens[0]), quality)


def camera_exchange(command):
    """Return (confirmed settings, status, whether to requery after SET).

    Each request has its own UDP socket, so a late camera reply normally
    cannot be mistaken for a heartbeat ACK or the next camera transaction.
    No automatic SET retransmission: a lost ACK may mean it applied.
    """
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((VTX_IP, DISCOVERY_PORT))
            sock.send(command.encode("ascii"))
            deadline = time.monotonic() + CAMERA_REPLY_TIMEOUT
            while not stop_event.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, "No VTX control reply (check firmware/link)", True
                sock.settimeout(min(0.2, remaining))
                try:
                    data = sock.recv(128)
                except socket.timeout:
                    continue
                tokens = data.decode("ascii", errors="replace").split()
                if tokens and tokens[0] == "DIGIFPV_OK":
                    pair = parse_camera_pair(tokens[1:])
                    if pair is not None:
                        return pair, "Confirmed by VTX", False
                    return None, "Invalid VTX settings reply", True
                if len(tokens) >= 2 and tokens[0] == "DIGIFPV_ERR":
                    reason = tokens[1]
                    if reason == "APPLY_FAILED":
                        pair = parse_camera_pair(tokens[2:])
                        return pair, "Apply failed; VTX rolled back", pair is None
                    return None, "VTX error: " + reason[:40], reason == "NOT_RECEIVER"
                # Ignore unrelated replies until the deadline.
    except OSError as error:
        return None, "Control socket error: " + str(error)[:40], True
    return None, "Control stopped", False


def camera_worker_loop():
    # Only this thread performs control socket I/O; never blocks OpenCV.
    while not stop_event.is_set():
        try:
            request = camera_requests.get(timeout=0.2)
        except queue.Empty:
            continue
        result = camera_exchange(request[2])
        camera_results.put((request, result))


class CameraControls:
    """All GUI operations and slider state stay on the main thread."""

    def __init__(self):
        self.link = (False, -1)
        self.actual = None
        self.shown = {"resolution": CAMERA_NAMES.index("VGA"), "quality": 5}
        self.pending = {}
        self.last_edit = 0.0
        self.inflight = None
        self.want_get = False
        self.syncing = True
        self.status = "Waiting for VTX discovery..."
        self.last_panel = None

        cv2.namedWindow(CAMERA_CONTROL, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(CAMERA_CONTROL, 760, 300)
        cv2.createTrackbar(
            RESOLUTION_SLIDER, CAMERA_CONTROL, self.shown["resolution"],
            len(CAMERA_MODES) - 1, lambda value: self.edit("resolution", value)
        )
        cv2.createTrackbar(
            QUALITY_SLIDER, CAMERA_CONTROL, self.shown["quality"],
            63, lambda value: self.edit("quality", value)
        )
        self.syncing = False

    def edit(self, field, value):
        if self.syncing or value == self.shown[field]:
            return
        self.shown[field] = value
        # Never replay offline settings or automatically override a VTX
        # when a new connection is established.
        if not self.link[0]:
            return
        self.pending[field] = value
        self.last_edit = time.monotonic()

    def sync_sliders(self, pair):
        self.syncing = True
        try:
            for field, label, value in (
                ("resolution", RESOLUTION_SLIDER, pair[0]),
                ("quality", QUALITY_SLIDER, pair[1]),
            ):
                # Preserve edits made while the previous command was in flight.
                if field not in self.pending:
                    if self.shown[field] != value:
                        self.shown[field] = value
                        cv2.setTrackbarPos(label, CAMERA_CONTROL, value)
        finally:
            self.syncing = False

    def request(self, kind, command):
        # At most one transaction in flight. The link tag rejects old
        # replies if discovery reconnects while a transaction is pending.
        self.inflight = (self.link, kind, command)
        camera_requests.put(self.inflight)
        self.status = "Reading camera..." if kind == "GET" else "Applying camera settings..."
        print("VTX control:", command)

    def refresh(self):
        if self.link[0]:
            self.want_get = True

    def tick(self):
        link = (connected, connection_generation)
        if link != self.link:
            self.link = link
            self.actual = None
            self.pending.clear()
            self.want_get = link[0]
            self.status = "Waiting to read VTX..." if link[0] else "Waiting for VTX discovery..."

        while True:
            try:
                request, result = camera_results.get_nowait()
            except queue.Empty:
                break
            if request != self.inflight:
                continue
            self.inflight = None
            if request[0] != self.link or not self.link[0]:
                continue
            pair, self.status, recheck = result
            self.actual = pair
            if pair is not None:
                self.sync_sliders(pair)
            print("VTX control:", self.status,
                  "" if pair is None else f"{CAMERA_NAMES[pair[0]]} JPEG {pair[1]}")
            # Verify actual state after an ambiguous SET result. Do not
            # resend the write, and do not loop on unsupported firmware.
            if request[1] == "SET" and recheck:
                self.want_get = True

        if self.link[0] and self.inflight is None:
            if self.want_get:
                self.want_get = False
                self.request("GET", "DIGIFPV_GET")
            elif self.pending and time.monotonic() - self.last_edit >= CAMERA_DEBOUNCE:
                # Only send changed fields; KEEP protects the other field
                # even when GET failed and actual settings are unknown.
                changes = self.pending.copy()
                self.pending.clear()
                if self.actual is not None:
                    for field, value in zip(("resolution", "quality"), self.actual):
                        if changes.get(field) == value:
                            changes.pop(field, None)
                if changes:
                    resolution = CAMERA_NAMES[changes["resolution"]] if "resolution" in changes else "KEEP"
                    quality = changes.get("quality", "KEEP")
                    self.request("SET", f"DIGIFPV_SET {resolution} {quality}")
                elif self.actual is not None:
                    self.status = "Confirmed by VTX"

        self.draw_panel()

    def draw_panel(self):
        name, dimensions = CAMERA_MODES[self.shown["resolution"]]
        requested = f"Selected: {name} ({dimensions}) | JPEG {self.shown['quality']}"
        if self.actual is None:
            actual = "VTX confirmed: unknown"
        else:
            index, quality = self.actual
            mode, size = CAMERA_MODES[index]
            actual = f"VTX confirmed: {mode} ({size}) | JPEG {quality}"
        status = self.status
        if self.pending and self.link[0]:
            status += " | Edit pending"
        lines = (
            requested, actual, status,
            "0 = highest quality / largest JPEG; 63 = lowest",
            "0 QQVGA | 1 QVGA | 2 CIF | 3 HVGA | 4 VGA",
            "5 SVGA | 6 XGA | 7 SXGA | 8 UXGA",
            "G: read VTX settings | Changes may briefly interrupt video",
        )
        if lines == self.last_panel:
            return
        self.last_panel = lines
        panel = np.full((212, 760, 3), 28, dtype=np.uint8)
        for i, line in enumerate(lines):
            color = (80, 225, 120) if i == 1 and self.actual is not None else (225, 225, 225)
            cv2.putText(panel, line, (12, 24 + 28 * i),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.53, color, 1, cv2.LINE_AA)
        cv2.imshow(CAMERA_CONTROL, panel)


camera_controls = CameraControls()

# =====================================================
# FAST IMAGE ENHANCEMENT
# =====================================================

pixel_values = np.arange(
    256,
    dtype=np.float32
)

lut = None
last_lut_settings = None

auto_gain = 1.0
auto_counter = 0


def enhance(img):

    global lut
    global last_lut_settings
    global auto_gain
    global auto_counter

    if not settings["enhancement"]:
        return img

    gamma = max(
        0.1,
        settings["gamma"] / 100.0
    )

    brightness = settings["brightness"] - 100

    contrast = settings["contrast"] / 100.0

    gain = settings["gain"] / 100.0

    saturation = settings["saturation"] / 100.0

    # -------------------------------------------------
    # AUTOMATIC DIGITAL LIGHT COMPENSATION
    # -------------------------------------------------

    if settings["auto_light"]:

        auto_counter += 1

        if auto_counter >= 10:

            mean_light = float(
                img[::8, ::8].mean()
            )

            desired_gain = np.clip(
                80.0 / max(mean_light, 1.0),
                0.7,
                2.5
            )

            auto_gain = (
                0.8 * auto_gain +
                0.2 * desired_gain
            )

            auto_counter = 0

    else:

        auto_gain = 1.0

    gain = round(gain * auto_gain, 2)

    # -------------------------------------------------
    # COMBINED LOOKUP TABLE
    # -------------------------------------------------

    current_settings = (
        gamma,
        brightness,
        contrast,
        gain
    )

    if current_settings != last_lut_settings:

        values = np.clip(
            pixel_values * gain,
            0,
            255
        )

        values = 255.0 * np.power(
            values / 255.0,
            1.0 / gamma
        )

        values = (
            (values - 128.0) * contrast
            + 128.0
            + brightness
        )

        lut = np.clip(
            values,
            0,
            255
        ).astype(np.uint8)

        last_lut_settings = current_settings

    # -------------------------------------------------
    # OPTIONAL NOISE REDUCTION
    # -------------------------------------------------

    if settings["denoise"]:

        img = cv2.GaussianBlur(
            img,
            (3, 3),
            0
        )

    # Gamma, brightness, contrast and gain
    img = cv2.LUT(img, lut)

    # -------------------------------------------------
    # OPTIONAL SATURATION
    # -------------------------------------------------

    if saturation != 1.0:

        gray = cv2.cvtColor(
            img,
            cv2.COLOR_BGR2GRAY
        )

        gray = cv2.cvtColor(
            gray,
            cv2.COLOR_GRAY2BGR
        )

        img = cv2.addWeighted(
            img,
            saturation,
            gray,
            1.0 - saturation,
            0
        )

    # -------------------------------------------------
    # OPTIONAL SHARPENING
    # -------------------------------------------------

    if settings["sharpen"] > 0:

        strength = settings["sharpen"] / 100.0

        blurred = cv2.GaussianBlur(
            img,
            (3, 3),
            0
        )

        img = cv2.addWeighted(
            img,
            1.0 + strength,
            blurred,
            -strength,
            0
        )

    return img

# =====================================================
# START BACKGROUND THREADS
# =====================================================

rx_worker = threading.Thread(
    target=receiver_thread,
    daemon=True
)

discovery_worker = threading.Thread(
    target=discovery_thread,
    daemon=True
)

camera_worker = threading.Thread(
    target=camera_worker_loop,
    daemon=True
)

rx_worker.start()
discovery_worker.start()
camera_worker.start()

print("============================")
print("DIGI-FPV VIDEO RECEIVER")
print("============================")
print("Video port:", UDP_PORT)
print("Discovery port:", DISCOVERY_PORT)
print("Waiting for video...")
print()
print("Q = Quit")
print("F = Toggle fullscreen")
print("H = Toggle FPS")
print("E = Toggle enhancement")
print("S = Save settings")
print("R = Reset local picture settings")
print("G = Read VTX camera settings")
print("Use the VTX Camera window to change resolution and JPEG quality.")
print("============================")

# =====================================================
# PERFORMANCE VARIABLES
# =====================================================

last_time = time.monotonic()

last_rx_count = 0
last_display_count = 0
last_byte_count = 0

rx_fps = 0.0
display_fps = 0.0
bitrate = 0.0

decode_ms = 0.0
filter_ms = 0.0

fullscreen = False

last_video_time = 0.0
waiting_screen = False

# =====================================================
# MAIN DISPLAY LOOP
# =====================================================

try:

    while not stop_event.is_set():

        frame_event.wait(timeout=0.005)

        jpeg = None

        with frame_lock:

            if latest_jpeg is not None:

                jpeg = latest_jpeg
                latest_jpeg = None

            frame_event.clear()

        if jpeg is not None:

            # -----------------------------------------
            # JPEG DECODING
            # -----------------------------------------

            start = time.perf_counter()

            img = cv2.imdecode(
                np.frombuffer(
                    jpeg,
                    dtype=np.uint8
                ),
                cv2.IMREAD_COLOR
            )

            decode_ms = (
                time.perf_counter() - start
            ) * 1000.0

            if img is not None:

                # -------------------------------------
                # IMAGE ENHANCEMENT
                # -------------------------------------

                start = time.perf_counter()

                img = enhance(img)

                filter_ms = (
                    time.perf_counter() - start
                ) * 1000.0

                # -------------------------------------
                # OPTIONAL FPS OVERLAY
                # -------------------------------------

                if settings["show_fps"]:

                    text = f"{display_fps:.0f} FPS"

                    # Black outline
                    cv2.putText(
                        img,
                        text,
                        (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 0, 0),
                        3,
                        cv2.LINE_AA
                    )

                    # Green FPS text
                    cv2.putText(
                        img,
                        text,
                        (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 255, 0),
                        1,
                        cv2.LINE_AA
                    )

                cv2.imshow(
                    WINDOW,
                    img
                )

                displayed_frames += 1

                last_video_time = time.monotonic()
                waiting_screen = False

        # ---------------------------------------------
        # NO VIDEO / SIGNAL LOST SCREEN
        # ---------------------------------------------

        now = time.monotonic()

        if now - last_video_time > 1.0:

            if not waiting_screen:

                blank = np.zeros(
                    (480, 640, 3),
                    dtype=np.uint8
                )

                cv2.putText(
                    blank,
                    "DIGI-FPV",
                    (180, 210),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1.5,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA
                )

                cv2.putText(
                    blank,
                    "Waiting for video signal...",
                    (125, 260),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 200, 255),
                    1,
                    cv2.LINE_AA
                )

                cv2.imshow(
                    WINDOW,
                    blank
                )

                waiting_screen = True

        # ---------------------------------------------
        # PERFORMANCE STATISTICS
        # ---------------------------------------------

        elapsed = now - last_time

        if elapsed >= 1.0:

            rx_count = received_frames
            display_count = displayed_frames
            byte_count = received_bytes

            rx_fps = (
                rx_count - last_rx_count
            ) / elapsed

            display_fps = (
                display_count - last_display_count
            ) / elapsed

            bitrate = (
                (byte_count - last_byte_count)
                * 8 / elapsed / 1_000_000
            )

            print(
                f"RX: {rx_fps:.1f} FPS | "
                f"Display: {display_fps:.1f} FPS | "
                f"Decode: {decode_ms:.2f} ms | "
                f"Filter: {filter_ms:.2f} ms | "
                f"Bitrate: {bitrate:.2f} Mbps"
            )

            last_rx_count = rx_count
            last_display_count = display_count
            last_byte_count = byte_count

            last_time = now

        # ---------------------------------------------
        # KEYBOARD CONTROLS
        # ---------------------------------------------

        camera_controls.tick()

        if hasattr(cv2, "pollKey"):

            key = cv2.pollKey() & 0xFF

        else:

            key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):

            break

        elif key == ord("f"):

            fullscreen = not fullscreen

            cv2.setWindowProperty(
                WINDOW,
                cv2.WND_PROP_FULLSCREEN,
                cv2.WINDOW_FULLSCREEN
                if fullscreen
                else cv2.WINDOW_NORMAL
            )

        elif key == ord("h"):

            cv2.setTrackbarPos(
                "Show FPS",
                CONTROL,
                1 - settings["show_fps"]
            )

        elif key == ord("e"):

            cv2.setTrackbarPos(
                "Enhancement",
                CONTROL,
                1 - settings["enhancement"]
            )

        elif key == ord("g"):

            camera_controls.refresh()

        elif key == ord("s"):

            save_settings()

        elif key == ord("r"):

            for label, name, maximum in controls:

                cv2.setTrackbarPos(
                    label,
                    CONTROL,
                    DEFAULT_SETTINGS[name]
                )

            auto_gain = 1.0

            print("Default settings restored.")

except KeyboardInterrupt:

    pass

finally:

    # Automatically save picture settings
    save_settings()

    stop_event.set()

    video_socket.close()
    discovery_socket.close()

    rx_worker.join(timeout=1.0)
    discovery_worker.join(timeout=1.0)
    camera_worker.join(timeout=1.0)

    cv2.destroyAllWindows()

    print("DIGI-FPV receiver stopped.")
