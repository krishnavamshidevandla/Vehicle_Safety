import sys
import math
import can
import json
import socket

from PySide6.QtCore import Qt, QThread, Signal, QRect

from PySide6.QtGui import (
    QPainter, QColor, QPen, QBrush, QFont, QLinearGradient
)

from PySide6.QtWidgets import (
    QApplication,
    QWidget,
    QMainWindow
)


# =========================================================
# CONFIGURATION
# =========================================================

CAN_CHANNEL = "can0"

THROTTLE_ID = 0x200
RAIN_ID = 0x401
DISTANCE_ID = 0x101

CAUTION_DISTANCE = 80
CRITICAL_DISTANCE = 30

UDP_HOST = "127.0.0.1"
UDP_PORT = 5005

# Dashboard colors
COLOR_CLEAR = "#43E66C"
COLOR_WARNING = "#FF9F1C"
COLOR_CRITICAL = "#FF3030"
COLOR_UNKNOWN = "#858B93"


# =========================================================
# CAN RECEIVER
# =========================================================

class CanWorker(QThread):

    telemetry = Signal(dict)
    error = Signal(str)

    def __init__(self):

        super().__init__()

        self.running = True
        self.bus = None

    def run(self):

        try:

            self.bus = can.Bus(
                interface="socketcan",
                channel=CAN_CHANNEL
            )

            while self.running:

                msg = self.bus.recv(timeout=0.1)

                if msg is None:
                    continue

                data = {}

                # THROTTLE
                if msg.arbitration_id == THROTTLE_ID:

                    if len(msg.data) >= 1:
                        data["throttle"] = msg.data[0]

                # RAIN SENSOR
                elif msg.arbitration_id == RAIN_ID:

                    if len(msg.data) >= 1:
                        data["rain"] = msg.data[0]

                # ULTRASONIC DISTANCE
                elif msg.arbitration_id == DISTANCE_ID:

                    if len(msg.data) >= 2:

                        distance = (
                            (msg.data[0] << 8) |
                            msg.data[1]
                        )

                        data["distance"] = distance

                if data:
                    self.telemetry.emit(data)

        except Exception as e:

            self.error.emit(str(e))

        finally:

            if self.bus:
                self.bus.shutdown()

    def stop(self):

        self.running = False
        self.wait(1500)


# =========================================================
# LOCAL UDP RECEIVER
# Receives cloud alert forwarded by rain_sense.py
# =========================================================

class UdpAlertWorker(QThread):

    crash_update = Signal(bool)
    error = Signal(str)

    def __init__(self):

        super().__init__()

        self.running = True
        self.sock = None

    def run(self):

        try:

            self.sock = socket.socket(
                socket.AF_INET,
                socket.SOCK_DGRAM
            )

            self.sock.setsockopt(
                socket.SOL_SOCKET,
                socket.SO_REUSEADDR,
                1
            )

            self.sock.bind(
                (UDP_HOST, UDP_PORT)
            )

            self.sock.settimeout(0.5)

            print(
                "[UDP] Listening on {}:{}".format(
                    UDP_HOST,
                    UDP_PORT
                )
            )

            while self.running:

                try:

                    data, address = self.sock.recvfrom(1024)

                    payload = json.loads(
                        data.decode("utf-8")
                    )

                    if "cloud_crash_alert" not in payload:
                        continue

                    value = payload["cloud_crash_alert"]

                    if isinstance(value, str):

                        crash_detected = value.strip().lower() in (
                            "true",
                            "1",
                            "yes"
                        )

                    else:

                        crash_detected = (
                            value is True or value == 1
                        )

                    self.crash_update.emit(
                        crash_detected
                    )

                    print(
                        "[UDP] Crash alert received:",
                        crash_detected
                    )

                except socket.timeout:
                    continue

                except json.JSONDecodeError as e:
                    self.error.emit(str(e))

        except Exception as e:

            self.error.emit(str(e))

        finally:

            if self.sock:
                self.sock.close()
                self.sock = None

    def stop(self):

        self.running = False
        self.wait(1500)


# =========================================================
# DASHBOARD
# =========================================================

class RainSenseDashboard(QWidget):

    def __init__(self):

        super().__init__()

        self.crash_detected = False

        self.throttle = 0
        self.rain = 0
        self.distance = None

        self.can_status = "CONNECTING"

        self.setMinimumSize(1000, 600)

        self.setWindowTitle(
            "RainSense Driver Assistance"
        )

    # -----------------------------------------------------
    # CLOUD ALERT UPDATE
    # -----------------------------------------------------

    def update_crash_alert(self, detected):

        self.crash_detected = detected

        self.update()

    # -----------------------------------------------------
    # UPDATE TELEMETRY
    # -----------------------------------------------------

    def update_data(self, data):

        if "throttle" in data:

            raw = max(
                0,
                min(255, data["throttle"])
            )

            self.throttle = round(
                raw * 100 / 255
            )

        if "rain" in data:
            self.rain = data["rain"]

        if "distance" in data:
            self.distance = data["distance"]

        self.can_status = "CONNECTED"

        self.update()

    def set_error(self, message):

        self.can_status = "CAN ERROR"

        print("CAN error:", message)

        self.update()

    # -----------------------------------------------------
    # DISTANCE STATE
    # -----------------------------------------------------

    def get_distance_state(self):

        if self.distance is None or self.distance <= 0:

            return (
                "WAITING FOR SENSOR",
                COLOR_UNKNOWN
            )

        elif self.distance <= CRITICAL_DISTANCE:

            return (
                "CRITICAL",
                COLOR_CRITICAL
            )

        elif self.distance <= CAUTION_DISTANCE:

            return (
                "WARNING",
                COLOR_WARNING
            )

        else:

            return (
                "CLEAR",
                COLOR_CLEAR
            )

    # -----------------------------------------------------
    # TEXT HELPER
    # -----------------------------------------------------

    def draw_text(
        self,
        p,
        x,
        y,
        value,
        size,
        color="#FFFFFF",
        bold=False
    ):

        p.setPen(QColor(color))

        font = QFont("Arial", size)
        font.setBold(bold)

        p.setFont(font)

        p.drawText(
            int(x),
            int(y),
            str(value)
        )

    # -----------------------------------------------------
    # THROTTLE GAUGE
    # -----------------------------------------------------

    def draw_gauge(self, p, cx, cy, radius):

        # Background arc
        p.setPen(
            QPen(
                QColor("#292D32"),
                18
            )
        )

        p.drawArc(
            int(cx-radius),
            int(cy-radius),
            int(radius*2),
            int(radius*2),
            225 * 16,
            -270 * 16
        )

        # Active throttle arc
        p.setPen(
            QPen(
                QColor("#FF762E"),
                18
            )
        )

        p.drawArc(
            int(cx-radius),
            int(cy-radius),
            int(radius*2),
            int(radius*2),
            225 * 16,
            int(-270 * self.throttle / 100 * 16)
        )

        # Gauge ticks
        for i in range(21):

            angle = math.radians(
                135 + i * 13.5
            )

            x1 = cx + (radius-12) * math.cos(angle)
            y1 = cy + (radius-12) * math.sin(angle)

            x2 = cx + radius * math.cos(angle)
            y2 = cy + radius * math.sin(angle)

            p.setPen(
                QPen(
                    QColor("#B5B8BC"),
                    2
                )
            )

            p.drawLine(
                int(x1),
                int(y1),
                int(x2),
                int(y2)
            )

        # Needle
        angle = math.radians(
            135 + 270 * self.throttle / 100
        )

        nx = cx + (radius-35) * math.cos(angle)
        ny = cy + (radius-35) * math.sin(angle)

        p.setPen(
            QPen(
                QColor("#FF9A45"),
                4
            )
        )

        p.drawLine(
            int(cx),
            int(cy),
            int(nx),
            int(ny)
        )

        p.setBrush(QColor("#FF9A45"))
        p.setPen(Qt.PenStyle.NoPen)

        p.drawEllipse(
            int(cx-8),
            int(cy-8),
            16,
            16
        )

        # Gauge labels
        for value in (0, 20, 40, 60, 80, 100):

            a = math.radians(
                135 + 270 * value / 100
            )

            tx = cx + (radius-55) * math.cos(a)
            ty = cy + (radius-55) * math.sin(a)

            self.draw_text(
                p,
                tx-12,
                ty+7,
                value,
                17,
                "#BFC3C8"
            )

        # Digital throttle value
        self.draw_text(
            p,
            cx-65,
            cy+35,
            f"{self.throttle}%",
            52,
            "#FFFFFF",
            True
        )

        self.draw_text(
            p,
            cx-65,
            cy+65,
            "THROTTLE",
            15,
            "#A7A9AC",
            True
        )

    # -----------------------------------------------------
    # ROAD VISUALIZATION
    # -----------------------------------------------------

    def draw_road(self, p, x, y, w, h):

        p.save()

        p.setPen(Qt.PenStyle.NoPen)

        # Road background
        road = QLinearGradient(
            x, y,
            x, y+h
        )

        road.setColorAt(
            0,
            QColor("#15191F")
        )

        road.setColorAt(
            1,
            QColor("#30343A")
        )

        p.setBrush(road)

        p.drawRoundedRect(
            int(x),
            int(y),
            int(w),
            int(h),
            15,
            15
        )

        # Road boundaries
        p.setPen(
            QPen(
                QColor("#6D747A"),
                3
            )
        )

        p.drawLine(
            int(x+w*0.15),
            int(y),
            int(x+w*0.35),
            int(y+h)
        )

        p.drawLine(
            int(x+w*0.85),
            int(y),
            int(x+w*0.65),
            int(y+h)
        )

        # ULTRASONIC WARNING COLOR
        distance_state, distance_color = (
            self.get_distance_state()
        )

        p.setPen(
            QPen(
                QColor(distance_color),
                5,
                Qt.PenStyle.SolidLine,
                Qt.PenCapStyle.RoundCap
            )
        )

        for i in range(5):

            yy = y + 35 + i * 55

            width = 3 + i

            p.drawLine(
                int(x+w*0.5-width*4),
                int(yy),
                int(x+w*0.5+width*4),
                int(yy)
            )

        # LANE BOUNDARIES
        lane_color = (
            QColor(COLOR_WARNING)
            if self.rain == 1
            else QColor(COLOR_CLEAR)
        )

        p.setPen(
            QPen(
                lane_color,
                5
            )
        )

        p.drawLine(
            int(x+w*0.39),
            int(y+h*0.95),
            int(x+w*0.47),
            int(y+h*0.05)
        )

        p.drawLine(
            int(x+w*0.61),
            int(y+h*0.95),
            int(x+w*0.53),
            int(y+h*0.05)
        )

        # EGO VEHICLE
        car_x = x + w*0.5
        car_y = y + h*0.78

        p.setBrush(
            QColor("#C9D1D9")
        )

        p.setPen(
            QPen(
                QColor("#FFFFFF"),
                2
            )
        )

        p.drawRoundedRect(
            int(car_x-42),
            int(car_y-48),
            84,
            95,
            18,
            18
        )

        p.setBrush(
            QColor("#242A31")
        )

        p.drawRoundedRect(
            int(car_x-30),
            int(car_y-35),
            60,
            35,
            10,
            10
        )

        p.setBrush(
            QColor("#FF3838")
        )

        p.drawRoundedRect(
            int(car_x-34),
            int(car_y+35),
            16,
            7,
            3,
            3
        )

        p.drawRoundedRect(
            int(car_x+18),
            int(car_y+35),
            16,
            7,
            3,
            3
        )

        p.restore()

    # -----------------------------------------------------
    # MAIN PAINT EVENT
    # -----------------------------------------------------

    def paintEvent(self, event):

        p = QPainter(self)

        p.setRenderHint(
            QPainter.RenderHint.Antialiasing
        )

        W = self.width()
        H = self.height()

        # Background
        p.fillRect(
            self.rect(),
            QColor("#090B0F")
        )

        # HEADER
        self.draw_text(
            p,
            35,
            42,
            "RAINSENSE",
            25,
            "#FFFFFF",
            True
        )

        # CLOUD ALERT INDICATOR
        # Only shown when a crash is detected.
        # No placeholder is drawn when false.

        if self.crash_detected:

            alert_rect = QRect(
                350,
                17,
                W - 600,
                35
            )

            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor("#351C20"))

            p.drawRoundedRect(
                alert_rect,
                7,
                7
            )

            p.setPen(QColor(COLOR_CRITICAL))

            font = QFont("Arial", 14)
            font.setBold(True)
            p.setFont(font)

            p.drawText(
                alert_rect,
                Qt.AlignmentFlag.AlignCenter,
                "CLOUD ALERT: CRASH DETECTED"
            )

        self.draw_text(
            p,
            35,
            68,
            "CONNECTED VEHICLE ASSISTANCE",
            11,
            "#858B93"
        )

        status_color = (
            COLOR_CLEAR
            if self.can_status == "CONNECTED"
            else COLOR_CRITICAL
        )

        self.draw_text(
            p,
            W-210,
            42,
            f"CAN: {self.can_status}",
            14,
            status_color,
            True
        )

        # THROTTLE GAUGE
        gauge_cx = W * 0.25
        gauge_cy = H * 0.49

        gauge_r = min(
            W * 0.19,
            H * 0.32
        )

        self.draw_gauge(
            p,
            gauge_cx,
            gauge_cy,
            gauge_r
        )

        # RAIN STATUS
        rain_color = (
            COLOR_WARNING
            if self.rain
            else COLOR_CLEAR
        )

        rain_label = (
            "WET ROAD"
            if self.rain
            else "ROAD DRY"
        )

        self.draw_text(
            p,
            55,
            H-95,
            "RAIN SENSOR",
            13,
            "#9299A1",
            True
        )

        self.draw_text(
            p,
            55,
            H-58,
            rain_label,
            25,
            rain_color,
            True
        )

        # ROAD AWARENESS
        road_x = W * 0.53
        road_y = H * 0.15
        road_w = W * 0.42
        road_h = H * 0.65

        self.draw_text(
            p,
            road_x,
            road_y-15,
            "ROAD AWARENESS",
            15,
            "#AEB5BD",
            True
        )

        self.draw_road(
            p,
            road_x,
            road_y,
            road_w,
            road_h
        )

        # DISTANCE STATUS
        distance_state, distance_color = (
            self.get_distance_state()
        )

        if self.distance is None or self.distance <= 0:
            distance_text = "-- cm"
        else:
            distance_text = f"{self.distance} cm"

        panel_y = H * 0.85

        self.draw_text(
            p,
            road_x,
            panel_y,
            "FRONT DISTANCE",
            13,
            "#9299A1",
            True
        )

        self.draw_text(
            p,
            road_x+180,
            panel_y+4,
            distance_text,
            28,
            distance_color,
            True
        )

        self.draw_text(
            p,
            road_x,
            panel_y+38,
            distance_state,
            16,
            distance_color,
            True
        )

        # FOOTER
        self.draw_text(
            p,
            35,
            H-18,
            "RAINSENSE PROTOTYPE | LIVE TELEMETRY",
            10,
            "#626A73"
        )

        p.end()


# =========================================================
# MAIN WINDOW
# =========================================================

class MainWindow(QMainWindow):

    def __init__(self):

        super().__init__()

        self.dashboard = RainSenseDashboard()

        self.setCentralWidget(
            self.dashboard
        )

        self.setWindowTitle(
            "RainSense Cockpit"
        )

        self.resize(1280, 720)

        # CAN worker
        self.worker = CanWorker()

        self.worker.telemetry.connect(
            self.dashboard.update_data
        )

        self.worker.error.connect(
            self.dashboard.set_error
        )

        self.worker.start()

        # UDP alert receiver
        self.udp_worker = UdpAlertWorker()

        self.udp_worker.crash_update.connect(
            self.dashboard.update_crash_alert
        )

        self.udp_worker.error.connect(
            lambda msg: print("[UDP] Error:", msg)
        )

        self.udp_worker.start()

    def closeEvent(self, event):

        self.worker.stop()
        self.udp_worker.stop()

        event.accept()


# =========================================================
# APPLICATION ENTRY POINT
# =========================================================

if __name__ == "__main__":

    app = QApplication(sys.argv)

    window = MainWindow()

    window.show()

    sys.exit(app.exec())
