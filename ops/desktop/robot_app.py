#!/usr/bin/env python3
"""캔 수거 로봇 데스크톱 앱 — 자연어로 지시하고 진행 상황을 보는 채팅형 앱 (PySide6)

  pip install --user PySide6
  python3 ops/desktop/robot_app.py                       # rosbridge 주소는 설정 메뉴에서 (기본 ws://localhost:9090)
  python3 ops/desktop/robot_app.py ws://<orin-ip>:9090

rosbridge(WebSocket)로만 통신하므로 ROS 가 없는 노트북(Windows 포함)에서도 실행된다.
필요한 쪽(로봇 또는 mock): rosbridge_server, mission_server.py(또는 mock), agent_node.py
"""
import json
import sys
import time

from PySide6.QtCore import QObject, QPointF, QRectF, QSettings, Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QAction, QColor, QFont, QIcon, QPainter, QPen, QPixmap
from PySide6.QtWebSockets import QWebSocket
from PySide6.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout, QInputDialog, QLabel, QLineEdit,
                               QMainWindow, QPushButton, QScrollArea, QSizePolicy, QSystemTrayIcon, QVBoxLayout,
                               QWidget)

STRING = "std_msgs/msg/String"
TRIGGER = "std_srvs/srv/Trigger"
QUICK_COMMANDS = ["캔 하나 주워서 버려줘", "캔 전부 치워줘", "출발점으로 돌아와", "지금 상태 알려줘"]
STATE_TEXT = {"idle": ("대기 중", "#1f8a4c"), "running": ("작업 중", "#1565c0"), "estop": ("비상 정지", "#c62828")}
STEP_KO = {"init": "출발 준비", "go_trash": "캔 있는 곳으로 이동", "look": "카메라로 바닥 보기", "detect": "캔 찾기",
           "approach": "캔으로 다가가기", "pick": "캔 집기", "stow": "팔 접기", "backoff": "뒤로 물러나기",
           "go_bin": "쓰레기통으로 이동", "align": "쓰레기통 정렬", "drop": "캔 버리기", "go_start": "출발점으로 복귀"}
ARM_KO = {"stow": "접힘", "look": "펼침"}


# ============================================================ rosbridge 클라이언트
class RosBridge(QObject):
    """rosbridge v2 프로토콜(JSON over WebSocket) 최소 구현: subscribe / publish / call_service, 자동 재연결."""
    connection_changed = Signal(bool)

    def __init__(self):
        super().__init__()
        self.ws = QWebSocket()
        self.ws.connected.connect(self._on_connected)
        self.ws.disconnected.connect(lambda: self.connection_changed.emit(False))
        self.ws.textMessageReceived.connect(self._on_message)
        self.url = ""
        self.subs = {}          # topic -> (type, [callback])
        self.advertised = set()
        self.calls = {}         # id -> callback
        self.next_id = 0
        self.retry = QTimer(self, interval=3000, timeout=self._reconnect)

    def open(self, url):
        self.url = url
        self.ws.close()
        self.ws.open(QUrl(url))
        self.retry.start()

    @property
    def is_connected(self):
        return self.ws.state().name == "ConnectedState"

    def _reconnect(self):
        if not self.is_connected and self.ws.state().name != "ConnectingState":
            self.ws.open(QUrl(self.url))

    def _send(self, msg):
        if self.is_connected:
            self.ws.sendTextMessage(json.dumps(msg))

    def _on_connected(self):
        self.advertised.clear()
        for topic, (typ, _) in self.subs.items():
            self._send({"op": "subscribe", "topic": topic, "type": typ})
        self.connection_changed.emit(True)

    def _on_message(self, text):
        msg = json.loads(text)
        if msg.get("op") == "publish" and msg["topic"] in self.subs:
            for cb in self.subs[msg["topic"]][1]:
                cb(msg["msg"])
        elif msg.get("op") == "service_response":
            cb = self.calls.pop(msg.get("id"), None)
            if cb:
                vals = msg.get("values") or {}
                cb(bool(msg.get("result")) and vals.get("success", True), vals.get("message", ""))

    def subscribe(self, topic, typ, cb):
        self.subs.setdefault(topic, (typ, []))[1].append(cb)
        self._send({"op": "subscribe", "topic": topic, "type": typ})

    def publish(self, topic, typ, msg):
        if topic not in self.advertised:
            self._send({"op": "advertise", "topic": topic, "type": typ})
            self.advertised.add(topic)
        self._send({"op": "publish", "topic": topic, "msg": msg})

    def call(self, service, cb=None):
        if not self.is_connected:
            if cb:
                cb(False, "로봇과 연결되지 않음")
            return
        self.next_id += 1
        cid = f"call_{self.next_id}"
        if cb:
            self.calls[cid] = cb
        self._send({"op": "call_service", "service": service, "type": TRIGGER, "args": {}, "id": cid})


# ============================================================ 채팅 말풍선
class Bubble(QFrame):
    def __init__(self, text, kind):
        super().__init__()
        self.setObjectName(kind)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 9, 14, 9)
        self.label = QLabel(text)
        self.label.setWordWrap(True)
        self.label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        lay.addWidget(self.label)
        self.setMaximumWidth(560)
        self.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Preferred)


class StepCard(QFrame):
    """에이전트가 실행하는 단계 하나: 진행 중 → 성공/실패."""

    def __init__(self, step, reason):
        super().__init__()
        self.setObjectName("step")
        lay = QHBoxLayout(self)
        lay.setContentsMargins(12, 7, 12, 7)
        self.icon = QLabel("⏳")
        self.icon.setFixedWidth(22)
        text = QVBoxLayout()
        self.title = QLabel(f"<b>{STEP_KO.get(step, step)}</b>  <span style='color:#8a939d'>{step}</span>")
        self.detail = QLabel(reason)
        self.detail.setWordWrap(True)
        self.detail.setObjectName("muted")
        text.addWidget(self.title)
        text.addWidget(self.detail)
        lay.addWidget(self.icon)
        lay.addLayout(text, 1)
        self.setMaximumWidth(560)
        self.done = False

    def finish(self, ok, message):
        self.icon.setText("✅" if ok else "❌")
        self.detail.setText(message)
        self.setObjectName("step_ok" if ok else "step_bad")
        self.style().unpolish(self)
        self.style().polish(self)
        self.done = True


class ApprovalCard(QFrame):
    def __init__(self, rid, step, reason, answer):
        super().__init__()
        self.setObjectName("approval")
        self.rid = rid
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 10, 14, 10)
        msg = QLabel(f"<b>로봇이 움직여도 될까요?</b><br>{STEP_KO.get(step, step)} — {reason}")
        msg.setWordWrap(True)
        row = QHBoxLayout()
        self.yes = QPushButton("승인")
        self.yes.setObjectName("primary")
        self.no = QPushButton("거절")
        self.yes.clicked.connect(lambda: self._answer(answer, True))
        self.no.clicked.connect(lambda: self._answer(answer, False))
        row.addWidget(self.yes)
        row.addWidget(self.no)
        row.addStretch()
        lay.addWidget(msg)
        lay.addLayout(row)
        self.setMaximumWidth(560)

    def _answer(self, answer, ok):
        answer(self.rid, ok)
        self.close_card("승인함" if ok else "거절함")

    def close_card(self, text="응답 시간 지남"):
        if self.yes.isEnabled():
            self.yes.setEnabled(False)
            self.no.setEnabled(False)
            self.yes.setText(text) if text == "승인함" else self.no.setText(text)


class ChatView(QScrollArea):
    def __init__(self):
        super().__init__()
        self.setWidgetResizable(True)
        self.setObjectName("chat")
        inner = QWidget()
        inner.setObjectName("chatInner")
        self.col = QVBoxLayout(inner)
        self.col.setContentsMargins(18, 18, 18, 18)
        self.col.setSpacing(8)
        self.col.addStretch()
        self.setWidget(inner)
        self.verticalScrollBar().rangeChanged.connect(lambda lo, hi: self.verticalScrollBar().setValue(hi))

    def add(self, widget, right=False):
        row = QHBoxLayout()
        if right:
            row.addStretch()
        row.addWidget(widget)
        if not right:
            row.addStretch()
        self.col.addLayout(row)
        return widget


# ============================================================ 미니맵
class MiniMap(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(190)
        self.waypoints, self.pose = {}, None

    def update_state(self, waypoints, pose):
        self.waypoints, self.pose = waypoints or {}, pose
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f6f8fa"))
        pts = list(self.waypoints.values())
        if self.pose and self.pose.get("x") is not None:
            pts.append((self.pose["x"], self.pose["y"]))
        if not pts:
            p.setPen(QColor("#8a939d"))
            p.drawText(self.rect(), Qt.AlignCenter, "지도 정보 없음")
            return
        xs, ys = [q[0] for q in pts], [q[1] for q in pts]
        span = max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
        m = 34
        scale = min(self.width() - 2 * m, self.height() - 2 * m) / span
        cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2

        def to_px(x, y):   # 지도 좌표(y 위쪽) → 화면
            return QPointF(self.width() / 2 + (x - cx) * scale, self.height() / 2 - (y - cy) * scale)

        colors = {"START": "#6d7781", "TRASH": "#b26a00", "BIN": "#1f8a4c"}
        names = {"START": "출발점", "TRASH": "캔", "BIN": "쓰레기통"}
        at = (self.pose or {}).get("at")
        for name, (x, y) in self.waypoints.items():
            c = QColor(colors.get(name, "#6d7781"))
            pt = to_px(x, y)
            p.setPen(QPen(c, 3 if name == at else 1.5))
            p.setBrush(QColor(c.red(), c.green(), c.blue(), 60))
            p.drawRoundedRect(QRectF(pt.x() - 13, pt.y() - 13, 26, 26), 6, 6)
            p.setPen(QColor("#3b434b"))
            p.drawText(QRectF(pt.x() - 40, pt.y() + 15, 80, 18), Qt.AlignCenter, names.get(name, name))
        if self.pose and self.pose.get("x") is not None:
            pt = to_px(self.pose["x"], self.pose["y"])
            p.setPen(QPen(QColor("#ffffff"), 2))
            p.setBrush(QColor("#1565c0"))
            p.drawEllipse(pt, 8, 8)


# ============================================================ 메인 창
class RobotApp(QMainWindow):
    def __init__(self, url=None):
        super().__init__()
        self.settings = QSettings("can-robot", "robot-app")
        self.url = url or self.settings.value("url", "ws://localhost:9090")
        self.ros = RosBridge()
        self.ros.connection_changed.connect(self.on_connection)
        self.status = {}
        self.step_card = None
        self.approvals = {}
        self.agent_busy = False
        self.agent_seen = 0.0

        self.setWindowTitle("캔 수거 로봇")
        self.resize(1080, 720)
        self.icon = make_icon()
        self.setWindowIcon(self.icon)
        self.build_ui()
        self.build_menu()
        self.tray = QSystemTrayIcon(self.icon, self)
        self.tray.show()

        self.ros.subscribe("/mission/status", STRING, lambda m: self.on_status(json.loads(m["data"])))
        self.ros.subscribe("/agent/event", STRING, lambda m: self.on_agent_event(json.loads(m["data"])))
        self.ros.open(self.url)
        self.chat.add(Bubble("안녕하세요! 로봇에게 시킬 일을 말로 적어 주세요.\n예: \"캔 하나 주워서 쓰레기통에 버리고 돌아와\"",
                             "agent"))

    # ------------------------------------------------------------ 화면 구성
    def build_ui(self):
        root = QWidget()
        lay = QHBoxLayout(root)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)

        left = QVBoxLayout()
        left.setSpacing(0)
        self.chat = ChatView()
        left.addWidget(self.chat, 1)
        bottom = QFrame()
        bottom.setObjectName("composer")
        b = QVBoxLayout(bottom)
        b.setContentsMargins(16, 10, 16, 14)
        chips = QHBoxLayout()
        for text in QUICK_COMMANDS:
            chip = QPushButton(text)
            chip.setObjectName("chip")
            chip.clicked.connect(lambda _=False, t=text: self.send(t))
            chips.addWidget(chip)
        chips.addStretch()
        b.addLayout(chips)
        row = QHBoxLayout()
        self.input = QLineEdit()
        self.input.setPlaceholderText("로봇에게 시킬 일을 입력하세요")
        self.input.returnPressed.connect(lambda: self.send(self.input.text()))
        self.send_btn = QPushButton("보내기")
        self.send_btn.setObjectName("primary")
        self.send_btn.clicked.connect(lambda: self.send(self.input.text()))
        row.addWidget(self.input, 1)
        row.addWidget(self.send_btn)
        b.addLayout(row)
        self.busy_label = QLabel("")
        self.busy_label.setObjectName("muted")
        b.addWidget(self.busy_label)
        left.addWidget(bottom)
        lay.addLayout(left, 1)

        side = QFrame()
        side.setObjectName("side")
        side.setFixedWidth(320)
        s = QVBoxLayout(side)
        s.setContentsMargins(18, 18, 18, 18)
        s.setSpacing(12)
        head = QHBoxLayout()
        self.conn = QLabel("● 연결 중")
        self.mode = QLabel("")
        self.mode.setObjectName("muted")
        head.addWidget(self.conn)
        head.addStretch()
        head.addWidget(self.mode)
        s.addLayout(head)
        self.state = QLabel("-")
        self.state.setObjectName("state")
        s.addWidget(self.state)
        self.step = QLabel("")
        self.step.setWordWrap(True)
        s.addWidget(self.step)
        grid = QGridLayout()
        self.fields = {}
        for i, (key, title) in enumerate([("at", "위치"), ("arm", "팔"), ("holding", "캔")]):
            t = QLabel(title)
            t.setObjectName("muted")
            v = QLabel("-")
            grid.addWidget(t, i, 0)
            grid.addWidget(v, i, 1)
            self.fields[key] = v
        s.addLayout(grid)
        self.map = MiniMap()
        s.addWidget(self.map)
        s.addStretch()
        self.estop = QPushButton("비상 정지")
        self.estop.setObjectName("estop")
        self.estop.setMinimumHeight(56)
        self.estop.clicked.connect(self.on_estop)
        s.addWidget(self.estop)
        self.resume = QPushButton("정지 해제")
        self.resume.clicked.connect(lambda: self.ros.call("/mission/resume", self.service_result))
        s.addWidget(self.resume)
        lay.addWidget(side)
        self.setCentralWidget(root)
        self.setStyleSheet(STYLE)

    def build_menu(self):
        menu = self.menuBar().addMenu("메뉴")
        for text, fn in [("새 대화", self.new_conversation), ("로봇 주소 설정…", self.ask_url),
                         ("전체 시나리오 바로 실행 (에이전트 없이)", self.run_all)]:
            act = QAction(text, self)
            act.triggered.connect(fn)
            menu.addAction(act)

    # ------------------------------------------------------------ 동작
    def send(self, text):
        text = text.strip()
        if not text:
            return
        if not self.ros.is_connected:
            self.chat.add(Bubble("로봇과 연결되어 있지 않아요. 메뉴 → 로봇 주소 설정을 확인해 주세요.", "error"))
            return
        if self.agent_busy:
            self.chat.add(Bubble("지금 하던 일을 마친 뒤에 보내 주세요. 급하면 비상 정지를 누르세요.", "error"))
            return
        self.input.clear()
        self.ros.publish("/agent/command", STRING, {"data": text})
        self.set_busy(True)
        QTimer.singleShot(5000, self.check_agent_alive)

    def check_agent_alive(self):
        if self.agent_busy and time.monotonic() - self.agent_seen > 5:
            self.chat.add(Bubble("에이전트가 응답하지 않아요. agent_node.py 가 실행 중인지 확인해 주세요.", "error"))
            self.set_busy(False)

    def set_busy(self, busy):
        self.agent_busy = busy
        self.send_btn.setEnabled(not busy)
        self.busy_label.setText("로봇이 작업 중이에요…" if busy else "")

    def on_estop(self):
        self.ros.publish("/cmd_vel", "geometry_msgs/msg/Twist",
                         {"linear": {"x": 0, "y": 0, "z": 0}, "angular": {"x": 0, "y": 0, "z": 0}})
        self.ros.publish("/agent/cancel", STRING, {"data": "estop"})
        self.ros.call("/mission/stop", self.service_result)
        for card in self.approvals.values():
            card.close_card("비상 정지")

    def service_result(self, ok, message):
        if not ok:
            self.chat.add(Bubble(message, "error"))

    def answer_approval(self, rid, ok):
        self.ros.publish("/agent/approval", STRING, {"data": json.dumps({"id": rid, "approve": ok})})

    def new_conversation(self):
        self.ros.publish("/agent/command", STRING, {"data": "reset"})

    def ask_url(self):
        url, ok = QInputDialog.getText(self, "로봇 주소", "rosbridge 주소 (예: ws://192.168.0.10:9090)", text=self.url)
        if ok and url.strip():
            self.url = url.strip()
            self.settings.setValue("url", self.url)
            self.ros.open(self.url)

    def run_all(self):
        self.chat.add(Bubble("전체 시나리오를 바로 실행합니다.", "user"), right=True)
        self.ros.call("/mission/run_all", lambda ok, m: self.chat.add(Bubble(("✅ " if ok else "❌ ") + m,
                                                                              "agent" if ok else "error")))

    def notify(self, title, text):
        if not self.isActiveWindow():
            self.tray.showMessage(title, text, self.icon, 5000)

    # ------------------------------------------------------------ ROS 수신
    def on_connection(self, ok):
        self.conn.setText("● 연결됨" if ok else "● 연결 끊김")
        self.conn.setStyleSheet(f"color: {'#1f8a4c' if ok else '#c62828'}; font-weight: 600;")

    def on_status(self, s):
        self.status = s
        text, color = STATE_TEXT.get(s["state"], (s["state"], "#3b434b"))
        self.state.setText(text)
        self.state.setStyleSheet(f"color: {color};")
        self.mode.setText("시뮬레이션(mock)" if s.get("mode") == "mock" else "실제 로봇")
        self.step.setText(f"{STEP_KO.get(s['step'], s['step'])} · {s.get('step_elapsed') or 0:.0f}초"
                          if s.get("step") else "")
        pose = s.get("pose") or {}
        names = {"START": "출발점", "TRASH": "캔 있는 곳", "BIN": "쓰레기통 앞"}
        self.fields["at"].setText(names.get(pose.get("at"), pose.get("at") or
                                            (f"x {pose['x']}, y {pose['y']}" if "x" in pose else "-")))
        self.fields["arm"].setText(ARM_KO.get(pose.get("arm"), pose.get("arm") or "-"))
        self.fields["holding"].setText({True: "들고 있음", False: "없음"}.get(pose.get("holding"), "-"))
        self.map.update_state(s.get("waypoints"), pose)
        self.resume.setVisible(s["state"] == "estop")

    def on_agent_event(self, e):
        self.agent_seen = time.monotonic()
        t = e.get("type")
        if t == "user":
            self.chat.add(Bubble(e["text"], "user"), right=True)
            self.set_busy(True)
        elif t == "text":
            self.chat.add(Bubble(e["text"], "agent"))
        elif t == "tool":
            self.step_card = self.chat.add(StepCard(e["name"], e.get("reason", "")))
        elif t == "result":
            if self.step_card and not self.step_card.done:
                self.step_card.finish(e["ok"], e["message"])
        elif t == "approval_request":
            card = ApprovalCard(e["id"], e["name"], e.get("reason", ""), self.answer_approval)
            self.approvals[e["id"]] = card
            self.chat.add(card)
            self.notify("승인 필요", f"{STEP_KO.get(e['name'], e['name'])} — {e.get('reason', '')}")
        elif t == "approval_closed":
            card = self.approvals.pop(e.get("id"), None)
            if card:
                card.close_card()
        elif t == "done":
            self.set_busy(False)
            self.notify("작업 끝", e.get("text", ""))
        elif t == "error":
            self.chat.add(Bubble(e["text"], "error"))
            self.set_busy(False)
            self.notify("문제 발생", e["text"])


def make_icon():
    pm = QPixmap(64, 64)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing)
    p.setBrush(QColor("#1565c0"))
    p.setPen(Qt.NoPen)
    p.drawRoundedRect(4, 4, 56, 56, 14, 14)
    p.setBrush(QColor("#ffffff"))
    p.drawRoundedRect(22, 16, 20, 32, 5, 5)     # 캔
    p.setBrush(QColor("#1565c0"))
    p.drawRect(22, 24, 20, 4)
    p.end()
    return QIcon(pm)


STYLE = """
QMainWindow, #chatInner { background: #ffffff; }
QWidget { font-size: 14px; color: #1d2228; }
#side { background: #f6f8fa; border-left: 1px solid #e3e7eb; }
#composer { background: #ffffff; border-top: 1px solid #e3e7eb; }
#chat { border: none; background: #ffffff; }
#user { background: #1565c0; border-radius: 14px; }
#user QLabel { color: #ffffff; }
#agent { background: #f0f2f5; border-radius: 14px; }
#error { background: #fdecec; border-radius: 14px; }
#error QLabel { color: #b71c1c; }
#step { background: #ffffff; border: 1px solid #d6dbe0; border-radius: 10px; }
#step_ok { background: #f2faf5; border: 1px solid #bfe3cc; border-radius: 10px; }
#step_bad { background: #fdf3f3; border: 1px solid #f2c4c4; border-radius: 10px; }
#approval { background: #fff7e8; border: 1px solid #f0c36d; border-radius: 12px; }
#muted { color: #6d7781; }
#state { font-size: 24px; font-weight: 700; }
QLineEdit { padding: 10px 12px; border: 1px solid #d6dbe0; border-radius: 10px; font-size: 15px; }
QPushButton { padding: 8px 14px; border: 1px solid #d6dbe0; border-radius: 8px; background: #ffffff; }
QPushButton:hover { background: #f0f2f5; }
QPushButton:disabled { color: #9aa3ab; background: #f4f5f7; }
#primary { background: #1565c0; border-color: #1565c0; color: #ffffff; font-weight: 600; }
#primary:hover { background: #0f56a8; }
#chip { border-radius: 14px; padding: 5px 12px; color: #1565c0; border-color: #c5d7ee; }
#estop { background: #c62828; border: none; color: #ffffff; font-size: 18px; font-weight: 700; border-radius: 12px; }
#estop:hover { background: #a91f1f; }
"""


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("캔 수거 로봇")
    app.setFont(QFont("Noto Sans CJK KR", 10))
    url = next((a for a in sys.argv[1:] if a.startswith("ws")), None)
    win = RobotApp(url)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
