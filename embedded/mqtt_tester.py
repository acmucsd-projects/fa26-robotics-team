import queue
import tkinter as tk
from tkinter import ttk

import paho.mqtt.client as mqtt

BROKER = "broker.emqx.io"
TOPIC = "gimbal/commands"
YAW_LIMIT = 90
PITCH_LIMIT = 45

BG = "#1e1f22"
CARD = "#2b2d31"
HOVER = "#3a3d44"
TEXT = "#e6e6e6"
MUTED = "#8a8f98"
ACCENT = "#4f8cff"
GREEN = "#3fb950"
ORANGE = "#d29922"
RED = "#f85149"
BLUE = "#58a6ff"
HINT = "type yaw,pitch and press Enter"

inbox = queue.Queue()
waiting = []
yaw_now = 0.0
pitch_now = 0.0
count = 0


def on_connect(client, userdata, flags, reason_code, properties):
    client.subscribe(TOPIC)
    inbox.put(("status", "connected"))


def on_disconnect(client, userdata, flags, reason_code, properties):
    inbox.put(("status", "offline"))


def on_message(client, userdata, msg):
    inbox.put(("got", msg.payload.decode(errors="replace")))


client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.on_connect = on_connect
client.on_disconnect = on_disconnect
client.on_message = on_message
client.connect_async(BROKER, 1883)
client.loop_start()


def parse(text):
    parts = text.split(",")
    if len(parts) != 2:
        return None
    try:
        return float(parts[0]), float(parts[1])
    except ValueError:
        return None


def add_row(text, status):
    global count
    count += 1
    row = table.insert("", "end", values=(count, text, "", "", status), tags=(status,))
    table.see(row)
    return row


def update_counts():
    done = len(table.get_children()) - len(waiting)
    counts.config(text=str(len(waiting)) + " waiting   ·   " + str(done) + " delivered")


def send(text):
    row = add_row(text, "waiting")
    waiting.append((row, text))
    client.publish(TOPIC, text)


def send_typed(event=None):
    text = entry.get().strip()
    if parse(text) is None:
        hint.config(text="needs yaw,pitch like 90,30", foreground=RED)
        return
    hint.config(text=HINT, foreground=MUTED)
    send(text)
    entry.delete(0, "end")


def flood():
    for i in range(200):
        send("%.1f,%.1f" % (-60 + 120 * i / 199, -20 + 40 * i / 199))


def clear():
    table.delete(*table.get_children())
    waiting.clear()


def received(text):
    global yaw_now, pitch_now
    row = None
    for item in waiting:
        if item[1] == text:
            row = item[0]
            waiting.remove(item)
            break
    if row is None:
        row = add_row(text, "other")
    target = parse(text)
    if target is None:
        table.set(row, "status", "bad")
        table.item(row, tags=("bad",))
        return
    yaw_to = max(-YAW_LIMIT, min(YAW_LIMIT, target[0]))
    pitch_to = max(-PITCH_LIMIT, min(PITCH_LIMIT, target[1]))
    table.set(
        row,
        "path",
        "%.1f, %.1f  →  %.1f, %.1f" % (yaw_now, pitch_now, yaw_to, pitch_to),
    )
    table.set(row, "move", "%+.1f, %+.1f" % (yaw_to - yaw_now, pitch_to - pitch_now))
    if table.set(row, "status") == "waiting":
        table.set(row, "status", "delivered")
        table.item(row, tags=("delivered",))
    yaw_now = yaw_to
    pitch_now = pitch_to
    yaw_value.config(text="%.1f°" % yaw_now)
    pitch_value.config(text="%.1f°" % pitch_now)


def check_inbox():
    while not inbox.empty():
        kind, text = inbox.get()
        if kind == "status":
            color = GREEN if text == "connected" else RED
            status.config(text="●  " + text, foreground=color)
        else:
            received(text)
    update_counts()
    root.after(50, check_inbox)


root = tk.Tk()
root.title("gimbal mqtt")
root.geometry("760x600")
root.minsize(640, 420)
root.configure(bg=BG)

style = ttk.Style()
style.theme_use("clam")
style.configure("TFrame", background=BG)
style.configure("Card.TFrame", background=CARD)
style.configure("TLabel", background=BG, foreground=TEXT, font=("Segoe UI", 10))
style.configure("Muted.TLabel", foreground=MUTED)
style.configure("Title.TLabel", font=("Segoe UI", 16, "bold"))
style.configure(
    "Caption.TLabel", background=CARD, foreground=MUTED, font=("Segoe UI", 9, "bold")
)
style.configure("Big.TLabel", background=CARD, font=("Consolas", 26, "bold"))
style.configure(
    "TButton",
    background=CARD,
    foreground=TEXT,
    borderwidth=0,
    focuscolor=CARD,
    padding=(16, 8),
    font=("Segoe UI", 10),
)
style.map("TButton", background=[("active", HOVER)])
style.configure(
    "Accent.TButton",
    background=ACCENT,
    foreground="white",
    focuscolor=ACCENT,
    font=("Segoe UI", 10, "bold"),
)
style.map("Accent.TButton", background=[("active", "#3b76e0")])
style.configure(
    "TEntry",
    fieldbackground=CARD,
    foreground=TEXT,
    insertcolor=TEXT,
    bordercolor=CARD,
    lightcolor=CARD,
    darkcolor=CARD,
    padding=8,
)
style.map("TEntry", bordercolor=[("focus", ACCENT)], lightcolor=[("focus", ACCENT)])
style.configure(
    "Treeview",
    background=CARD,
    fieldbackground=CARD,
    foreground=TEXT,
    rowheight=28,
    borderwidth=0,
    font=("Consolas", 10),
)
style.map("Treeview", background=[("selected", HOVER)], foreground=[("selected", TEXT)])
style.configure(
    "Treeview.Heading",
    background=BG,
    foreground=MUTED,
    borderwidth=0,
    relief="flat",
    font=("Segoe UI", 9, "bold"),
)
style.map("Treeview.Heading", background=[("active", BG)])
style.configure(
    "Vertical.TScrollbar",
    background=CARD,
    troughcolor=BG,
    bordercolor=BG,
    arrowcolor=MUTED,
    lightcolor=CARD,
    darkcolor=CARD,
)

page = ttk.Frame(root, padding=20)
page.pack(fill="both", exyawd=True)

header = ttk.Frame(page)
header.pack(fill="x")
ttk.Label(header, text="Gimbal MQTT", style="Title.TLabel").pack(side="left")
status = ttk.Label(header, text="●  connecting", foreground=ORANGE)
status.pack(side="right")
ttk.Label(page, text=BROKER + "  /  " + TOPIC, style="Muted.TLabel").pack(anchor="w")

card = ttk.Frame(page, style="Card.TFrame", padding=(20, 14))
card.pack(fill="x", pady=16)
ttk.Label(card, text="YAW", style="Caption.TLabel").grid(row=0, column=0, sticky="w")
ttk.Label(card, text="PITCH", style="Caption.TLabel").grid(
    row=0, column=1, sticky="w", padx=(60, 0)
)
yaw_value = ttk.Label(card, text="0.0°", style="Big.TLabel")
yaw_value.grid(row=1, column=0, sticky="w")
pitch_value = ttk.Label(card, text="0.0°", style="Big.TLabel")
pitch_value.grid(row=1, column=1, sticky="w", padx=(60, 0))

sender = ttk.Frame(page)
sender.pack(fill="x")
entry = ttk.Entry(sender, width=18, font=("Consolas", 13))
entry.pack(side="left")
entry.bind("<Return>", send_typed)
entry.focus()
ttk.Button(sender, text="Send", style="Accent.TButton", command=send_typed).pack(
    side="left", padx=(8, 0)
)
ttk.Button(sender, text="Clear", command=clear).pack(side="right")
ttk.Button(sender, text="Flood ×200", command=flood).pack(side="right", padx=8)
hint = ttk.Label(page, text=HINT, style="Muted.TLabel")
hint.pack(anchor="w", pady=(6, 14))

counts = ttk.Label(page, text="", style="Muted.TLabel")
counts.pack(side="bottom", anchor="w", pady=(10, 0))

columns = ("n", "target", "path", "move", "status")
headings = ("#", "TARGET", "FROM  →  TO", "MOVE", "STATUS")
widths = (50, 110, 230, 130, 100)
table = ttk.Treeview(page, columns=columns, show="headings")
for i in range(len(columns)):
    table.heading(columns[i], text=headings[i])
    table.column(columns[i], width=widths[i], anchor="center")
table.tag_configure("waiting", foreground=ORANGE)
table.tag_configure("delivered", foreground=GREEN)
table.tag_configure("other", foreground=BLUE)
table.tag_configure("bad", foreground=RED)
scroll = ttk.Scrollbar(page, command=table.yview)
table.config(yscrollcommand=scroll.set)
scroll.pack(side="right", fill="y")
table.pack(fill="both", exyawd=True)

check_inbox()
root.mainloop()
