import queue
import time
import tkinter as tk
from tkinter import scrolledtext

import paho.mqtt.client as mqtt

BROKER = "broker.emqx.io"
TOPIC = "gimbal/commands"

inbox = queue.Queue()


def note(text):
    inbox.put(time.strftime("%H:%M:%S  ") + text)


def on_connect(client, userdata, flags, reason_code, properties):
    note("connected to " + BROKER + ", listening on " + TOPIC)
    client.subscribe(TOPIC)


def on_disconnect(client, userdata, flags, reason_code, properties):
    note("disconnected: " + str(reason_code))


def on_message(client, userdata, msg):
    note("received  " + msg.payload.decode(errors="replace"))


client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.on_connect = on_connect
client.on_disconnect = on_disconnect
client.on_message = on_message
client.connect_async(BROKER, 1883)
client.loop_start()


def send(text):
    client.publish(TOPIC, text)
    note("sent      " + text)


def send_sliders():
    send(str(pan.get()) + "," + str(tilt.get()))


def center():
    pan.set(0)
    tilt.set(0)
    send("0,0")


def flood():
    for i in range(200):
        send("%.1f,%.1f" % (-60 + 120 * i / 199, -20 + 40 * i / 199))


def send_typed(event=None):
    send(entry.get())
    entry.delete(0, "end")


def check_inbox():
    while not inbox.empty():
        log.insert("end", inbox.get() + "\n")
        log.see("end")
    root.after(100, check_inbox)


root = tk.Tk()
root.title("gimbal mqtt")

pan = tk.Scale(root, from_=-90, to=90, orient="horizontal", label="pan", length=400)
pan.pack()
tilt = tk.Scale(root, from_=-45, to=45, orient="horizontal", label="tilt", length=400)
tilt.pack()

buttons = tk.Frame(root)
buttons.pack()
tk.Button(buttons, text="send pan,tilt", command=send_sliders).pack(side="left")
tk.Button(buttons, text="center (0,0)", command=center).pack(side="left")
tk.Button(buttons, text="flood (200)", command=flood).pack(side="left")

typed = tk.Frame(root)
typed.pack()
entry = tk.Entry(typed, width=30)
entry.pack(side="left")
entry.bind("<Return>", send_typed)
tk.Button(typed, text="send text", command=send_typed).pack(side="left")

log = scrolledtext.ScrolledText(root, width=60, height=20)
log.pack(fill="both", expand=True)

check_inbox()
root.mainloop()
