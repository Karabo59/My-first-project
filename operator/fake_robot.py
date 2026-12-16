"""
A stand-in for the robot, so you can test control_robot.py WITHOUT hardware.

Terminal 1:   python fake_robot.py
Terminal 2:   python control_robot.py --ip 127.0.0.1 --mode smith-adaptive --rtt-ms 200

It speaks exactly the same UDP packets as the ESP32 firmware and simulates the
motor with sim_core.MotorPlant, including the 250 ms fail-safe.
"""
import socket
import struct
import time
import sim_core as sc

CMD = struct.Struct("<Ifd")
FB = struct.Struct("<IdfffB")

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 4210))
sock.setblocking(False)
plant = sc.MotorPlant()                     # gain 175, tau 0.07 (measured)
print("Fake robot listening on UDP port 4210 (Ctrl+C to quit)")

peer, seq, tpc, u = None, 0, 0.0, 0.0
last_cmd, last_cmd_us, last_fb, last_step = None, 0.0, 0.0, time.perf_counter()
while True:
    now = time.perf_counter()
    try:
        while True:
            data, addr = sock.recvfrom(64)
            if len(data) == 16:
                s, uu, tt = CMD.unpack(data)
                if last_cmd is None or now - last_cmd > 1.0 or (s - seq) & 0xFFFFFFFF < 0x80000000 and s != seq:
                    seq, u, tpc, last_cmd, last_cmd_us, peer = s, uu, tt, now, now, addr
    except (BlockingIOError, ConnectionResetError, OSError):
        pass     # nothing waiting, or the PC program has just closed (Windows reports this)
    dt = now - last_step
    if dt >= 0.002:
        failsafe = last_cmd is None or now - last_cmd > 0.25
        w = plant.step(0.0 if failsafe else u, dt)
        last_step = now
        if peer and now - last_fb >= 0.02:
            last_fb = now
            try:
                sock.sendto(FB.pack(seq, tpc, now - last_cmd_us, w * 0.97, w * 1.03, 1 if failsafe else 0), peer)
            except OSError:
                pass
    else:
        time.sleep(0.0005)
