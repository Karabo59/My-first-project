import socket, time

ESP_IP = "172.20.10.2"   # the IP from the Serial Monitor
PORT = 4210

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.settimeout(1.0)

for i in range(20):
    t0 = time.perf_counter()
    sock.sendto(f"ping-{i}".encode(), (ESP_IP, PORT))
    try:
        data, _ = sock.recvfrom(255)
        rtt = (time.perf_counter() - t0) * 1000
        print(f"{data.decode()}  round trip {rtt:.1f} ms")
    except socket.timeout:
        print(f"ping-{i} timed out")
    time.sleep(0.1)