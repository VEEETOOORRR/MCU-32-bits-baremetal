"""Envia uma LUT de 256 bytes (DAC 8 bits) via UART+DMA."""
import os, select, sys, termios, time

PATTERNS = {
    "step":    bytes(0 if i < 128 else 255 for i in range(256)),
    "max":     bytes([255] * 256),
    "min":     bytes([0] * 256),
    "invert":  bytes(range(256)),
    "default": bytes(range(255, -1, -1)),
}

if len(sys.argv) < 2 or (len(sys.argv) > 2 and sys.argv[2] not in PATTERNS):
    sys.exit(f"Uso: python3 {sys.argv[0]} <porta> [{'|'.join(PATTERNS)}]")

port, pattern = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "step"
payload = PATTERNS[pattern]

fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
try:
    cfg = termios.tcgetattr(fd)
    cfg[0] = cfg[1] = cfg[3] = 0
    cfg[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    cfg[4] = cfg[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, cfg)
    termios.tcflush(fd, termios.TCIOFLUSH)

    sent = 0
    while sent < len(payload):
        select.select([], [fd], [], 2.0)
        sent += os.write(fd, payload[sent:])
    termios.tcdrain(fd)

    resp, deadline = bytearray(), time.monotonic() + 3.0
    while time.monotonic() < deadline and b"\n" not in resp:
        if not select.select([fd], [], [], max(0.0, deadline - time.monotonic()))[0]:
            break
        resp += os.read(fd, 256)

    print(f"[{pattern}] {resp.decode(errors='replace').strip() or 'Timeout sem resposta.'}")
finally:
    os.close(fd)
