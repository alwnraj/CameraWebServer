import argparse
import os
import socket
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    print("Please install pyserial: pip install pyserial")
    sys.exit(1)

def read_exact(ser: 'serial.Serial', n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("Serial timeout while reading data")
        buf += chunk
    return bytes(buf)

def compute_crc32(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF

def find_header(ser: 'serial.Serial', magic: bytes = b'IMG0', timeout_s: float = 5.0):
    deadline = time.time() + timeout_s
    window = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            return True
    return False

def request_frame(ser: 'serial.Serial', output: str) -> str:
    ser.reset_input_buffer()
    ser.write(b"PING\n")
    ser.flush()
    pong = ser.readline().strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    ser.write(b"SNAP\n")
    ser.flush()

    if not find_header(ser, b"IMG0", timeout_s=5.0):
        raise TimeoutError("Did not find IMG0 header")

    hdr = read_exact(ser, 8)  # len (4) + crc32 (4)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")

    data = read_exact(ser, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")

    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def tcp_request_frame(sock: socket.socket, output: str) -> str:
    def send_line(s: socket.socket, line: str):
        s.sendall((line + "\n").encode('ascii'))

    def recv_line(s: socket.socket, timeout: float = 5.0) -> bytes:
        s.settimeout(timeout)
        data = bytearray()
        while True:
            ch = s.recv(1)
            if not ch:
                break
            data += ch
            if ch == b"\n":
                break
        return bytes(data)

    def read_exact_sock(s: socket.socket, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = s.recv(n - len(buf))
            if not chunk:
                raise TimeoutError("Socket closed while reading data")
            buf += chunk
        return bytes(buf)

    # handshake optional: read banner if present
    sock.settimeout(0.2)
    try:
        _ = sock.recv(64)
    except Exception:
        pass

    send_line(sock, "PING")
    pong = recv_line(sock, timeout=2.0).strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    send_line(sock, "SNAP")
    # find IMG0
    magic = b"IMG0"
    window = bytearray()
    sock.settimeout(5.0)
    while True:
        b = sock.recv(1)
        if not b:
            raise TimeoutError("Socket closed while waiting for IMG0")
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            break

    hdr = read_exact_sock(sock, 8)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")
    data = read_exact_sock(sock, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")
    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def main():
    p = argparse.ArgumentParser(description="ESP32 Image Receiver (Serial/TCP)")
    p.add_argument('--port', required=False, default=None, help='Serial port, e.g. COM7 or /dev/ttyACM0')
    p.add_argument('--baud', type=int, default=2000000, help='Baud rate (default: 2000000)')
    p.add_argument('--out', default='frame.jpg', help='Output file or directory')
    p.add_argument('--dir', default=None, help='Directory to save frames continuously')
    p.add_argument('--interval', type=float, default=None, help='Seconds between captures (default 1.0 when --dir is set)')
    p.add_argument('--count', type=int, default=0, help='Number of frames to capture (0 = infinite when --dir)')
    p.add_argument('--preview', action='store_true', help='Show live preview using OpenCV')
    p.add_argument('--tcp', default=None, help='Use TCP instead of serial, format: ip:port')
    p.add_argument('--connect-timeout', type=float, default=20.0, help='Seconds to keep retrying TCP connect')
    p.add_argument('--retry-interval', type=float, default=1.0, help='Seconds between TCP connect retries')
    args = p.parse_args()

    # Require at least one transport
    if not args.tcp and not args.port:
        p.error("one of --tcp or --port is required")

    # TCP mode
    if args.tcp:
        host, port = args.tcp.split(':')
        deadline = time.time() + max(1.0, getattr(args, 'connect_timeout', 20.0))
        last_err = None
        sock = None
        while time.time() < deadline:
            try:
                sock = socket.create_connection((host, int(port)), timeout=3)
                break
            except Exception as e:
                last_err = e
                time.sleep(max(0.1, args.retry_interval))
        if not sock:
            raise RuntimeError(f"Failed to connect to {host}:{port}: {last_err}")
        if args.dir:
            save_dir = args.dir
            os.makedirs(save_dir, exist_ok=True)
            interval = 1.0 if args.interval is None else max(0.0, args.interval)
            remaining = args.count

            if args.preview:
                try:
                    import cv2
                    import numpy as np
                    have_cv = True
                except Exception:
                    have_cv = False
                    print("OpenCV not available; continuing without preview.")
            else:
                have_cv = False

            while True:
                try:
                    jpg_path = tcp_request_frame(sock, save_dir)
                    print(f"Saved: {jpg_path}")
                    if have_cv:
                        try:
                            import cv2
                            import numpy as np
                            data = open(jpg_path, 'rb').read()
                            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                            if img is not None:
                                cv2.imshow('ESP32 TCP Preview', img)
                                if cv2.waitKey(1) & 0xFF == 27:
                                    break
                        except Exception:
                            pass
                    if remaining > 0:
                        remaining -= 1
                        if remaining == 0:
                            break
                    if interval > 0:
                        time.sleep(interval)
                except KeyboardInterrupt:
                    break
                except Exception as e:
                    print(f"Error: {e}")
                    time.sleep(0.2)
            return

        # one-shot TCP
        if not args.preview:
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return

        # preview TCP
        try:
            import cv2
            import numpy as np
        except Exception:
            print("OpenCV not available. Install with: pip install opencv-python")
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return
        while True:
            try:
                jpg_path = tcp_request_frame(sock, args.out)
                data = open(jpg_path, 'rb').read()
                img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    print("Failed to decode JPEG")
                    continue
                cv2.imshow('ESP32 TCP Preview', img)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # Serial mode
    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.2)

    # Directory capture mode
    if args.dir:
        save_dir = args.dir
        os.makedirs(save_dir, exist_ok=True)
        interval = 1.0 if args.interval is None else max(0.0, args.interval)
        remaining = args.count

        if args.preview:
            try:
                import cv2
                import numpy as np
                have_cv = True
            except Exception:
                have_cv = False
                print("OpenCV not available; continuing without preview.")
        else:
            have_cv = False

        while True:
            try:
                jpg_path = request_frame(ser, save_dir)
                print(f"Saved: {jpg_path}")
                if have_cv:
                    try:
                        import cv2
                        import numpy as np
                        data = open(jpg_path, 'rb').read()
                        img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            cv2.imshow('ESP32 Serial Preview', img)
                            if cv2.waitKey(1) & 0xFF == 27:
                                break
                    except Exception:
                        pass
                if remaining > 0:
                    remaining -= 1
                    if remaining == 0:
                        break
                if interval > 0:
                    time.sleep(interval)
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # One-shot capture (no preview)
    if not args.preview:
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    try:
        import cv2
        import numpy as np
    except Exception:
        print("OpenCV not available. Install with: pip install opencv-python")
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    while True:
        try:
            jpg_path = request_frame(ser, args.out)
            data = open(jpg_path, 'rb').read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                print("Failed to decode JPEG")
                continue
            cv2.imshow('ESP32 Serial Preview', img)
            if cv2.waitKey(1) & 0xFF == 27:
                break
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(0.2)

if __name__ == '__main__':
    main()


