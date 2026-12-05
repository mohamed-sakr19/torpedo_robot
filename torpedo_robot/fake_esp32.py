"""Fake ESP32 for testing the laptop software without hardware.

Listens for "M,<left>,<right>" UDP commands on port 4210 and answers with
"S,<distance_cm>" (random values), exactly like the real firmware contract.
"""
import random
import socket

PORT = 4210


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', PORT))
    sock.settimeout(0.1)
    pc_addr = None
    last_command = None
    print(f'Fake ESP32 listening on UDP port {PORT}', flush=True)
    try:
        while True:
            try:
                data, addr = sock.recvfrom(64)
                pc_addr = addr
                command = data.decode(errors='replace')
                if command != last_command:        # print only when it changes
                    print('Got command:', command, flush=True)
                    last_command = command
            except socket.timeout:
                pass
            if pc_addr:
                distance = round(random.uniform(10, 100), 1)
                sock.sendto(f'S,{distance}'.encode(), pc_addr)
    except KeyboardInterrupt:
        print('Fake ESP32 stopped', flush=True)
    finally:
        sock.close()


if __name__ == '__main__':
    main()
