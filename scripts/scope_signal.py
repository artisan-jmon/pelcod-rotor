"""Genera señales en el bus RS485 para verlas con el osciloscopio.

Fase 1: 0x55 continuo -> onda cuadrada (cada bit dura 1/baudios; a 9600 = 104 us).
Fase 2: trama Pelco-D "derecha" repetida cada 100 ms, y al final "parar".

El pin se queda en TX todo el tiempo y nunca se escucha el bus, así que no
bloquea la UART.

Uso (desde la carpeta del proyecto):
    python scripts/scope_signal.py
    python scripts/scope_signal.py --baud 2400 --address 2 --seconds 30
    ROTOR_NO_PIN=1 python scripts/scope_signal.py --port /dev/ttyUSB4   # adaptador USB-RS485
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import config  # noqa: E402
import pelcod  # noqa: E402


def main():
    p = argparse.ArgumentParser(description="Señales de prueba para el osciloscopio")
    p.add_argument("--port", default=config.SERIAL_PORT)
    p.add_argument("--baud", type=int, default=config.BAUDRATE)
    p.add_argument("--address", type=int, default=config.ADDRESS)
    p.add_argument("--seconds", type=float, default=20, help="duración de cada fase")
    args = p.parse_args()

    bit_us = 1e6 / args.baud
    frame_ms = 7 * 10 / args.baud * 1000
    right = pelcod.build_frame(args.address, 0x00, 0x02, 0x20, 0x00)
    stop = pelcod.build_frame(args.address, 0x00, 0x00, 0x00, 0x00)

    print(f"Puerto {args.port}, {args.baud} baudios, dirección {args.address}")
    port = config.RS485Port(args.port, args.baud)
    try:
        print(f"\nFase 1: {args.seconds:.0f} s de 0x55 continuo "
              f"(onda cuadrada, cada bit = {bit_us:.0f} us)")
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            port.send(b"\x55" * 64)

        print(f"\nFase 2: {args.seconds:.0f} s de trama 'derecha' cada 100 ms "
              f"(cada trama dura {frame_ms:.1f} ms)")
        print(f"  trama: {right.hex(' ')}")
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            port.send(right)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nInterrumpido")
    finally:
        port.send(stop)
        print(f"\nEnviado 'parar': {stop.hex(' ')}")
        port.close()


if __name__ == "__main__":
    main()
