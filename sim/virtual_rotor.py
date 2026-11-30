"""Rotor Pelco-D virtual.

Crea un puerto serie virtual (pty) y responde a las consultas de posición
como lo haría el rotor real.

Uso:
    python sim/virtual_rotor.py --pan 123.45 --tilt 10
    # muestra la ruta del puerto, por ejemplo /dev/pts/5; en otra terminal:
    ROTOR_PORT=/dev/pts/5 ROTOR_SIM=1 python src/rotor.py
"""

import argparse
import os
import pty
import sys
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import pelcod  # noqa: E402


class VirtualRotor:
    def __init__(self, address=1, pan=0.0, tilt=0.0):
        self.address = address
        self.pan = int(round(pan * 100)) % 36000
        self.tilt = int(round(tilt * 100)) % 36000
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.port_name = os.ttyname(self.slave)
        self._buffer = bytearray()

    def handle(self, frame):
        """Devuelve la respuesta a una trama, o None si no hay que responder."""
        try:
            address, _cmd1, cmd2, _d1, _d2 = pelcod.parse_frame(frame)
        except ValueError as error:
            print(f"[rotor] trama descartada: {error}")
            return None
        if address != self.address:
            return None
        if cmd2 == pelcod.QUERY_PAN:
            return pelcod.position_response(self.address, pelcod.RESPONSE_PAN, self.pan)
        if cmd2 == pelcod.QUERY_TILT:
            return pelcod.position_response(self.address, pelcod.RESPONSE_TILT, self.tilt)
        print(f"[rotor] comando no soportado: 0x{cmd2:02X}")
        return None

    def run(self):
        print(f"Rotor virtual en {self.port_name} (dirección {self.address}, "
              f"pan {self.pan / 100:.2f}°, tilt {self.tilt / 100:.2f}°). Ctrl+C para salir.")
        while True:
            self._buffer += os.read(self.master, 64)
            while True:
                start = self._buffer.find(pelcod.SYNC)
                if start < 0:
                    self._buffer.clear()
                    break
                del self._buffer[:start]
                if len(self._buffer) < pelcod.FRAME_LEN:
                    break
                frame = bytes(self._buffer[:pelcod.FRAME_LEN])
                del self._buffer[:pelcod.FRAME_LEN]
                print(f"[rotor] <- {frame.hex(' ')}")
                response = self.handle(frame)
                if response:
                    print(f"[rotor] -> {response.hex(' ')}")
                    os.write(self.master, response)


def main():
    parser = argparse.ArgumentParser(description="Rotor Pelco-D virtual")
    parser.add_argument("--address", type=int, default=1)
    parser.add_argument("--pan", type=float, default=0.0, help="grados")
    parser.add_argument("--tilt", type=float, default=0.0, help="grados")
    args = parser.parse_args()
    try:
        VirtualRotor(args.address, args.pan, args.tilt).run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
