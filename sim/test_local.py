"""Prueba en local de RotorProcess contra el rotor virtual, sin hardware.

Uso (desde la carpeta del proyecto):
    uv run sim/test_local.py
"""

import multiprocessing as mp
import os
import sys
import threading
from pathlib import Path

# Pin simulado: hay que fijarlo antes de importar config
os.environ["ROTOR_SIM"] = "1"

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import serial  # noqa: E402
from rotor import RotorProcess  # noqa: E402
from virtual_rotor import VirtualRotor  # noqa: E402

results = []


def check(name, condition, detail=""):
    results.append(condition)
    mark = "OK  " if condition else "FALLO"
    print(f"\n[{mark}] {name}" + (f"  ({detail})" if detail else "") + "\n")


def main():
    # Rotor virtual en un hilo de este mismo proceso
    vr = VirtualRotor(address=1, pan=123.45, tilt=10.0)
    threading.Thread(target=vr.run, daemon=True).start()
    port = vr.port_name

    # 1-3: consultas normales
    rotor = RotorProcess(address=1, port=port)
    rotor.start()

    pos = rotor.get_position()
    check("get_position devuelve la posición del rotor", pos == (123.45, 10.0), pos)

    vr.pan, vr.tilt = 0, 35999          # en centésimas de grado
    pos = rotor.get_position()
    check("detecta el cambio de posición", pos == (0.0, 359.99), pos)

    pan, tilt = rotor.get_pan(), rotor.get_tilt()
    check("get_pan y get_tilt por separado", (pan, tilt) == (0.0, 359.99), (pan, tilt))

    rotor.stop()
    check("stop() termina el proceso", not rotor.is_alive())

    # 4: el rotor no responde (dirección equivocada)
    wrong = RotorProcess(address=2, port=port)
    wrong.start()
    try:
        wrong.get_pan()
        check("dirección equivocada -> TimeoutError", False, "no saltó ningún error")
    except TimeoutError as error:
        check("dirección equivocada -> TimeoutError", True, error)
    check("el proceso sigue vivo tras el error", wrong.is_alive())
    wrong.stop()

    # 5: el puerto no existe
    try:
        RotorProcess(port="/dev/noexiste").start()
        check("puerto inexistente -> SerialException", False, "no saltó ningún error")
    except serial.SerialException as error:
        check("puerto inexistente -> SerialException", True, type(error).__name__)

    passed = sum(results)
    print(f"===== {passed}/{len(results)} pruebas superadas =====")
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    # El rotor virtual corre en un hilo: con "spawn" se evita hacer fork() con hilos activos
    mp.set_start_method("spawn")
    sys.exit(main())
