"""Comprueba con el osciloscopio si el bus RS485 está polarizado.

NO abre la UART (no puede provocar el -110): solo conmuta la línea 112.

  Fase TX (112=0): el transmisor de la Orin está activo e impone el bus.
  Fase RX (112=1): el transmisor se suelta y nadie impone el bus (el rotor
                   solo transmite cuando responde a una consulta).

Qué mirar en la fase RX (función matemática A - B):
  - Bus polarizado:     A - B se queda estable por encima de +200 mV.
  - Bus SIN polarizar:  A - B cae poco a poco hasta ~0 V (o se queda entre
                        -200 mV y +200 mV). El receptor no sabe si es 0 o 1
                        y la UART puede ver un "break".

Uso (desde la carpeta del proyecto):
    python scripts/bias_check.py                    # 5 ciclos de 3 s TX + 3 s RX
    python scripts/bias_check.py --cycles 10 --seconds 5
    python scripts/bias_check.py --hold rx          # deja el pin en RX hasta Ctrl+C
    python scripts/bias_check.py --hold tx          # deja el pin en TX hasta Ctrl+C
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import config  # noqa: E402


def main():
    p = argparse.ArgumentParser(description="Comprobación de la polarización del bus RS485")
    p.add_argument("--chip", default=config.GPIO_CHIP)
    p.add_argument("--line", type=int, default=config.GPIO_LINE)
    p.add_argument("--cycles", type=int, default=5)
    p.add_argument("--seconds", type=float, default=3.0, help="duración de cada fase")
    p.add_argument("--hold", choices=("tx", "rx"), help="dejar el pin fijo hasta Ctrl+C")
    p.add_argument("--sim-pin", action="store_true", help="pin simulado (sin Jetson)")
    args = p.parse_args()

    pin = (config.SimulatedPin(verbose=False) if args.sim_pin
           else config.DirectionPin(args.chip, args.line, initial=config.PIN_TX))
    names = {config.PIN_TX: "TX (Orin impone el bus)", config.PIN_RX: "RX (bus suelto)"}
    print(f"Línea {args.line} de {args.chip}. La UART no se abre.")
    print("Osciloscopio: A - B, ~1 V/div, 500 ms/div o modo roll, disparo Auto.\n")
    try:
        if args.hold:
            value = config.PIN_TX if args.hold == "tx" else config.PIN_RX
            pin.set(value)
            print(f"Pin = {value}: {names[value]}. Ctrl+C para terminar.")
            while True:
                time.sleep(1)
        for cycle in range(1, args.cycles + 1):
            for value in (config.PIN_TX, config.PIN_RX):
                pin.set(value)
                print(f"ciclo {cycle}/{args.cycles}  pin = {value}: {names[value]:24}"
                      f" {args.seconds:.0f} s", flush=True)
                time.sleep(args.seconds)
    except KeyboardInterrupt:
        print()
    finally:
        pin.set(config.PIN_IDLE)   # dejar el transceptor en su estado de reposo
        pin.close()
        idle = "RX" if config.PIN_IDLE == config.PIN_RX else "TX"
        print(f"Pin en reposo ({idle}) y liberado.")


if __name__ == "__main__":
    main()
