"""Prueba del rotor real conectado a la Jetson (RS485 en /dev/ttyTHS1, pin de dirección 112).

Etapas:
  1. Entorno: versión de Python, puerto serie, chip GPIO, permisos y grupos.
  2. Pin de dirección: reserva la línea y (opcional) la conmuta para medirla.
  3. Consulta en bruto: envía las consultas de pan/tilt y muestra los bytes que vuelven.
  4. RotorProcess: varias consultas de posición con tiempos.

Uso (desde la carpeta del proyecto):
    uv run scripts/test_jetson.py                    # prueba completa con la configuración por defecto
    uv run scripts/test_jetson.py --count 20         # 20 consultas en la etapa 4
    uv run scripts/test_jetson.py --toggle-pin       # conmuta el pin para medirlo con multímetro/LED
    uv run scripts/test_jetson.py --scan             # busca baudios y dirección si el rotor no responde
    uv run scripts/test_jetson.py --move             # mueve el rotor (comprueba que recibe órdenes)
    uv run scripts/test_jetson.py --poll-test        # fiabilidad de las respuestas con el rotor quieto
    uv run scripts/test_jetson.py --reopen-test      # abre y cierra el puerto varias veces (-110)
    uv run scripts/test_jetson.py --reopen-test --no-close-baud --no-open-retry   # sin las correcciones
    uv run scripts/test_jetson.py --move-check       # lee, mueve y vuelve a leer (valida unidades)
    uv run scripts/test_jetson.py --move-scan        # intenta moverlo con cada baudio y dirección
    uv run scripts/test_jetson.py --move-scan --bauds 9600 --addr-max 255   # todas las direcciones
    uv run scripts/test_jetson.py --port /dev/ttyUSB0 --baud 9600 --address 2
"""

import argparse
import errno
import grp
import os
import statistics
import sys
import time
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"
BAUDS_SCAN = (2400, 4800, 9600, 19200)

# Se cargan en load_modules(), después de fijar las variables de entorno
config = pelcod = serial = RotorProcess = None


# --- Utilidades de salida ---------------------------------------------------
def section(title):
    print(f"\n=== {title} ===")


def ok(msg):
    print(f"  [OK]    {msg}")


def warn(msg):
    print(f"  [AVISO] {msg}")


def fail(msg):
    print(f"  [FALLO] {msg}")


def hint(msg):
    print(f"          -> {msg}")


def hexs(data):
    return data.hex(" ") if data else "(nada)"


# --- Configuración ----------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(description="Prueba del rotor Pelco-D en la Jetson")
    p.add_argument("--port", default=os.environ.get("ROTOR_PORT", "/dev/ttyTHS1"))
    p.add_argument("--baud", type=int, default=int(os.environ.get("ROTOR_BAUD", "2400")))
    p.add_argument("--address", type=int, default=int(os.environ.get("ROTOR_ADDR", "1")))
    p.add_argument("--chip", default=os.environ.get("ROTOR_GPIO_CHIP", "/dev/gpiochip0"))
    p.add_argument("--line", type=int, default=int(os.environ.get("ROTOR_GPIO_LINE", "112")))
    p.add_argument("--count", type=int, default=10, help="consultas en la etapa 4")
    p.add_argument("--toggle-pin", action="store_true",
                   help="conmuta el pin TX/RX con pausas para medirlo")
    p.add_argument("--scan", action="store_true",
                   help="prueba baudios y direcciones buscando el rotor")
    p.add_argument("--scan-max-address", type=int, default=8)
    p.add_argument("--move-scan", action="store_true",
                   help="manda 'derecha + parar' con cada baudio y dirección")
    p.add_argument("--bauds", default=",".join(str(b) for b in BAUDS_SCAN),
                   help="baudios para --scan/--move-scan, separados por comas (ej.: 9600)")
    p.add_argument("--addr-min", type=int, default=0, help="primera dirección de --move-scan")
    p.add_argument("--addr-max", type=int, default=None,
                   help="última dirección de --move-scan (por defecto --scan-max-address; máx. 255)")
    p.add_argument("--reopen-test", action="store_true",
                   help="abre, consulta y cierra el puerto --count veces seguidas")
    p.add_argument("--no-close-baud", action="store_true",
                   help="no dejar la UART a 115200 al cerrar (ROTOR_CLOSE_BAUD=0)")
    p.add_argument("--no-open-retry", action="store_true",
                   help="no reintentar la apertura si falla con -110 (ROTOR_OPEN_RETRY=0)")
    p.add_argument("--poll-test", action="store_true",
                   help="mide cuántas consultas responde el rotor quieto con distintas pausas")
    p.add_argument("--move-check", action="store_true",
                   help="lee la posición, mueve el rotor y vuelve a leer (para validar unidades)")
    p.add_argument("--move", action="store_true",
                   help="mueve el rotor a derecha e izquierda para comprobar que recibe órdenes")
    p.add_argument("--sim-pin", action="store_true",
                   help="pin simulado (para probar el script sin Jetson)")
    return p.parse_args()


def load_modules(args):
    """Fija la configuración por variables de entorno y carga los módulos del proyecto."""
    global config, pelcod, serial, RotorProcess
    os.environ.update({
        "ROTOR_PORT": args.port,
        "ROTOR_BAUD": str(args.baud),
        "ROTOR_ADDR": str(args.address),
        "ROTOR_GPIO_CHIP": args.chip,
        "ROTOR_GPIO_LINE": str(args.line),
        "ROTOR_SIM": "1" if args.sim_pin else "0",
        **({"ROTOR_CLOSE_BAUD": "0"} if args.no_close_baud else {}),
        **({"ROTOR_OPEN_RETRY": "0"} if args.no_open_retry else {}),
    })
    sys.path.insert(0, str(SRC))
    import serial as _serial
    import config as _config
    import pelcod as _pelcod
    from rotor import RotorProcess as _RotorProcess
    serial, config, pelcod, RotorProcess = _serial, _config, _pelcod, _RotorProcess


def find_position(data, expected_cmd, address):
    """Busca en los bytes recibidos una respuesta de posición válida."""
    for i in range(len(data) - pelcod.FRAME_LEN + 1):
        if data[i] != pelcod.SYNC:
            continue
        try:
            return pelcod.parse_position(data[i:i + pelcod.FRAME_LEN], expected_cmd, address)
        except ValueError:
            continue
    return None


def raw_exchange(port, frame, wait=0.5):
    """Envía una trama y devuelve todo lo recibido hasta una trama válida (+50 ms) o 'wait' s."""
    pending_gap = port._last_activity + port.gap - time.monotonic()
    if pending_gap > 0:
        time.sleep(pending_gap)  # la pausa entre tramas no cuenta en la medida de tiempos
    t0 = time.monotonic()
    port.send(frame)
    port.pin.set(config.PIN_RX)
    raw_exchange.switch_ms = (time.monotonic() - t0) * 1000
    ser = port.serial
    data = bytearray()
    deadline = time.monotonic() + wait
    raw_exchange.reply_ms = None
    try:
        while time.monotonic() < deadline:
            waiting = ser.in_waiting
            if waiting:
                if not data:
                    raw_exchange.reply_ms = (time.monotonic() - t0) * 1000
                data += ser.read(waiting)
                if has_valid_frame(data):
                    deadline = min(deadline, time.monotonic() + 0.05)
            else:
                time.sleep(0.002)
    finally:
        port.pin.set(config.PIN_IDLE)  # volver a reposo en cuanto termina la escucha
        port._last_activity = time.monotonic()
    return bytes(data)


def has_valid_frame(data):
    for i in range(len(data) - pelcod.FRAME_LEN + 1):
        frame = data[i:i + pelcod.FRAME_LEN]
        if frame[0] == pelcod.SYNC and pelcod.checksum(frame[1:6]) == frame[6]:
            return True
    return False


def interpret(kind, raw):
    """Posibles lecturas de un valor bruto de posición (centésimas de grado)."""
    signed16 = raw - 65536 if raw >= 32768 else raw
    text = f"bruto {raw} (0x{raw:04X}): sin signo {raw / 100:.2f}°, int16 {signed16 / 100:+.2f}°"
    if raw <= 35999:
        text += f", 360-x {(raw - 36000 if raw > 18000 else raw) / 100:+.2f}°"
    return f"{kind}: {text}"


# --- Etapa 1: entorno -------------------------------------------------------
def check_environment(args):
    section("1. Entorno")
    good = True
    print(f"  Python {sys.version.split()[0]}  ({sys.executable})")

    groups = {grp.getgrgid(g).gr_name for g in os.getgroups()}
    print(f"  Grupos del usuario: {', '.join(sorted(groups)) or '(ninguno)'}")

    if not os.path.exists(args.port):
        fail(f"no existe {args.port}")
        hint("revisa que la UART esté habilitada en el device tree / jetson-io")
        return False
    if os.access(args.port, os.R_OK | os.W_OK):
        ok(f"{args.port} accesible")
    else:
        fail(f"sin permisos de lectura/escritura en {args.port}")
        hint("sudo usermod -aG dialout $USER  (y cierra sesión)")
        good = False

    if args.sim_pin:
        warn("pin simulado: no se comprueba el chip GPIO")
        return good
    if not os.path.exists(args.chip):
        fail(f"no existe {args.chip}")
        return False
    if os.access(args.chip, os.R_OK | os.W_OK):
        ok(f"{args.chip} accesible")
    else:
        fail(f"sin permisos en {args.chip}")
        hint("sudo usermod -aG gpio $USER  (y cierra sesión)")
        good = False
    return good


# --- Etapa 2: pin de dirección ---------------------------------------------
def test_pin(args):
    section(f"2. Pin de dirección ({args.chip}, línea {args.line})")
    if args.sim_pin:
        warn("pin simulado: se omite")
        return True
    try:
        pin = config.DirectionPin(args.chip, args.line, initial=config.PIN_IDLE)
    except OSError as error:
        fail(f"no se pudo reservar la línea: {error}")
        if error.errno == errno.EBUSY:
            hint("otro proceso la tiene reservada (compruébalo con: gpioinfo | grep -w 112)")
        elif error.errno in (errno.EACCES, errno.EPERM):
            hint("problema de permisos en el chip GPIO")
        elif error.errno == errno.EINVAL:
            hint(f"la línea {args.line} no existe en {args.chip}; prueba otro --chip")
        return False
    try:
        idle = "RX" if config.PIN_IDLE == config.PIN_RX else "TX"
        ok(f"línea {args.line} reservada como salida, en reposo {idle} ({config.PIN_IDLE})")
        if args.toggle_pin:
            print("  Conmutando el pin (mide con multímetro o LED). Ctrl+C para parar.")
            try:
                for _ in range(5):
                    for value, name in ((config.PIN_TX, "TX"), (config.PIN_RX, "RX")):
                        pin.set(value)
                        print(f"          pin = {value} ({name})")
                        time.sleep(2)
            except KeyboardInterrupt:
                print()
            pin.set(config.PIN_IDLE)
    finally:
        pin.close()
    return True


# --- Etapa 3: consulta en bruto --------------------------------------------
def test_raw(args):
    section(f"3. Consulta en bruto ({args.port}, {args.baud} baudios, dirección {args.address})")
    try:
        port = config.RS485Port(args.port, args.baud)
    except (OSError, serial.SerialException) as error:
        fail(f"no se pudo abrir el puerto: {error}")
        return False

    good = True
    try:
        print(f"  Pausa mínima entre tramas: {config.QUERY_GAP * 1000:.0f} ms")
        pan_q = ("pan", pelcod.query_pan(args.address), pelcod.RESPONSE_PAN)
        tilt_q = ("tilt", pelcod.query_tilt(args.address), pelcod.RESPONSE_TILT)
        # pan, pan, tilt, tilt: distingue "falla la segunda consulta" de "no admite tilt"
        for name, query, resp_cmd in (pan_q, pan_q, tilt_q, tilt_q):
            data = raw_exchange(port, query)
            frame_ms = len(query) * 10 / args.baud * 1000
            print(f"  {name:4}  TX: {hexs(query)}   (trama: {frame_ms:.1f} ms, "
                  f"pin en RX a los {raw_exchange.switch_ms:.1f} ms)")
            print(f"        RX: {hexs(data)}")
            value = find_position(data, resp_cmd, args.address)
            if raw_exchange.reply_ms is not None:
                print(f"        primer byte recibido a los {raw_exchange.reply_ms:.1f} ms del inicio del envío")
            if value is not None:
                ok(interpret(name, value))
                if data.startswith(query):
                    warn("se recibe el eco de la propia trama (el receptor sigue activo al transmitir)")
                continue
            good = False
            if not data:
                fail("no llega nada")
                hint("revisa alimentación del rotor, A/B (prueba a cruzarlos) y la masa común")
                hint(f"comprueba la polaridad del pin (TX={config.PIN_TX}, RX={config.PIN_RX}) con --toggle-pin")
                hint("prueba --scan por si los baudios o la dirección no coinciden")
            elif data == query:
                fail("solo se recibe el eco de la trama enviada, el rotor no contesta")
                hint("el rotor puede no admitir la consulta 0x51/0x53, o la dirección no coincide")
            else:
                fail("llegan bytes pero no forman una respuesta válida")
                hint("suele ser velocidad en baudios incorrecta o A/B cruzados: prueba --scan")
    finally:
        port.close()
    return good


# --- Etapa 4: RotorProcess --------------------------------------------------
def test_process(args):
    section(f"4. RotorProcess ({args.count} consultas)")
    rotor = RotorProcess(address=args.address, port=args.port, baudrate=args.baud)
    try:
        rotor.start()
    except Exception as error:
        fail(f"no arrancó: {type(error).__name__}: {error}")
        return False

    times, errors = [], 0
    try:
        for i in range(1, args.count + 1):
            t0 = time.monotonic()
            try:
                pan, tilt = rotor.get_position()
            except Exception as error:
                errors += 1
                print(f"  {i:3}  error: {type(error).__name__}: {error}")
                continue
            dt = (time.monotonic() - t0) * 1000
            times.append(dt)
            signed_tilt = tilt - 360 if tilt > 180 else tilt
            print(f"  {i:3}  pan = {pan:7.2f}°   tilt = {tilt:7.2f}°"
                  f"  (con signo: {signed_tilt:+7.2f}°)   {dt:6.1f} ms")
    finally:
        rotor.stop()

    if times:
        print(f"  Tiempo por consulta: media {statistics.mean(times):.1f} ms, "
              f"mín {min(times):.1f} ms, máx {max(times):.1f} ms")
    if errors:
        fail(f"{errors}/{args.count} consultas fallidas")
        return False
    ok(f"{args.count}/{args.count} consultas correctas; proceso detenido: {not rotor.is_alive()}")
    return True


# --- Prueba de movimiento -------------------------------------------------
def test_move(args):
    section(f"Movimiento ({args.port}, {args.baud} baudios, dirección {args.address})")
    try:
        port = config.RS485Port(args.port, args.baud)
    except (OSError, serial.SerialException) as error:
        fail(f"no se pudo abrir el puerto: {error}")
        return False
    stop = pelcod.build_frame(args.address, 0x00, 0x00, 0x00, 0x00)
    try:
        for name, cmd2 in (("derecha", 0x02), ("izquierda", 0x04)):
            frame = pelcod.build_frame(args.address, 0x00, cmd2, 0x20, 0x00)
            print(f"  {name:9} TX: {hexs(frame)}  (2 s)")
            port.send(frame)
            time.sleep(2)
            print(f"  {'parar':9} TX: {hexs(stop)}")
            port.send(stop)
            time.sleep(1)
    finally:
        port.send(stop)
        port.close()
    print("  ¿Se ha movido el rotor a la derecha y luego a la izquierda?")
    return True


# --- Reapertura del puerto -------------------------------------------------
def reopen_test(args):
    section(f"Reapertura: {args.count} ciclos abrir -> consultar pan -> cerrar "
            f"(cierre a {config.CLOSE_BAUD or 'sin cambiar'} baudios, "
            f"reintentos {config.OPEN_RETRY_S:.0f} s)")
    opened_first, opened_retry, failed, replies = 0, 0, 0, 0
    for i in range(1, args.count + 1):
        t0 = time.monotonic()
        try:
            port = config.RS485Port(args.port, args.baud)
        except (OSError, serial.SerialException) as error:
            failed += 1
            print(f"  {i:3}  NO abre ({time.monotonic() - t0:.1f} s): {error}")
            time.sleep(0.2)
            continue
        open_s = time.monotonic() - t0
        try:
            data = port.exchange(pelcod.query_pan(args.address), pelcod.FRAME_LEN)
        finally:
            port.close()
        ok_reply = data is not None
        replies += ok_reply
        if port.open_attempts == 1:
            opened_first += 1
            how = "abre a la primera"
        else:
            opened_retry += 1
            how = f"abre tras {port.open_attempts} intentos ({open_s:.1f} s)"
        print(f"  {i:3}  {how:32} respuesta: {'sí' if ok_reply else 'no'}")
        time.sleep(0.2)
    print(f"  Resumen: {opened_first} a la primera, {opened_retry} con reintentos, "
          f"{failed} sin abrir; {replies} respuestas")
    if failed:
        fail("hubo aperturas que no se recuperaron")
        return False
    if opened_retry:
        warn("hizo falta reintentar: el -110 sigue apareciendo, pero los reintentos lo cubren")
    else:
        ok("todas las aperturas a la primera")
    return True


# --- Fiabilidad de las respuestas -----------------------------------------
def poll_test(args):
    modes = ("drain", "timed")
    gaps = (0.2, 0.5)
    section(f"Fiabilidad: {args.count} consultas de pan por modo {modes} y pausa {gaps} s")
    try:
        port = config.RS485Port(args.port, args.baud)
    except (OSError, serial.SerialException) as error:
        fail(f"no se pudo abrir el puerto: {error}")
        return False
    query = pelcod.query_pan(args.address)
    frame_ms = len(query) * 10 / args.baud * 1000
    print(f"  Trama de {frame_ms:.1f} ms. 'pin a RX' = cuándo soltamos el bus desde el inicio del envío.")
    try:
        for mode in modes:
            port.tx_switch = mode
            for gap in gaps:
                port.gap = gap
                results, latencies, switches = [], [], []
                for _ in range(args.count):
                    data = raw_exchange(port, query)
                    switches.append(raw_exchange.switch_ms)
                    value = find_position(data, pelcod.RESPONSE_PAN, args.address)
                    if value is not None:
                        results.append("o")
                        latencies.append(raw_exchange.reply_ms)
                    else:
                        results.append("." if not data else "x")
                        if data:
                            print(f"    fallo con bytes: {hexs(data)}")
                hits = results.count("o")
                sw = f"pin a RX {min(switches):.1f}-{max(switches):.1f} ms"
                lat = (f", primer byte a {min(latencies):.1f}-{max(latencies):.1f} ms"
                       if latencies else "")
                print(f"  {mode:5} pausa {gap:.1f} s: {hits:2}/{args.count}  "
                      f"{''.join(results)}  ({sw}{lat})")
    finally:
        port.close()
    print("  o = respuesta válida, . = no llega nada, x = llegan bytes no válidos")
    return True


# --- Comprobación de unidades con movimiento -------------------------------
def move_check(args):
    section("Comprobación de unidades: leer, mover, volver a leer")
    print("  El rotor gira a unos 10°/s. Cada movimiento dura 2 s (unos 20°).")
    try:
        port = config.RS485Port(args.port, args.baud)
    except (OSError, serial.SerialException) as error:
        fail(f"no se pudo abrir el puerto: {error}")
        return False
    from rotor import Rotor
    rotor = Rotor(args.address, port)
    stop = pelcod.build_frame(args.address, 0x00, 0x00, 0x00, 0x00)
    moves = (("derecha", 0x02, 0x00), ("izquierda", 0x04, 0x00),
             ("arriba", 0x08, 0x00), ("abajo", 0x10, 0x00))
    try:
        def read(label):
            try:
                pan, tilt = rotor.get_pan_raw(), rotor.get_tilt_raw()
            except Exception as error:
                print(f"  {label:16} error: {type(error).__name__}: {error}")
                return None
            print(f"  {label:16} {interpret('pan', pan)}")
            print(f"  {'':16} {interpret('tilt', tilt)}")
            return pan, tilt
        def wait_for_reply(max_s=10.0):
            """Consulta pan cada 0,5 s hasta que responda; devuelve los segundos tardados."""
            t0 = time.monotonic()
            query = pelcod.query_pan(args.address)
            while time.monotonic() - t0 < max_s:
                if port.exchange(query, pelcod.FRAME_LEN) is not None:
                    return time.monotonic() - t0
                time.sleep(0.3)
            return None

        read("inicio")
        for name, cmd2, _ in moves:
            speed_pan = 0x3F if cmd2 in (0x02, 0x04) else 0x00
            speed_tilt = 0x3F if cmd2 in (0x08, 0x10) else 0x00
            port.send(pelcod.build_frame(args.address, 0x00, cmd2, speed_pan, speed_tilt))
            time.sleep(2)
            port.send(stop)
            elapsed = wait_for_reply()
            if elapsed is None:
                print(f"  tras {name:10} sin respuesta durante 10 s tras parar")
                continue
            print(f"  tras {name:10} vuelve a responder a los {elapsed:.1f} s de parar")
            read(f"tras {name}")
    finally:
        port.send(stop)
        port.close()
    print("  Compara qué lectura cambia unos 20° en el sentido esperado: esa es la buena.")
    return True


# --- Barrido de movimiento -------------------------------------------------
def move_scan(args):
    bauds = [int(b) for b in args.bauds.split(",")]
    addr_max = min(255, args.addr_max if args.addr_max is not None else args.scan_max_address)
    addresses = range(args.addr_min, addr_max + 1)
    section(f"Barrido de movimiento: baudios {bauds}, direcciones {args.addr_min}..{addr_max}")
    print(f"  Unos {len(bauds) * len(addresses) * 0.7 / 60:.1f} min. Mira el rotor y anota la "
          "combinación en la que se mueva. Ctrl+C para parar.")
    try:
        port = config.RS485Port(args.port, bauds[0])  # solo transmite: no escucha el bus
    except (OSError, serial.SerialException) as error:
        fail(f"no se pudo abrir el puerto: {error}")
        return False
    try:
        for baud in bauds:
            port.serial.baudrate = baud
            for address in addresses:
                right = pelcod.build_frame(address, 0x00, 0x02, 0x3F, 0x00)
                stop = pelcod.build_frame(address, 0x00, 0x00, 0x00, 0x00)
                print(f"  {baud:5} baudios, dirección {address:3}", flush=True)
                for _ in range(4):          # repetida ~0,4 s, como haría un mando
                    port.send(right)
                    time.sleep(0.1)
                port.send(stop)
                time.sleep(0.3)
    except KeyboardInterrupt:
        print()
    finally:
        port.close()
    return True


# --- Búsqueda de baudios y dirección ---------------------------------------
def scan(args):
    section(f"Búsqueda de baudios y dirección (1..{args.scan_max_address})")
    # El puerto se abre UNA sola vez y se cambia la velocidad sobre la marcha:
    # reabrirlo tras escuchar un bus sin respuesta puede dejar la UART bloqueada (-110).
    try:
        bauds = [int(b) for b in args.bauds.split(",")]
        port = config.RS485Port(args.port, bauds[0])
    except (OSError, serial.SerialException) as error:
        fail(f"no se pudo abrir el puerto: {error}")
        return False
    found = []
    try:
        for baud in bauds:
            port.serial.baudrate = baud
            for address in range(1, args.scan_max_address + 1):
                data = raw_exchange(port, pelcod.query_pan(address), wait=0.3)
                value = find_position(data, pelcod.RESPONSE_PAN, address)
                if value is not None:
                    ok(f"responde a {baud} baudios, dirección {address} (pan = {value / 100:.2f}°)")
                    found.append((baud, address))
                elif data and data != pelcod.query_pan(address):
                    print(f"  {baud:5} baudios, dir {address}: bytes no válidos {hexs(data)}")
            print(f"  {baud} baudios: revisado")
    finally:
        port.close()
    if not found:
        fail("ninguna combinación ha respondido")
        hint("revisa cableado, alimentación y polaridad del pin; o amplía --scan-max-address")
        return False
    baud, address = found[0]
    hint(f"vuelve a lanzar con: --baud {baud} --address {address}")
    return True


def main():
    args = parse_args()
    load_modules(args)

    if not check_environment(args):
        print("\nCorrige el entorno antes de seguir.")
        return 1
    if not test_pin(args):
        return 1
    if args.reopen_test:
        return 0 if reopen_test(args) else 1
    if args.poll_test:
        return 0 if poll_test(args) else 1
    if args.move_check:
        return 0 if move_check(args) else 1
    if args.move_scan:
        return 0 if move_scan(args) else 1
    if args.move:
        return 0 if test_move(args) else 1
    if args.scan:
        return 0 if scan(args) else 1
    if not test_raw(args):
        print("\nLa consulta en bruto ha fallado; se omite la etapa 4.")
        return 1
    if not test_process(args):
        return 1
    print("\nTodo correcto.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
