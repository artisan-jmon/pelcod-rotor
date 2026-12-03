"""Configuración del puerto serie y control del pin de dirección del RS485.

Todos los valores se pueden sobreescribir con variables de entorno:
    ROTOR_PORT        puerto serie            (por defecto /dev/ttyTHS1)
    ROTOR_BAUD        baudios                 (por defecto 2400)
    ROTOR_ADDR        dirección Pelco-D       (por defecto 1)
    ROTOR_GPIO_CHIP   chip GPIO               (por defecto /dev/gpiochip0)
    ROTOR_GPIO_LINE   línea del pin dirección (por defecto 112)
    ROTOR_QUERY_GAP   pausa mínima entre tramas, en s (por defecto 0.2)
    ROTOR_RETRIES     reintentos de una consulta sin respuesta (por defecto 2)
    ROTOR_TX_SWITCH   cómo pasar a RX tras enviar: "timed" (por defecto) o "drain"
    ROTOR_TX_MARGIN   margen tras el último bit en modo "timed", en bits (por defecto 0.5)
    ROTOR_IDLE        estado de reposo del pin: "rx" (por defecto, bus polarizado) o "tx"
    ROTOR_CLOSE_BAUD  baudios a los que se deja la UART al cerrar (por defecto 115200; 0 = no tocar)
    ROTOR_OPEN_RETRY  segundos reintentando abrir el puerto si falla con -110 (por defecto 5)
    ROTOR_SIM=1       usar un pin simulado (para depurar sin el Jetson)
"""

import errno
import fcntl
import os
import struct
import time

import serial

# --- Puerto serie -----------------------------------------------------------
SERIAL_PORT = os.environ.get("ROTOR_PORT", "/dev/ttyTHS1")
BAUDRATE = int(os.environ.get("ROTOR_BAUD", "2400"))
TIMEOUT = 0.5  # segundos de espera para la respuesta del rotor
CLOSE_SETTLE = 0.1  # segundos con el pin en reposo antes de cerrar el puerto
# Pausa mínima entre el final de un intercambio y la siguiente trama: el rotor
# puede necesitar tiempo antes de aceptar otra orden o consulta.
QUERY_GAP = float(os.environ.get("ROTOR_QUERY_GAP", "0.2"))
RETRIES = int(os.environ.get("ROTOR_RETRIES", "2"))  # reintentos si una consulta no responde
# Cuándo se suelta el bus (pin a RX) tras enviar una trama:
#   "drain": se espera a tcdrain (serial.flush()). En la Orin vuelve unos ms tarde y con
#            retraso variable: si el rotor contesta rápido, el inicio de la respuesta choca
#            con nuestro transmisor aún activo y se pierde.
#   "timed": se calcula la duración de la trama (10 bits por byte) y se cambia el pin justo
#            al terminar el último bit + TX_MARGIN bits, como hace un FTDI por hardware.
TX_SWITCH = os.environ.get("ROTOR_TX_SWITCH", "timed")
TX_MARGIN_BITS = float(os.environ.get("ROTOR_TX_MARGIN", "0.5"))
ADDRESS = int(os.environ.get("ROTOR_ADDR", "1"))

# --- Pin de dirección del transceptor RS485 ---------------------------------
GPIO_CHIP = os.environ.get("ROTOR_GPIO_CHIP", "/dev/gpiochip0")
GPIO_LINE = int(os.environ.get("ROTOR_GPIO_LINE", "112"))
PIN_TX = 0  # la Orin transmite al rotor
PIN_RX = 1  # la Orin recibe del rotor
# Estado de reposo del pin (al abrir y cerrar el puerto y entre tramas).
# El driver de la UART falla al abrir ("Failed to enable FIFO mode: -110") si la
# entrada RX de la UART no está en reposo (nivel alto) en ese momento:
#   - En TX, el receptor del transceptor está apagado y su salida queda desconectada:
#     la entrada RX de la UART flota.
#   - En RX, el receptor da un "1" firme SOLO si el bus está polarizado
#     (1 kΩ de D+ a +5 V y 1 kΩ de D− a GND). Sin polarización da un nivel bajo.
# Con el bus polarizado, el reposo correcto es RX (como cualquier equipo RS485).
PIN_IDLE = PIN_TX if os.environ.get("ROTOR_IDLE", "rx").lower() == "tx" else PIN_RX
IDLE_SETTLE = 0.02  # segundos con el pin en reposo antes de abrir el puerto

# Reapertura del puerto (driver serial-tegra): tras cerrar /dev/ttyTHS1 a 2400 baudios,
# la siguiente apertura falla durante unos segundos con "Failed to enable FIFO mode: -110".
# Hipótesis: el driver espera la activación de la FIFO con un tiempo pensado para
# velocidades altas y el hardware aún conserva los 2400 baudios. Por eso, antes de
# cerrar, se deja la UART a CLOSE_BAUD, y si la apertura falla se reintenta.
CLOSE_BAUD = int(os.environ.get("ROTOR_CLOSE_BAUD", "115200"))
OPEN_RETRY_S = float(os.environ.get("ROTOR_OPEN_RETRY", "5"))
OPEN_RETRY_INTERVAL = 0.5
SIMULATED_PIN = os.environ.get("ROTOR_SIM") == "1"

# ioctl de la interfaz GPIO v1 del kernel (linux/gpio.h)
_GPIO_GET_LINEHANDLE_IOCTL = 0xC16CB403          # _IOWR(0xB4, 0x03, gpiohandle_request)
_GPIOHANDLE_SET_LINE_VALUES_IOCTL = 0xC040B409   # _IOWR(0xB4, 0x09, gpiohandle_data)
_GPIOHANDLE_REQUEST_OUTPUT = 1 << 1
_HANDLE_REQUEST_FMT = "64I I 64B 32s I i"        # struct gpiohandle_request (364 bytes)
_FD_OFFSET = struct.calcsize("64I I 64B 32s I")  # posición del campo fd en la respuesta


class DirectionPin:
    """Pin de dirección controlado con ioctl sobre /dev/gpiochipN (solo librería estándar)."""

    def __init__(self, chip=GPIO_CHIP, line=GPIO_LINE, initial=PIN_IDLE):
        request = struct.pack(
            _HANDLE_REQUEST_FMT,
            line, *[0] * 63,               # lineoffsets
            _GPIOHANDLE_REQUEST_OUTPUT,    # flags
            initial, *[0] * 63,            # default_values
            b"rotor-rs485",                # consumer_label
            1,                             # lines
            0,                             # fd (lo rellena el kernel)
        )
        chip_fd = os.open(chip, os.O_RDONLY)
        try:
            result = fcntl.ioctl(chip_fd, _GPIO_GET_LINEHANDLE_IOCTL, request)
        finally:
            os.close(chip_fd)
        self._fd = struct.unpack_from("i", result, _FD_OFFSET)[0]

    def set(self, value):
        data = struct.pack("64B", 1 if value else 0, *[0] * 63)
        fcntl.ioctl(self._fd, _GPIOHANDLE_SET_LINE_VALUES_IOCTL, data)

    def close(self):
        if self._fd is not None:
            try:
                self.set(PIN_IDLE)  # dejar el pin en su estado de reposo al liberarlo
            finally:
                os.close(self._fd)
            self._fd = None


class SimulatedPin:
    """Sustituye al pin real: solo muestra los cambios con su marca de tiempo."""

    def __init__(self, verbose=True):
        self.verbose = verbose
        self._t0 = time.monotonic()

    def set(self, value):
        if self.verbose:
            name = "TX" if value == PIN_TX else "RX"
            print(f"[pin] {time.monotonic() - self._t0:8.4f}s -> {value} ({name})")

    def close(self):
        pass


def default_pin():
    if SIMULATED_PIN:
        return SimulatedPin()
    return DirectionPin()


class RS485Port:
    """Puerto serie half-duplex: gestiona el pin de dirección al enviar y recibir."""

    def __init__(self, port=SERIAL_PORT, baudrate=BAUDRATE, timeout=TIMEOUT, pin=None,
                 gap=QUERY_GAP, tx_switch=TX_SWITCH, tx_margin_bits=TX_MARGIN_BITS):
        if tx_switch not in ("timed", "drain"):
            raise ValueError(f"tx_switch debe ser 'timed' o 'drain', no {tx_switch!r}")
        self.tx_switch = tx_switch
        self.tx_margin_bits = tx_margin_bits
        self.timeout = timeout
        self.gap = gap
        self._last_activity = 0.0
        self.pin = pin if pin is not None else default_pin()
        # El pin se fija en reposo ANTES de abrir el puerto: el driver inicializa la
        # UART al abrirlo y necesita que su entrada RX esté en reposo en ese momento.
        self.pin.set(PIN_IDLE)
        time.sleep(IDLE_SETTLE)
        self.open_attempts = 0
        try:
            self.serial = self._open_with_retry(port, baudrate, timeout)
        except Exception:
            self.pin.close()
            raise

    def _open_with_retry(self, port, baudrate, timeout):
        """Abre el puerto; si el driver falla con ETIMEDOUT (-110), reintenta un rato."""
        deadline = time.monotonic() + OPEN_RETRY_S
        while True:
            self.open_attempts += 1
            try:
                return serial.Serial(
                    port, baudrate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=timeout,
                    write_timeout=1.0,
                )
            except serial.SerialException as error:
                if getattr(error, "errno", None) != errno.ETIMEDOUT or time.monotonic() >= deadline:
                    raise
                time.sleep(OPEN_RETRY_INTERVAL)

    def send(self, frame):
        """Envía una trama con el pin en TX, espera a que salga entera y vuelve a reposo."""
        wait = self._last_activity + self.gap - time.monotonic()
        if wait > 0:
            time.sleep(wait)  # respeta la pausa mínima entre tramas
        self.pin.set(PIN_TX)
        self.serial.reset_input_buffer()
        baud = self.serial.baudrate
        start = time.perf_counter()
        self.serial.write(frame)
        if self.tx_switch == "drain":
            self.serial.flush()  # tcdrain: espera a que el driver dé por enviada la trama
        else:
            # Fin del último bit de parada (8N1 = 10 bits por byte) + margen.
            end = start + (len(frame) * 10 + self.tx_margin_bits) / baud
            remaining = end - time.perf_counter()
            if remaining > 0.002:
                time.sleep(remaining - 0.002)   # dormir casi todo...
            while time.perf_counter() < end:    # ...y afinar los últimos 2 ms
                pass
        self.pin.set(PIN_IDLE)
        self._last_activity = time.monotonic()

    def exchange(self, frame, length=7):
        """Envía una trama y espera una respuesta de 'length' bytes.

        El pin pasa a RX justo al terminar la trama y vuelve al estado de reposo en
        cuanto llega la respuesta o vence el timeout.
        """
        self.send(frame)
        self.pin.set(PIN_RX)
        try:
            return self.read_frame(length)
        finally:
            self.pin.set(PIN_IDLE)
            self._last_activity = time.monotonic()

    def read_frame(self, length=7):
        """Espera una trama válida (0xFF + checksum correcto) durante 'timeout' segundos.

        Descarta la basura que entra con el bus en reposo (bytes 0x00 de "break" o
        ruido) buscando la trama dentro de todo lo recibido. Devuelve None si no llega.
        """
        deadline = time.monotonic() + self.timeout
        buffer = bytearray()
        while time.monotonic() < deadline:
            waiting = self.serial.in_waiting
            if not waiting:
                time.sleep(0.002)
                continue
            buffer += self.serial.read(waiting)
            for i in range(len(buffer) - length + 1):
                frame = buffer[i:i + length]
                if frame[0] == 0xFF and (sum(frame[1:length - 1]) & 0xFF) == frame[length - 1]:
                    return bytes(frame)
        return None

    def close(self):
        try:
            # Antes de cerrar: pin en reposo, esperar a que la línea RX lleve un
            # rato en reposo y vaciar la entrada. Así la UART no se cierra con un
            # "break" pendiente de una escucha sin respuesta (posible causa del -110
            # al reabrir el puerto).
            self.pin.set(PIN_IDLE)
            time.sleep(CLOSE_SETTLE)
            self.serial.reset_input_buffer()
            if CLOSE_BAUD:
                self.serial.baudrate = CLOSE_BAUD  # dejar la UART "rápida" para la próxima apertura
            self.serial.close()
        finally:
            self.pin.close()
