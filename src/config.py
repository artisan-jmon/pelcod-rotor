"""Configuración del puerto serie y control del pin de dirección del RS485.

Todos los valores se pueden sobreescribir con variables de entorno:
    ROTOR_PORT        puerto serie            (por defecto /dev/ttyTHS1)
    ROTOR_BAUD        baudios                 (por defecto 2400)
    ROTOR_ADDR        dirección Pelco-D       (por defecto 1)
    ROTOR_GPIO_CHIP   chip GPIO               (por defecto /dev/gpiochip0)
    ROTOR_GPIO_LINE   línea del pin dirección (por defecto 112)
    ROTOR_SIM=1       usar un pin simulado (para depurar sin el Jetson)
"""

import fcntl
import os
import struct
import time

import serial

# --- Puerto serie -----------------------------------------------------------
SERIAL_PORT = os.environ.get("ROTOR_PORT", "/dev/ttyTHS1")
BAUDRATE = int(os.environ.get("ROTOR_BAUD", "2400"))
TIMEOUT = 0.5  # segundos de espera para la respuesta del rotor
ADDRESS = int(os.environ.get("ROTOR_ADDR", "1"))

# --- Pin de dirección del transceptor RS485 ---------------------------------
GPIO_CHIP = os.environ.get("ROTOR_GPIO_CHIP", "/dev/gpiochip0")
GPIO_LINE = int(os.environ.get("ROTOR_GPIO_LINE", "112"))
# Polaridad comprobada en la placa: con el pin a 1 el receptor del transceptor se
# desactiva y, si la UART se abre en ese estado, el driver falla con
# "Failed to enable FIFO mode: -110". Por eso el pin debe estar en RX (0)
# siempre que se abra el puerto.
PIN_TX = 1  # transmitir
PIN_RX = 0  # recibir
SIMULATED_PIN = os.environ.get("ROTOR_SIM") == "1"

# ioctl de la interfaz GPIO v1 del kernel (linux/gpio.h)
_GPIO_GET_LINEHANDLE_IOCTL = 0xC16CB403          # _IOWR(0xB4, 0x03, gpiohandle_request)
_GPIOHANDLE_SET_LINE_VALUES_IOCTL = 0xC040B409   # _IOWR(0xB4, 0x09, gpiohandle_data)
_GPIOHANDLE_REQUEST_OUTPUT = 1 << 1
_HANDLE_REQUEST_FMT = "64I I 64B 32s I i"        # struct gpiohandle_request (364 bytes)
_FD_OFFSET = struct.calcsize("64I I 64B 32s I")  # posición del campo fd en la respuesta


class DirectionPin:
    """Pin de dirección controlado con ioctl sobre /dev/gpiochipN (solo librería estándar)."""

    def __init__(self, chip=GPIO_CHIP, line=GPIO_LINE, initial=PIN_RX):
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
                self.set(PIN_RX)  # dejar el transceptor en recepción al liberar el pin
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


class RS485Port:
    """Puerto serie half-duplex: gestiona el pin de dirección al enviar y recibir."""

    def __init__(self, port=SERIAL_PORT, baudrate=BAUDRATE, timeout=TIMEOUT, pin=None):
        self.pin = pin if pin is not None else (
            SimulatedPin() if SIMULATED_PIN else DirectionPin()
        )
        # El pin se fija en RX ANTES de abrir el puerto: el driver inicializa la
        # UART al abrirlo y falla si en ese momento el transceptor está en TX.
        self.pin.set(PIN_RX)
        try:
            self.serial = serial.Serial(
                port, baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=timeout,
                write_timeout=1.0,
            )
        except Exception:
            self.pin.close()
            raise

    def send(self, frame):
        """Pone el pin en TX, envía la trama, espera a que salga entera y vuelve a RX."""
        self.serial.reset_input_buffer()
        self.pin.set(PIN_TX)
        try:
            self.serial.write(frame)
            self.serial.flush()  # tcdrain: espera a que salga el último byte
        finally:
            self.pin.set(PIN_RX)

    def read_frame(self, length=7):
        """Lee una trama que empiece por 0xFF. Devuelve None si vence el timeout."""
        while True:
            byte = self.serial.read(1)
            if not byte:
                return None
            if byte[0] == 0xFF:
                break
        rest = self.serial.read(length - 1)
        if len(rest) < length - 1:
            return None
        return byte + rest

    def close(self):
        try:
            self.serial.close()
        finally:
            self.pin.close()
