""" Configure the serial port and the the rx/tx control.
    ROTOR_PORT        serial port             (default /dev/ttyTHS1)
    ROTOR_BAUD        baudrate                (default 9600)
    ROTOR_ADDR        Pelco-D address         (deafult 1)
    ROTOR_GPIO_CHIP   chip GPIO               (default /dev/gpiochip0)
    ROTOR_GPIO_LINE   control pin for rx/tx   (default 112)
    ROTOR_SIM=1       virtual rotor           (debug without Jetson)
"""

import fcntl
import os
import struct
import time

import serial

# --- Serial port -----------------------------------------------------------
SERIAL_PORT = os.environ.get("ROTOR_PORT", "/dev/ttyTHS1")
BAUDRATE = int(os.environ.get("ROTOR_BAUD", "9600"))
TIMEOUT = 0.5
ADDRESS = int(os.environ.get("ROTOR_ADDR", "1"))

# --- Transceiver RS485 ---------------------------------
GPIO_CHIP = os.environ.get("ROTOR_GPIO_CHIP", "/dev/gpiochip0")
GPIO_LINE = int(os.environ.get("ROTOR_GPIO_LINE", "112"))
PIN_TX = 0  # tx
PIN_RX = 1  # rx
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
        self.pin.set(PIN_RX)
        try:
            self.serial = serial.Serial(
                port, baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=timeout,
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
