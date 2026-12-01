"""Librería de alto nivel para controlar el rotor Pelco-D.

- Rotor:        acceso directo al rotor (síncrono, en el proceso actual).
- RotorProcess: el rotor en su propio proceso, atendiendo peticiones bajo demanda.

Uso como script:  python src/rotor.py
"""

import multiprocessing as mp
import queue

import config
import pelcod


class Rotor:
    def __init__(self, address=config.ADDRESS, port=None, retries=config.RETRIES):
        self.address = address
        self.retries = retries
        self.port = port if port is not None else config.RS485Port()

    def _query_raw(self, frame, response_cmd):
        """Envía una consulta y devuelve el valor bruto (16 bits) de la respuesta."""
        error = None
        for _ in range(1 + self.retries):
            response = self.port.exchange(frame, pelcod.FRAME_LEN)
            if response is None:
                error = TimeoutError("el rotor no ha respondido")
                continue
            try:
                return pelcod.parse_position(response, response_cmd, self.address)
            except ValueError as exc:
                error = exc
        raise error

    def get_pan_raw(self):
        return self._query_raw(pelcod.query_pan(self.address), pelcod.RESPONSE_PAN)

    def get_tilt_raw(self):
        return self._query_raw(pelcod.query_tilt(self.address), pelcod.RESPONSE_TILT)

    def _query(self, frame, response_cmd):
        return self._query_raw(frame, response_cmd) / 100.0

    def get_pan(self):
        """Posición de pan en grados."""
        return self._query(pelcod.query_pan(self.address), pelcod.RESPONSE_PAN)

    def get_tilt(self):
        """Posición de tilt en grados (valor tal cual lo da el rotor)."""
        return self._query(pelcod.query_tilt(self.address), pelcod.RESPONSE_TILT)

    def get_position(self):
        """Devuelve (pan, tilt) en grados."""
        return self.get_pan(), self.get_tilt()

    def close(self):
        self.port.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class RotorProcess(mp.Process):
    """Rotor en un proceso propio. Es el único que abre el puerto serie y el pin.

    El proceso principal llama a get_position(), que envía la petición por una
    cola y espera la respuesta por otra. Los errores del rotor (por ejemplo,
    TimeoutError) se relanzan en el proceso que hizo la petición.
    """

    # Métodos de Rotor que se pueden pedir desde fuera
    _ALLOWED = {"get_pan", "get_tilt", "get_position", "get_pan_raw", "get_tilt_raw"}

    def __init__(self, address=config.ADDRESS, port=config.SERIAL_PORT,
                 baudrate=config.BAUDRATE):
        super().__init__(name="rotor", daemon=True)
        self._address = address
        self._port = port
        self._baudrate = baudrate
        self._requests = mp.Queue()
        self._responses = mp.Queue()
        self._stop_event = mp.Event()
        self._lock = mp.Lock()        # una petición a la vez
        self._last_id = 0             # contador de peticiones (solo en el proceso principal)

    # --- Lado del proceso hijo --------------------------------------------
    def run(self):
        # El puerto y el pin se abren aquí, ya dentro del proceso hijo
        try:
            rotor = Rotor(self._address, config.RS485Port(self._port, self._baudrate))
        except Exception as error:
            self._responses.put((0, "error", error))
            return
        self._responses.put((0, "ready", None))

        try:
            while not self._stop_event.is_set():
                try:
                    request = self._requests.get(timeout=0.1)
                except queue.Empty:
                    continue
                if request is None:
                    break
                request_id, method = request
                try:
                    if method not in self._ALLOWED:
                        raise ValueError(f"método no permitido: {method}")
                    result = getattr(rotor, method)()
                    self._responses.put((request_id, "ok", result))
                except Exception as error:
                    self._responses.put((request_id, "error", error))
        finally:
            rotor.close()

    # --- Lado del proceso principal ---------------------------------------
    def start(self, timeout=5.0):
        """Arranca el proceso y espera a que el puerto y el pin estén abiertos."""
        super().start()
        try:
            _id, status, value = self._responses.get(timeout=timeout)
        except queue.Empty:
            self.terminate()
            raise TimeoutError("el proceso del rotor no ha arrancado a tiempo")
        if status == "error":
            self.join()
            raise value

    def _call(self, method, timeout):
        with self._lock:
            self._last_id += 1
            request_id = self._last_id
            self._requests.put((request_id, method))
            while True:
                try:
                    response_id, status, value = self._responses.get(timeout=timeout)
                except queue.Empty:
                    raise TimeoutError(f"sin respuesta del proceso del rotor a {method}")
                if response_id == request_id:  # descarta respuestas atrasadas
                    break
        if status == "error":
            raise value
        return value

    def get_pan(self, timeout=3.0):
        return self._call("get_pan", timeout)

    def get_tilt(self, timeout=3.0):
        return self._call("get_tilt", timeout)

    def get_position(self, timeout=6.0):
        """Devuelve (pan, tilt) en grados."""
        return self._call("get_position", timeout)

    def get_pan_raw(self, timeout=3.0):
        """Valor bruto de pan (16 bits, centésimas de grado), sin convertir."""
        return self._call("get_pan_raw", timeout)

    def get_tilt_raw(self, timeout=3.0):
        """Valor bruto de tilt (16 bits, centésimas de grado), sin convertir."""
        return self._call("get_tilt_raw", timeout)

    def stop(self, timeout=2.0):
        """Pide al proceso que cierre el puerto y libere el pin, y espera a que termine."""
        self._stop_event.set()
        self._requests.put(None)
        self.join(timeout)
        if self.is_alive():
            self.terminate()
            self.join()

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.stop()


if __name__ == "__main__":
    with RotorProcess() as rotor:
        pan, tilt = rotor.get_position()
        print(f"pan = {pan:.2f}°   tilt = {tilt:.2f}°")
