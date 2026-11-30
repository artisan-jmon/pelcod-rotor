"""Generación y lectura de tramas Pelco-D.

Trama de 7 bytes:  FF | dirección | cmd1 | cmd2 | data1 | data2 | checksum
checksum = (dirección + cmd1 + cmd2 + data1 + data2) % 256
"""

SYNC = 0xFF
FRAME_LEN = 7

# Consultas de posición y sus respuestas (comandos extendidos)
QUERY_PAN = 0x51
QUERY_TILT = 0x53
RESPONSE_PAN = 0x59
RESPONSE_TILT = 0x5B


def checksum(body):
    return sum(body) & 0xFF


def build_frame(address, cmd1, cmd2, data1=0, data2=0):
    body = [address, cmd1, cmd2, data1, data2]
    for value in body:
        if not 0 <= value <= 0xFF:
            raise ValueError(f"byte fuera de rango: {value}")
    return bytes([SYNC, *body, checksum(body)])


def query_pan(address):
    return build_frame(address, 0x00, QUERY_PAN)


def query_tilt(address):
    return build_frame(address, 0x00, QUERY_TILT)


def position_response(address, response_cmd, hundredths):
    """Respuesta de posición tal como la envía el rotor (la usa el simulador)."""
    return build_frame(address, 0x00, response_cmd, (hundredths >> 8) & 0xFF, hundredths & 0xFF)


def parse_frame(frame):
    """Valida una trama y devuelve (dirección, cmd1, cmd2, data1, data2)."""
    if len(frame) != FRAME_LEN:
        raise ValueError(f"longitud incorrecta: {len(frame)} bytes")
    if frame[0] != SYNC:
        raise ValueError(f"byte de sincronismo incorrecto: 0x{frame[0]:02X}")
    if checksum(frame[1:6]) != frame[6]:
        raise ValueError(f"checksum incorrecto en {frame.hex(' ')}")
    return tuple(frame[1:6])


def parse_position(frame, expected_cmd, address):
    """Extrae la posición (en centésimas de grado) de una respuesta 0x59 / 0x5B."""
    addr, _cmd1, cmd2, data1, data2 = parse_frame(frame)
    if addr != address:
        raise ValueError(f"respuesta de la dirección {addr}, se esperaba {address}")
    if cmd2 != expected_cmd:
        raise ValueError(f"comando 0x{cmd2:02X}, se esperaba 0x{expected_cmd:02X}")
    return (data1 << 8) | data2
