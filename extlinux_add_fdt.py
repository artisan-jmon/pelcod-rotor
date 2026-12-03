"""Añade un DTB propio a la entrada "primary" de extlinux.conf, conservando la original.

- Hace copia de seguridad: extlinux.conf.bak (solo si no existe ya).
- En "primary" añade "FDT <dtb>" debajo de INITRD.
- Crea una entrada "original" idéntica a la de antes, sin FDT, como respaldo.
- No hace nada si el fichero ya contiene ese DTB.

Uso (en la Jetson):
    sudo python3 scripts/extlinux_add_fdt.py --dry-run     # muestra el resultado sin escribir
    sudo python3 scripts/extlinux_add_fdt.py               # aplica el cambio
    sudo python3 scripts/extlinux_add_fdt.py --restore     # vuelve a la copia de seguridad
"""

import argparse
import os
import shutil
import sys

DEFAULT_CONF = "/boot/extlinux/extlinux.conf"
DEFAULT_DTB = "/boot/dtb/recomputer-uarta-pio.dtb"


def modify(text, dtb):
    lines = text.split("\n")
    try:
        start = lines.index("LABEL primary")
    except ValueError:
        sys.exit("No se encuentra la línea 'LABEL primary'; no se cambia nada.")
    end = start + 1
    while end < len(lines) and lines[end].strip():
        end += 1
    block = lines[start:end]
    if any(line.strip().startswith("FDT") for line in block):
        sys.exit("La entrada 'primary' ya tiene una línea FDT; revísalo a mano.")
    if not any(line.strip().startswith("INITRD") for line in block):
        sys.exit("La entrada 'primary' no tiene línea INITRD; revísalo a mano.")

    new = []
    for line in block:
        new.append(line)
        if line.strip().startswith("INITRD"):
            new.append(f"      FDT {dtb}")
    original = ["LABEL original", "      MENU LABEL original kernel (DTB por defecto)"] + block[2:]
    lines[start:end] = new + [""] + original
    return "\n".join(lines)


def main():
    p = argparse.ArgumentParser(description="Añade un DTB propio a extlinux.conf")
    p.add_argument("--conf", default=DEFAULT_CONF)
    p.add_argument("--dtb", default=DEFAULT_DTB)
    p.add_argument("--dry-run", action="store_true", help="mostrar el resultado sin escribir")
    p.add_argument("--restore", action="store_true", help="restaurar la copia de seguridad")
    args = p.parse_args()
    backup = args.conf + ".bak"

    if args.restore:
        if not os.path.exists(backup):
            sys.exit(f"No existe {backup}.")
        shutil.copy2(backup, args.conf)
        print(f"Restaurado {args.conf} desde {backup}. Reinicia para aplicarlo.")
        return

    text = open(args.conf).read()
    if args.dtb in text:
        sys.exit("Ya estaba modificado; no se cambia nada.")
    if not args.dry_run and not os.path.exists(args.dtb):
        sys.exit(f"No existe {args.dtb}; cópialo antes a /boot/dtb/.")

    result = modify(text, args.dtb)
    if args.dry_run:
        print(result)
        print("\n(--dry-run: no se ha escrito nada)")
        return

    if not os.path.exists(backup):
        shutil.copy2(args.conf, backup)
        print(f"Copia de seguridad: {backup}")
    with open(args.conf, "w") as f:
        f.write(result)
    print(f"{args.conf} modificado. Revísalo con 'cat' antes de reiniciar:\n")
    print(result)


if __name__ == "__main__":
    main()
