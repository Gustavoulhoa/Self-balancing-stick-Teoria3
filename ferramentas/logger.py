"""Logger da serial da haste.

Grava cada linha recebida em testes/<nome>.log (com o tempo do PC) e envia
os comandos escritos em ferramentas/cmd.txt (uma linha por comando; o
arquivo e esvaziado depois de enviar).

Uso: python logger.py COM10 250000 testes/sessao.log
Abrir a porta reinicia a placa (calibracao com a haste DEITADA e parada).
"""
import os
import sys
import time

import serial

port, baud, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
cmd_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cmd.txt")
os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)

ser = serial.Serial(port, baud, timeout=0.05)
t0 = time.time()
buf = b""
last_cmd_check = 0.0
with open(out, "a", encoding="utf-8", newline="\n") as f:
    f.write(f"## inicio {time.strftime('%Y-%m-%d %H:%M:%S')} {port} {baud}\n")
    while True:
        data = ser.read(4096)
        if data:
            buf += data
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode("ascii", "replace").rstrip("\r")
                f.write(f"{time.time() - t0:.3f}\t{line}\n")
                if line.startswith("#"):
                    print(line, flush=True)
            f.flush()
        now = time.time()
        if now - last_cmd_check > 0.1:
            last_cmd_check = now
            if os.path.exists(cmd_file) and os.path.getsize(cmd_file) > 0:
                with open(cmd_file, "r+", encoding="utf-8") as cf:
                    cmds = [c.strip() for c in cf.read().splitlines() if c.strip()]
                    cf.seek(0)
                    cf.truncate()
                for c in cmds:
                    ser.write((c + "\n").encode())
                    f.write(f"{now - t0:.3f}\t> {c}\n")
                    print("> " + c, flush=True)
                    time.sleep(0.15)
