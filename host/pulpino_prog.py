#!/usr/bin/env python3
"""
pulpino_prog.py - SPI programmer for PULPino-Klessydra via Arduino (Due / Uno / Nano).

Loads an `spi_stim.txt` file (containing lines in the format "AAAAAAAA_DDDDDDDD")
into the PULPino memory using an Arduino (running the `firmware/pulpino_spi_prog`
firmware). The process follows the same sequence as the Raspberry Pi-based
program (`spiload/main.c`):

reset -> clear memory -> load (with verification) -> reset -> fetch_en
-> (optional) wait for EOC (End of Computation) and read from the PULPino UART

Usage:
python pulpino_prog.py                          # graphical interface
python pulpino_prog.py -p COM5 spi_stim.txt     # command line (Windows)
python pulpino_prog.py -p /dev/ttyACM0 spi_stim.txt --uart due
python pulpino_prog.py -p COM13 spi_stim.txt --uart COM6 --uart-baud 1250000

Requirements: pyserial (`pip install pyserial`)
"""
import argparse
import codecs
import sys
import threading
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    sys.exit("Manca pyserial: installalo con  pip install pyserial")

# --------------------------------------------------------------------------
# Protocollo (deve coincidere con il firmware Arduino)
# --------------------------------------------------------------------------
SYNC_REQ = 0xA5
SYNC_RSP = 0x5A

CMD_PING, CMD_WRITE, CMD_READ, CMD_FILL = 0x01, 0x02, 0x03, 0x04
CMD_CTRL, CMD_CLOCK, CMD_STATUS, CMD_CONFIG = 0x05, 0x06, 0x07, 0x08
CMD_UART_CFG, CMD_UART_READ = 0x09, 0x0A

ST_OK, ST_ERR_CHK, ST_ERR_CMD, ST_ERR_LEN, ST_VERIFY_FAIL, ST_ERR_ARG = range(6)
STATUS_NAMES = {
    ST_OK: "OK", ST_ERR_CHK: "checksum errato", ST_ERR_CMD: "comando sconosciuto",
    ST_ERR_LEN: "lunghezza non valida", ST_VERIFY_FAIL: "verifica fallita",
    ST_ERR_ARG: "argomento non valido",
}

MAX_DATA = 256                  # byte per blocco (limite RAM dell'Uno)
FILL_CHUNK_WORDS = 1024         # parole azzerate per singolo comando FILL
DEFAULT_BAUD = 115200
UART_BAUD = 1_250_000           # default UART di Klessydra (dipende dalla libreria)
ARDUINO_CLK_HZ = 16_000_000

# Regioni azzerate prima del caricamento (come clear_memory() in main.c):
# 16384 parole da 0x00000000 e 16384 parole da 0x00010000
DEFAULT_CLEAR = "0x00000000:0x10000,0x00010000:0x10000"


class ProgError(Exception):
    pass


# --------------------------------------------------------------------------
# File spi_stim
# --------------------------------------------------------------------------
def parse_stim(path):
    """Ritorna una lista di (indirizzo, parola) dal file spi_stim.txt."""
    entries = []
    with open(path, "r") as f:
        for n, line in enumerate(f, 1):
            s = line.strip()
            if not s or s.startswith(("#", "//")):
                continue
            try:
                a, d = s.split("_")
                entries.append((int(a, 16), int(d, 16)))
            except ValueError:
                raise ProgError(f"{path}:{n}: riga non valida: {s!r}")
    if not entries:
        raise ProgError("Nessuna voce trovata nel file")
    return entries


def build_blocks(entries, max_bytes=MAX_DATA):
    """Raggruppa indirizzi consecutivi in blocchi (addr, bytes big-endian).

    Il byte order e' quello di main.c: la parola 0x2080006F viene trasmessa
    come 20 80 00 6F (bswap_32 + memoria little-endian del Raspberry).
    """
    blocks = []
    cur_addr, cur = None, bytearray()
    for a, d in entries:
        if cur and a == cur_addr + len(cur) and len(cur) + 4 <= max_bytes:
            cur += d.to_bytes(4, "big")
        else:
            if cur:
                blocks.append((cur_addr, bytes(cur)))
            cur_addr, cur = a, bytearray(d.to_bytes(4, "big"))
    if cur:
        blocks.append((cur_addr, bytes(cur)))
    return blocks


def parse_regions(text):
    """'0x0:0x10000,0x10000:0x10000' -> [(addr, nbytes), ...]"""
    regions = []
    for part in filter(None, (p.strip() for p in text.split(","))):
        a, n = part.split(":")
        regions.append((int(a, 0), int(n, 0)))
    return regions


# --------------------------------------------------------------------------
# Comunicazione con l'Arduino
# --------------------------------------------------------------------------
class Programmer:
    def __init__(self, port, baud=DEFAULT_BAUD, ser=None):
        self.spi_hz = 500_000
        self.lock = threading.RLock()  # programmazione e console condividono la porta
        if ser is not None:            # usato dai test (porta simulata)
            self.ser = ser
        else:
            # DTR/RTS spenti: aprire la porta non riavvia la scheda, quindi un
            # PULPino gia' avviato continua a girare.
            self.ser = serial.Serial(None, baud, timeout=0.2, write_timeout=2)
            self.ser.port = port
            self.ser.dtr = False
            self.ser.rts = False
            self.ser.open()
        try:
            self.ser.reset_input_buffer()
            try:
                self.version = self._connect(2)
            except ProgError:
                if ser is not None:
                    raise
                # nessuna risposta: riavvia la scheda con un impulso su DTR
                self.ser.dtr = True
                time.sleep(2.0)        # attesa bootloader
                self.version = self._connect()
        except BaseException:
            self.close()               # non lasciare la porta occupata
            raise

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    # ---- livello pacchetto ------------------------------------------------
    def _read_exact(self, n, deadline):
        data = bytearray()
        while len(data) < n:
            if time.monotonic() > deadline:
                raise ProgError("Timeout: nessuna risposta dall'Arduino")
            data += self.ser.read(n - len(data))
        return bytes(data)

    def _xfer(self, cmd, payload=b"", timeout=2.0):
        with self.lock:
            return self._xfer_locked(cmd, payload, timeout)

    def _xfer_locked(self, cmd, payload, timeout):
        n = len(payload)
        chk = cmd ^ (n & 0xFF) ^ (n >> 8)
        for b in payload:
            chk ^= b
        self.ser.reset_input_buffer()
        self.ser.write(bytes([SYNC_REQ, cmd, n & 0xFF, n >> 8]) + payload + bytes([chk]))

        deadline = time.monotonic() + timeout
        while True:
            if self._read_exact(1, deadline)[0] == SYNC_RSP:
                break
        status, lo, hi = self._read_exact(3, deadline)
        data = self._read_exact(lo | (hi << 8), deadline)
        rchk = self._read_exact(1, deadline)[0]
        c = status ^ lo ^ hi
        for b in data:
            c ^= b
        if c != rchk:
            raise ProgError("Checksum della risposta errato")
        return status, data

    def _cmd(self, cmd, payload=b"", timeout=2.0):
        status, data = self._xfer(cmd, payload, timeout)
        if status != ST_OK:
            raise ProgError(f"Comando 0x{cmd:02X}: {STATUS_NAMES.get(status, status)}")
        return data

    def _connect(self, tries=5):
        last = None
        for _ in range(tries):
            try:
                return self._cmd(CMD_PING, timeout=0.6).decode(errors="replace")
            except ProgError as e:
                last = e
                time.sleep(0.3)
        raise ProgError(f"Arduino non risponde (firmware caricato?): {last}")

    def _spi_time(self, nbytes):
        """Tempo stimato (s) per trasferire nbytes su SPI, con margine."""
        return 1.0 + nbytes * 8 / self.spi_hz * 4

    # ---- comandi ------------------------------------------------------------
    def config(self, spi_hz=500_000, mode=0, pad=12):
        self._cmd(CMD_CONFIG, spi_hz.to_bytes(4, "big") + bytes([mode, pad]))
        self.spi_hz = spi_hz

    def ctrl(self, fetch_en, rst_n):
        self._cmd(CMD_CTRL, bytes([(1 if fetch_en else 0) | (2 if rst_n else 0)]))

    def clock(self, freq_hz):
        """Clock su D9. freq_hz=0 lo spegne. Ritorna la frequenza reale."""
        if not freq_hz:
            self._cmd(CMD_CLOCK, bytes([0, 0, 0]))
            return 0
        ocr = max(0, min(0xFFFF, round(ARDUINO_CLK_HZ / (2 * freq_hz)) - 1))
        self._cmd(CMD_CLOCK, bytes([1]) + ocr.to_bytes(2, "big"))
        return ARDUINO_CLK_HZ / (2 * (ocr + 1))

    def status(self):
        st = self._cmd(CMD_STATUS)[0]
        return {"eoc": bool(st & 1), "fetch_en": bool(st & 2), "rst_n": bool(st & 4)}

    def write(self, addr, data, verify=True):
        """Ritorna None se ok, altrimenti (idx, atteso, letto, n_errori)."""
        if not 0 < len(data) <= MAX_DATA:
            raise ProgError("Blocco di dimensione non valida")
        payload = addr.to_bytes(4, "big") + bytes([1 if verify else 0]) + data
        status, resp = self._xfer(CMD_WRITE, payload, self._spi_time(2 * len(data) + 40))
        if status == ST_OK:
            return None
        if status == ST_VERIFY_FAIL:
            return (resp[0] << 8 | resp[1], resp[2], resp[3], resp[4] << 8 | resp[5])
        raise ProgError(f"WRITE: {STATUS_NAMES.get(status, status)}")

    def read(self, addr, n):
        out = bytearray()
        while n > 0:
            k = min(n, MAX_DATA)
            out += self._cmd(CMD_READ, addr.to_bytes(4, "big") + k.to_bytes(2, "big"),
                             self._spi_time(k + 20))
            addr += k
            n -= k
        return bytes(out)

    def fill_zero(self, addr, nwords):
        self._cmd(CMD_FILL, addr.to_bytes(4, "big") + nwords.to_bytes(4, "big"),
                  self._spi_time(nwords * 4 * 1.1 + 64))

    def uart_open(self, baud, parity="N", stop=1):
        """Apre la UART di PULPino sul Due (D19). Ritorna il baud reale."""
        status, data = self._xfer(CMD_UART_CFG, baud.to_bytes(4, "big")
                                  + bytes(["NEO".index(parity), stop]))
        if status == ST_ERR_CMD:
            raise ProgError("Questo firmware non legge la UART: serve un Arduino Due "
                            "con il firmware 1.1 o successivo")
        if status != ST_OK:
            raise ProgError(f"UART: {STATUS_NAMES.get(status, status)}")
        return int.from_bytes(data, "big")

    def uart_close(self):
        self._cmd(CMD_UART_CFG, bytes(6))

    def uart_read(self):
        """Ritorna (dati, byte persi dall'ultima lettura)."""
        data = self._cmd(CMD_UART_READ)
        return data[4:], int.from_bytes(data[:4], "big")


# --------------------------------------------------------------------------
# Console UART di PULPino: letta dal Due (D19) o da una COM esterna (es. FTDI)
# --------------------------------------------------------------------------
class DueUart:
    def __init__(self, prog, baud, parity="N", stop=1):
        self.prog = prog
        real = prog.uart_open(baud, parity, stop)
        self.info = f"Due, pin D19, {baud} baud (reale {real}) 8{parity}{stop}"

    def read(self):
        data, lost = self.prog.uart_read()
        if lost:
            data += f"\n[persi {lost} byte: uscita troppo veloce]\n".encode()
        if not data:
            time.sleep(0.02)
        return data

    def close(self):
        self.prog.uart_close()


class ComUart:
    def __init__(self, port, baud, parity="N", stop=1):
        self.ser = serial.Serial(port, baud, parity=parity, stopbits=stop, timeout=0.05)
        self.info = f"{port}, {baud} baud 8{parity}{stop}"

    def read(self):
        return self.ser.read(max(1, self.ser.in_waiting))

    def close(self):
        self.ser.close()


class Monitor(threading.Thread):
    """Legge una sorgente UART in background e passa il testo a on_text."""

    def __init__(self, source, on_text, on_error=lambda msg: None):
        super().__init__(daemon=True)
        self.source, self.on_text, self.on_error = source, on_text, on_error
        self._stop_evt = threading.Event()
        self.start()

    def run(self):
        dec = codecs.getincrementaldecoder("utf-8")("replace")
        try:
            while not self._stop_evt.is_set():
                text = dec.decode(self.source.read()).replace("\r", "").replace("\0", "")
                if text:
                    self.on_text(text)
        except Exception as e:
            self.on_error(str(e))
        finally:
            try:
                self.source.close()
            except Exception:
                pass

    def stop(self):
        self._stop_evt.set()
        self.join(timeout=3)


# --------------------------------------------------------------------------
# Sequenza di programmazione
# --------------------------------------------------------------------------
def final_check(prog, blocks, log, progress=lambda frac: None, max_passes=4):
    """Rilegge tutto il programma e riscrive i blocchi rovinati.

    Trova cio' che la verifica blocco per blocco non vede: una scrittura con
    l'indirizzo disturbato che finisce sopra un blocco gia' verificato.
    """
    for n in range(1, max_passes + 1):
        repaired = 0
        for i, (addr, data) in enumerate(blocks):
            # La seconda lettura distingue un disturbo in lettura da un dato rovinato
            if prog.read(addr, len(data)) != data and prog.read(addr, len(data)) != data:
                log(f"  Verifica finale: blocco 0x{addr:08X} rovinato, lo riscrivo")
                prog.write(addr, data, verify=False)
                repaired += 1
            progress((i + 1) / len(blocks))
        # Riscrivere un blocco azzera i byte di padding successivi: dopo una
        # riparazione serve un'altra passata completa, finche' e' tutto pulito.
        if not repaired:
            log("Verifica finale: tutto il programma è corretto")
            return
        log(f"Verifica finale: {repaired} blocchi riscritti, ricontrollo tutto")
    raise ProgError("Verifica finale fallita: la memoria continua a risultare diversa dal file. "
                    "PULPino non è stato avviato; controlla i collegamenti SPI")


def program(prog, stim_path, *, clear="", verify=True, timeout=0,
            spi_hz=500_000, spi_mode=0, pad=12, clk_hz=0,
            log=print, progress=lambda frac: None, retries=2):
    entries = parse_stim(stim_path)
    blocks = build_blocks(entries)
    total = sum(len(d) for _, d in blocks)
    log(f"File: {stim_path}  ({len(entries)} parole, {len(blocks)} blocchi)")

    prog.config(spi_hz, spi_mode, pad)
    if clk_hz:
        log(f"Clock su D9: {prog.clock(clk_hz) / 1e6:.3f} MHz")
    else:
        prog.clock(0)

    # reset del dispositivo
    prog.ctrl(0, 0)
    time.sleep(0.5)
    prog.ctrl(0, 1)
    log("Dispositivo resettato")

    # pulizia memoria
    regions = parse_regions(clear) if clear else []
    if regions:
        clear_total = sum(n for _, n in regions)
        done = 0
        for addr, nbytes in regions:
            log(f"Azzero 0x{addr:08X} .. 0x{addr + nbytes - 1:08X}")
            nwords = (nbytes + 3) // 4
            while nwords:
                k = min(nwords, FILL_CHUNK_WORDS)
                prog.fill_zero(addr, k)
                addr += 4 * k
                nwords -= k
                done += 4 * k
                progress(0.3 * done / clear_total)
    base = 0.3 if regions else 0.0
    load_end = 0.75 if verify else 1.0     # il resto e' la verifica finale

    # caricamento
    t0 = time.monotonic()
    sent = 0
    errors = 0
    for addr, data in blocks:
        for attempt in range(retries + 1):
            res = prog.write(addr, data, verify)
            if res is None:
                break
            idx, exp, got, nerr = res
            log(f"  Verifica fallita blocco 0x{addr:08X} (tentativo {attempt + 1}): "
                f"{nerr} byte errati, primo a 0x{addr + idx:08X} atteso {exp:02X} letto {got:02X}")
        else:
            errors += 1
        sent += len(data)
        progress(base + (load_end - base) * sent / total)
    dt = time.monotonic() - t0
    log(f"Caricati {total} byte in {dt:.1f} s" + (" (verificati)" if verify else ""))
    if errors:
        raise ProgError(f"{errors} blocchi non verificati correttamente")
    if verify:
        final_check(prog, blocks, log, lambda f: progress(load_end + (1 - load_end) * f))

    # avvio
    log("Avvio del dispositivo")
    prog.ctrl(0, 0)
    time.sleep(0.5)
    prog.ctrl(0, 1)
    prog.ctrl(1, 1)

    if timeout > 0:
        log("Attendo EOC...")
        t0 = time.monotonic()
        eoc = False
        while time.monotonic() - t0 < timeout:
            if prog.status()["eoc"]:
                eoc = True
                break
            time.sleep(0.01)
        log(("EOC ricevuto" if eoc else "Timeout raggiunto") +
            f" dopo {time.monotonic() - t0:.2f} s")
    log("Fatto.")


# --------------------------------------------------------------------------
# Interfaccia grafica minimal (tkinter)
# --------------------------------------------------------------------------
def run_gui(args):
    import queue
    import tkinter as tk
    from tkinter import ttk, filedialog, scrolledtext

    NONE, DUE = "(nessuna)", "Due (pin D19)"
    MAX_LINES = 5000
    root = tk.Tk()
    root.title("PULPino-Klessydra SPI Programmer")
    root.minsize(620, 640)
    q = queue.Queue()

    def ports():
        return [p.device for p in serial.tools.list_ports.comports()]

    frm = ttk.Frame(root, padding=8)
    frm.pack(fill="both", expand=True)
    frm.columnconfigure(1, weight=1)

    port_var = tk.StringVar(value=args.port or "")
    file_var = tk.StringVar(value=args.stim or "")
    uart_var = tk.StringVar(value=DUE if (args.uart or "").lower() == "due" else args.uart or NONE)
    ubaud_var = tk.StringVar(value=str(args.uart_baud))
    upar_var = tk.StringVar(value=args.uart_parity)
    ustop_var = tk.StringVar(value=str(args.uart_stop))
    clear_var = tk.BooleanVar(value=not args.no_clear)
    verify_var = tk.BooleanVar(value=not args.no_verify)
    clk_var = tk.BooleanVar(value=args.clk_hz > 0)
    tmo_var = tk.StringVar(value=str(args.timeout))

    ttk.Label(frm, text="Arduino:").grid(row=0, column=0, sticky="w")
    port_cb = ttk.Combobox(frm, textvariable=port_var, values=ports())
    port_cb.grid(row=0, column=1, sticky="ew", padx=4)

    ttk.Label(frm, text="File:").grid(row=1, column=0, sticky="w")
    ttk.Entry(frm, textvariable=file_var).grid(row=1, column=1, sticky="ew", padx=4)

    def browse():
        p = filedialog.askopenfilename(title="Seleziona spi_stim.txt",
                                       filetypes=[("SPI stim", "*.txt"), ("Tutti", "*.*")])
        if p:
            file_var.set(p)
    ttk.Button(frm, text="Sfoglia...", command=browse).grid(row=1, column=2)

    def refresh():
        port_cb["values"] = ports()
        uart_cb["values"] = [NONE, DUE] + ports()
    ttk.Button(frm, text="Aggiorna porte", command=refresh).grid(row=0, column=2)

    opts = ttk.Frame(frm)
    opts.grid(row=3, column=0, columnspan=3, sticky="w", pady=4)
    ttk.Checkbutton(opts, text="Pulisci memoria", variable=clear_var).pack(side="left")
    ttk.Checkbutton(opts, text="Verifica", variable=verify_var).pack(side="left", padx=8)
    ttk.Checkbutton(opts, text=f"Clock D9 ({(args.clk_hz or 4_000_000) / 1e6:g} MHz)",
                    variable=clk_var).pack(side="left")
    ttk.Label(opts, text="   Timeout EOC [s]:").pack(side="left")
    ttk.Entry(opts, textvariable=tmo_var, width=5).pack(side="left")

    btn = ttk.Button(frm, text="Programma")
    btn.grid(row=4, column=0, columnspan=3, sticky="ew", pady=4)
    bar = ttk.Progressbar(frm, maximum=1.0)
    bar.grid(row=5, column=0, columnspan=3, sticky="ew")
    logbox = scrolledtext.ScrolledText(frm, height=10, font=("Courier", 9))
    logbox.grid(row=6, column=0, columnspan=3, sticky="nsew", pady=(6, 0))
    frm.rowconfigure(6, weight=1)

    # ---- sezione UART di PULPino
    uf = ttk.LabelFrame(frm, text="UART PULPino", padding=6)
    uf.grid(row=7, column=0, columnspan=3, sticky="nsew", pady=(8, 0))
    frm.rowconfigure(7, weight=2)
    uf.columnconfigure(0, weight=1)
    uf.rowconfigure(1, weight=1)
    ubar = ttk.Frame(uf)
    ubar.grid(row=0, column=0, sticky="ew", pady=(0, 4))
    uart_cb = ttk.Combobox(ubar, textvariable=uart_var, values=[NONE, DUE] + ports(), width=15)
    uart_cb.pack(side="left")
    ttk.Label(ubar, text="Baud:").pack(side="left", padx=(8, 2))
    baud_cb = ttk.Combobox(ubar, textvariable=ubaud_var, width=9, values=[
        "1250000", "1000000", "625000", "312500", "156250", "115200", "57600", "38400", "9600"])
    baud_cb.pack(side="left")
    ttk.Label(ubar, text="Parità:").pack(side="left", padx=(8, 2))
    par_cb = ttk.Combobox(ubar, textvariable=upar_var, values=["N", "E", "O"], width=2,
                          state="readonly")
    par_cb.pack(side="left")
    ttk.Label(ubar, text="Stop:").pack(side="left", padx=(8, 2))
    stop_cb = ttk.Combobox(ubar, textvariable=ustop_var, values=["1", "2"], width=2,
                           state="readonly")
    stop_cb.pack(side="left")
    ubtn = ttk.Button(ubar, text="Apri")
    ubtn.pack(side="left", padx=(8, 0))
    uartbox = scrolledtext.ScrolledText(uf, height=12, font=("Courier", 9))
    uartbox.grid(row=1, column=0, sticky="nsew")
    ttk.Button(ubar, text="Pulisci",
               command=lambda: uartbox.delete("1.0", "end")).pack(side="left", padx=4)

    # Stato usato solo dai thread di lavoro: i pulsanti sono disabilitati mentre
    # uno e' attivo, quindi ce n'e' al massimo uno alla volta.
    st = {"prog": None, "port": None, "mon": None, "cfg": None}
    ui = {"busy": False, "open": False}

    def log(m):
        q.put(("log", m))

    def get_prog(port):
        if st["prog"] and st["port"] == port:
            return st["prog"]
        if st["prog"]:                 # altra porta (console Due gia' chiusa)
            st["prog"].close()
            st["prog"] = None
        log(f"Connessione a {port}...")
        st["prog"], st["port"] = Programmer(port, args.baud), port
        log(f"Firmware: {st['prog'].version}")
        return st["prog"]

    def release_prog():
        """Libera la COM dell'Arduino, a meno che non serva alla console."""
        mon = st["mon"]
        if st["prog"] and not (mon and mon.is_alive() and isinstance(mon.source, DueUart)):
            st["prog"].close()
            st["prog"] = None

    def open_uart(cfg):
        """cfg = (sorgente, baud, parita', stop, porta Arduino)"""
        mon = st["mon"]
        if mon and mon.is_alive() and st["cfg"] == cfg:
            return
        close_uart()
        src, baud, par, stop, port = cfg
        source = (DueUart(get_prog(port), baud, par, stop) if src == DUE
                  else ComUart(src, baud, par, stop))
        st["cfg"] = cfg
        st["mon"] = Monitor(source, lambda t: q.put(("uart", t)),
                            lambda e: log(f"ERRORE UART: {e}"))
        log(f"UART aperta: {source.info}")

    def close_uart():
        if st["mon"]:
            st["mon"].stop()
            st["mon"] = None
            log("UART chiusa")
        release_prog()

    def run_bg(fn):
        ui["busy"] = True
        btn.state(["disabled"])
        ubtn.state(["disabled"])

        def body():
            try:
                fn()
            except Exception as e:
                log(f"ERRORE: {e}")
            finally:
                release_prog()
                q.put(("done", None))
        threading.Thread(target=body, daemon=True).start()

    def uart_cfg():
        """Legge i campi della sezione UART; None se nessuna sorgente."""
        src = uart_var.get()
        if src in ("", NONE):
            return None
        try:
            baud = int(ubaud_var.get())
        except ValueError:
            baud = 0
        if not 0 < baud < 2 ** 32:
            raise ProgError("Baud della UART non valido")
        if src == DUE and not port_var.get():
            raise ProgError("Seleziona la porta dell'Arduino")
        if src == port_var.get():
            raise ProgError(f"{src} è la porta dell'Arduino: per leggere dal Due scegli '{DUE}'")
        return src, baud, upar_var.get(), int(ustop_var.get()), port_var.get()

    def toggle_uart():
        if st["mon"] and st["mon"].is_alive():
            run_bg(close_uart)
            return
        try:
            cfg = uart_cfg()
            if cfg is None:
                raise ProgError("Scegli la sorgente della UART")
        except ProgError as e:
            log(f"ERRORE: {e}")
            return
        run_bg(lambda: open_uart(cfg))
    ubtn["command"] = toggle_uart

    def start():
        logbox.delete("1.0", "end")
        try:
            if not port_var.get() or not file_var.get():
                raise ProgError("Seleziona porta Arduino e file")
            try:
                tmo = int(tmo_var.get() or 0)
            except ValueError:
                raise ProgError("Timeout non valido")
            cfg = uart_cfg()
        except ProgError as e:
            log(f"ERRORE: {e}")
            return
        bar["value"] = 0
        port, stim = port_var.get(), file_var.get()
        kw = dict(clear=args.clear if clear_var.get() else "", verify=verify_var.get(),
                  timeout=tmo, spi_hz=args.spi_hz, spi_mode=args.spi_mode, pad=args.pad,
                  clk_hz=(args.clk_hz or 4_000_000) if clk_var.get() else 0)

        def job():
            if cfg:                    # aperta prima dell'avvio: non si perde nulla
                try:
                    open_uart(cfg)
                except Exception as e:
                    log(f"ERRORE UART (continuo senza console): {e}")
            prog = get_prog(port)
            program(prog, stim, log=log, progress=lambda f: q.put(("prog", f)), **kw)
        run_bg(job)
    btn["command"] = start

    def append(box, text):
        follow = box.yview()[1] >= 0.999       # non spostare la vista se si sta scorrendo
        box.insert("end", text)
        extra = int(box.index("end-1c").split(".")[0]) - MAX_LINES
        if extra > 0:
            box.delete("1.0", f"{extra + 1}.0")
        if follow:
            box.see("end")

    def poll():
        uart = []
        for _ in range(2000):
            try:
                kind, val = q.get_nowait()
            except queue.Empty:
                break
            if kind == "uart":
                uart.append(val)
            elif kind == "log":
                append(logbox, val + "\n")
            elif kind == "prog":
                bar["value"] = val
            else:
                ui["busy"] = False
                btn.state(["!disabled"])
                ubtn.state(["!disabled"])
        if uart:
            append(uartbox, "".join(uart))
        is_open = bool(st["mon"] and st["mon"].is_alive())
        if is_open != ui["open"]:
            ui["open"] = is_open
            ubtn["text"] = "Chiudi" if is_open else "Apri"
            for w, normal in ((uart_cb, "normal"), (baud_cb, "normal"),
                              (par_cb, "readonly"), (stop_cb, "readonly"), (port_cb, "normal")):
                w["state"] = "disabled" if is_open else normal
        if st["mon"] and not is_open and not ui["busy"]:
            run_bg(close_uart)         # lettura interrotta da un errore: libera le porte
        root.after(50, poll)
    poll()
    root.mainloop()


# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="Programmatore SPI PULPino-Klessydra via Arduino")
    ap.add_argument("stim", nargs="?", help="file spi_stim.txt (senza -> GUI)")
    ap.add_argument("-p", "--port", help="porta seriale dell'Arduino (es. COM5, /dev/ttyACM0)")
    ap.add_argument("-t", "--timeout", type=int, default=0,
                    help="secondi di attesa EOC dopo l'avvio (0 = non attendere)")
    ap.add_argument("--uart", "--console", metavar="SORGENTE",
                    help="stampa la UART di PULPino: 'due' (pin D19) o una COM esterna (es. COM6). "
                         "Senza -t continua fino a Ctrl+C")
    ap.add_argument("--uart-baud", type=int, default=UART_BAUD,
                    help=f"baud della UART di PULPino (default {UART_BAUD})")
    ap.add_argument("--uart-parity", type=str.upper, choices=["N", "E", "O"], default="N",
                    help="parita' (default N)")
    ap.add_argument("--uart-stop", type=int, choices=[1, 2], default=1, help="bit di stop (default 1)")
    ap.add_argument("--no-clear", action="store_true", help="non azzerare la memoria")
    ap.add_argument("--clear", default=DEFAULT_CLEAR,
                    help=f"regioni da azzerare addr:bytes,... (default {DEFAULT_CLEAR})")
    ap.add_argument("--no-verify", action="store_true", help="non rileggere i dati scritti (salta anche la verifica finale)")
    ap.add_argument("--spi-hz", type=int, default=500_000, help="clock SPI (default 500000)")
    ap.add_argument("--spi-mode", type=int, default=0, choices=range(4), help="modo SPI (default 0)")
    ap.add_argument("--pad", type=int, default=12, help="byte di zeri dopo ogni blocco (default 12)")
    ap.add_argument("--clk-hz", type=int, default=0,
                    help="clock su D9: 16MHz/(2*(n+1)), es. 8M,4M,2M... 0 = spento (default 0: clock dall oscillatore FPGA)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="baud PC<->Arduino")
    ap.add_argument("--gui", action="store_true", help="forza l'interfaccia grafica")
    ap.add_argument("--list", action="store_true", help="elenca le porte seriali")
    args = ap.parse_args(argv)

    if args.list:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device:15s} {p.description}")
        return 0

    if args.gui or not args.stim or not args.port:
        run_gui(args)
        return 0

    prog = mon = None
    try:
        print(f"Connessione a {args.port}...")
        prog = Programmer(args.port, args.baud)
        print(f"Firmware: {prog.version}")
        last = [-1]

        def progress(f):
            pct = int(f * 100)
            if pct != last[0]:
                last[0] = pct
                print(f"\r  {pct:3d}%", end="", flush=True)
                if pct == 100:
                    print()

        def log(m):
            if 0 <= last[0] < 100:
                print()
                last[0] = -1
            print(m)

        if args.uart:
            uart = (args.uart_baud, args.uart_parity, args.uart_stop)
            source = (DueUart(prog, *uart) if args.uart.lower() == "due"
                      else ComUart(args.uart, *uart))
            print(f"UART aperta: {source.info}")
            mon = Monitor(source, lambda t: print(t, end="", flush=True),
                          lambda e: print(f"\nERRORE UART: {e}", file=sys.stderr))

        program(prog, args.stim, clear="" if args.no_clear else args.clear,
                verify=not args.no_verify, timeout=args.timeout,
                spi_hz=args.spi_hz, spi_mode=args.spi_mode, pad=args.pad,
                clk_hz=args.clk_hz, log=log, progress=progress)
        if mon and args.timeout > 0:
            time.sleep(1.0)            # lascia finire la UART
        elif mon:
            print("Lettura UART, Ctrl+C per uscire")
            while mon.is_alive():
                time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    except (ProgError, serial.SerialException, OSError) as e:
        print(f"\nERRORE: {e}", file=sys.stderr)
        return 1
    finally:
        if mon:
            mon.stop()
        if prog:
            prog.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
