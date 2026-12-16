# PULPino-Klessydra SPI Programmer

Load a program (`spi_stim.txt`) into a PULPino-Klessydra microcontroller running on an FPGA,
using an Arduino as a USB-to-SPI bridge. It can also show the UART output of PULPino.

```
PC (Python) --USB--> Arduino --SPI--> PULPino on FPGA
```

It replaces the original Raspberry Pi SPI loader. Developed with an **Arduino Due** and a
**Digilent Cmod A7**.

## Features

- Simple GUI and command line
- Memory clear, write and verify, with automatic retry
- Automatic reset and start of PULPino
- UART monitor, through the Arduino Due or an external USB-UART adapter

## Wiring (Arduino Due)

| Arduino Due | PULPino signal |
|---|---|
| SPI header, pin 1 | MISO (`spi_sdo`) |
| SPI header, pin 3 | SCK |
| SPI header, pin 4 | MOSI (`spi_sdi`) |
| D4 | SPI CS (active low) |
| D6 | `rst_n` |
| D7 | `fetch_enable` |
| D5 | EOC (optional) |
| D19 (RX1) | UART TX (optional) |
| GND | GND |

The SPI header is the 6-pin connector next to the main chip. SPI is **not** on D11-D13 on the Due.

> **Warning:** FPGA pins are 3.3 V. Never connect pin 2 of the SPI header (5 V) to the FPGA.
> Arduino Uno and Nano use 5 V signals and need a level shifter.

## Setup

1. Open `firmware/pulpino_spi_prog/pulpino_spi_prog.ino` in the Arduino IDE, select
   *Arduino Due (Programming Port)* and upload it.
2. Install the Python dependencies:

   ```bash
   # Ubuntu / Debian
   sudo apt install python3-serial python3-tk
   sudo usermod -aG dialout $USER    # then log out and back in

   # Windows
   pip install pyserial
   ```

## Usage

GUI:

```bash
python3 host/pulpino_prog.py
```

Select the Arduino port and the `spi_stim.txt` file, then press **Programma** (Program).
The interface is in Italian.

Command line:

```bash
# Load a program
python3 host/pulpino_prog.py -p /dev/ttyACM0 spi_stim.txt

# Load a program and show the UART output (Ctrl+C to stop)
python3 host/pulpino_prog.py -p /dev/ttyACM0 spi_stim.txt --uart due --uart-baud 1250000
```

On Windows use `python` and a port such as `COM13`. Run with `--help` to see all the options.

## Input file

One 32-bit word per line, in hexadecimal, as `ADDRESS_DATA`:

```
00000080_02C0006F
00000084_3000006F
```

## Notes

- If `Verifica fallita` (verify failed) appears often, use shorter SPI wires and a solid GND.
- The Due forwards about 10 kB/s of UART data to the PC. Longer continuous output may lose bytes:
  in that case use an external USB-UART adapter.

More details, in Italian: [README_IT.md](README_IT.md)
