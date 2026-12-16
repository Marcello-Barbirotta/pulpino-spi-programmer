// ============================================================================
// pulpino_spi_prog.ino - SPI Programmer for PULPino-Klessydra (Arduino Due / Uno / Nano)
// ----------------------------------------------------------------------------
// The Arduino acts as a "bridge" between the PC (COM/USB port) and the PULPino SPI slave.
// It replicates the protocol used by the Raspberry Pi program (spiload/main.c):
// - Write: 0x02 + address (4 bytes, MSB first) + data + 12 bytes of padding
// - Read: 0x0B + address (4 bytes) + 32 dummy cycles, data shifted by 1 bit
// - Reset (rst_n active-low), fetch_enable, wait for EOC (End of Operation/Cycle)
// - Reading from the PULPino UART (Due only, RX1 = D19)
// - Optional reference clock on pin D9 (Uno/Nano only, using Timer1)
//
// LOGIC LEVELS: The Due operates at 3.3 V -> direct connection to the FPGA.
// The Uno and Nano operate at 5 V -> a level shifter is required for the
// SCK, MOSI, CS, FETCH_EN, RST_N (and CLK) lines.
//
// Serial protocol (115200 8N1), binary packets:
// PC -> Arduino: 0xA5 | cmd | len_lo | len_hi | payload[len] | checksum
// Arduino -> PC: 0x5A | status | len_lo | len_hi | payload[len] | checksum
// Checksum = XOR of all bytes following the sync byte (cmd/status, len, payload)
// ============================================================================

#include <SPI.h>

// ---------------------------- Pin -------------------------------------------
// SPI hardware Uno/Nano: D13 = SCK, D11 = MOSI, D12 = MISO
//                        (1 = MISO, 3 = SCK, 4 = MOSI, 6 = GND; il pin 2 e' a 5 V!)
#define PIN_CS        4   // Chip select SPI 
#define PIN_RST_N      6   // Reset PULPino 
#define PIN_FETCH_EN   7   // Fetch enable 
#define PIN_EOC        5   // End Of Computation 



#if defined(__AVR_ATmega328P__)
  #define HAS_CLK_OUT  1
  #define PIN_CLK_OUT  9   // OC1A
#else
  #define HAS_CLK_OUT  0
#endif



#if defined(__SAM3X8E__)
  #define HAS_UART     1
  #define UART_RING    32768u            
  #define UART_CHUNK   512               
#else
  #define HAS_UART     0
#endif

// ---------------------------- Protocollo -------------------------------------
#define FW_VERSION    "PULPINO-SPI-PROG 1.1"
#define SERIAL_BAUD   115200UL
#define SYNC_REQ      0xA5
#define SYNC_RSP      0x5A
#define MAX_DATA      256                
#define MAX_PAYLOAD   (5 + MAX_DATA)     // addr(4) + flags(1) + dati
#define RX_TIMEOUT_MS 200

enum {
  CMD_PING   = 0x01,  // -> stringa versione
  CMD_WRITE  = 0x02,  // addr(4) flags(1) data[n]      flags.bit0 = verifica
  CMD_READ   = 0x03,  // addr(4) len(2)                -> data[len]
  CMD_FILL   = 0x04,  // addr(4) nwords(4)             scrive zeri
  CMD_CTRL   = 0x05,  // ctrl(1): bit0 fetch_en, bit1 rst_n
  CMD_CLOCK  = 0x06,  // en(1) ocr(2)   f = 16MHz / (2*(ocr+1))
  CMD_STATUS = 0x07,  // -> st(1): bit0 EOC, bit1 fetch_en, bit2 rst_n
  CMD_CONFIG = 0x08,  // spi_hz(4) mode(1) pad(1)
  CMD_UART_CFG  = 0x09,  // baud(4) parita'(1: 0=N 1=E 2=O) stop(1: 1|2) -> baud reale(4)
                         // baud = 0 chiude la UART
  CMD_UART_READ = 0x0A   // -> persi(4) dati[0..512]
};

enum {
  ST_OK          = 0x00,
  ST_ERR_CHK     = 0x01,
  ST_ERR_CMD     = 0x02,
  ST_ERR_LEN     = 0x03,
  ST_VERIFY_FAIL = 0x04,
  ST_ERR_ARG     = 0x05
};

#define SPI_CMD_WRITE 0x02
#define SPI_CMD_READ  0x0B

// ---------------------------- Stato ------------------------------------------
static uint8_t  buf[MAX_PAYLOAD];
static uint32_t g_spiHz   = 500000UL;   
static uint8_t  g_spiMode = SPI_MODE0;
static uint8_t  g_pad     = 12;         // byte di zeri dopo i dati (come main.c)
static uint8_t  g_fetch   = 0;
static uint8_t  g_rstn    = 0;

// ---------------------------- Utility ----------------------------------------
static inline uint32_t rd32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline uint16_t rd16(const uint8_t* p) {
  return ((uint16_t)p[0] << 8) | p[1];
}

// ---------------------------- UART di PULPino -----------------------------------
#if HAS_UART
static uint8_t  uRing[UART_RING];
static uint32_t uHead = 0, uTail = 0;     // indici liberi, usati modulo UART_RING
static uint32_t uLost = 0;
static bool     uOpen = false;

// Moves bytes from the core buffer (128 bytes, ~1 ms at 1.25 Mbaud) to the
// large buffer; this should be called frequently, even while communicating with the PC.
static void uartPoll() {
  if (!uOpen) return;
  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
    if (uHead - uTail < UART_RING) uRing[uHead++ & (UART_RING - 1)] = b;
    else uLost++;
  }
}

// Returns the actual baud rate, or 0 if the parameters cannot be achieved.
// Serial1.begin() uses only an integer divisor of /16 (resulting in a 5% error at 1.25 Mbaud):
// this implementation uses 8x oversampling and a fractional component -> baud = MCK / (8*CD + FP).
static uint32_t uartOpen(uint32_t baud, uint8_t parity, uint8_t stop) {
  uint32_t div = (SystemCoreClock + baud / 2) / baud;
  uint32_t cd = div >> 3, fp = div & 7;
  if (cd < 1 || cd > 0xFFFF || parity > 2 || stop < 1 || stop > 2) return 0;

  uOpen = false;
  Serial1.begin(115200);                  // clock, interrupt e buffer del core
  USART0->US_CR = US_CR_RSTRX | US_CR_RSTTX | US_CR_RXDIS | US_CR_TXDIS;
  USART0->US_MR = US_MR_USART_MODE_NORMAL | US_MR_USCLKS_MCK | US_MR_CHRL_8_BIT |
                  US_MR_CHMODE_NORMAL | US_MR_OVER |
                  (parity == 0 ? US_MR_PAR_NO : parity == 1 ? US_MR_PAR_EVEN : US_MR_PAR_ODD) |
                  (stop == 2 ? US_MR_NBSTOP_2_BIT : US_MR_NBSTOP_1_BIT);
  USART0->US_BRGR = US_BRGR_CD(cd) | US_BRGR_FP(fp);
  PIOA->PIO_PUER = PIO_PA10;              // pull-up su RX1: a riposo se scollegato
  USART0->US_CR = US_CR_RSTSTA | US_CR_RXEN;
  uHead = uTail = uLost = 0;
  uOpen = true;
  return SystemCoreClock / div;
}

static void uartClose() {
  if (uOpen) { uOpen = false; USART0->US_CR = US_CR_RXDIS; }
}
#else
static inline void uartPoll() {}
#endif

// ---------------------------- Seriale verso il PC --------------------------------
static bool readByte(uint8_t* b) {
  unsigned long t0 = millis();
  while (!Serial.available()) {
    uartPoll();
    if (millis() - t0 > RX_TIMEOUT_MS) return false;
  }
  *b = (uint8_t)Serial.read();
  return true;
}

static void sendResponse(uint8_t status, const uint8_t* data, uint16_t len) {
  uint8_t lo = len & 0xFF, hi = len >> 8;
  uint8_t chk = status ^ lo ^ hi;
  Serial.write(SYNC_RSP);
  Serial.write(status);
  Serial.write(lo);
  Serial.write(hi);
  for (uint16_t i = 0; i < len; i++) {
    Serial.write(data[i]);
    chk ^= data[i];
    uartPoll();
  }
  Serial.write(chk);
}

static void setCtrl(uint8_t fetch, uint8_t rstn) {
  g_fetch = fetch ? 1 : 0;
  g_rstn  = rstn ? 1 : 0;
  digitalWrite(PIN_FETCH_EN, g_fetch ? HIGH : LOW);
  digitalWrite(PIN_RST_N,    g_rstn  ? HIGH : LOW);
}

#if HAS_CLK_OUT
// Clock su D9: Timer1 in CTC, toggle di OC1A -> f = 16 MHz / (2 * (ocr + 1))
static void setClock(uint8_t en, uint16_t ocr) {
  if (!en) {
    TCCR1A = 0;
    TCCR1B = 0;
    digitalWrite(PIN_CLK_OUT, LOW);
    return;
  }
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  OCR1A  = ocr;
  TCCR1A = _BV(COM1A0);              // toggle OC1A on compare match
  TCCR1B = _BV(WGM12) | _BV(CS10);   // CTC, prescaler 1
}
#endif

// ---------------------------- SPI verso PULPino --------------------------------
static void spiBegin() {
  SPI.beginTransaction(SPISettings(g_spiHz, MSBFIRST, g_spiMode));
  digitalWrite(PIN_CS, LOW);
}
static void spiEnd() {
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(5);
}
static void spiHeader(uint8_t cmd, uint32_t addr) {
  SPI.transfer(cmd);
  SPI.transfer((uint8_t)(addr >> 24));
  SPI.transfer((uint8_t)(addr >> 16));
  SPI.transfer((uint8_t)(addr >> 8));
  SPI.transfer((uint8_t)(addr));
}

// data == NULL -> scrive zeri
static void spiWrite(uint32_t addr, const uint8_t* data, uint16_t n) {
  spiBegin();
  spiHeader(SPI_CMD_WRITE, addr);
  for (uint16_t i = 0; i < n; i++) SPI.transfer(data ? data[i] : 0x00);
  for (uint8_t i = 0; i < g_pad; i++) SPI.transfer(0x00);
  spiEnd();
}

// Lettura come in main.c: dopo cmd+addr (5 byte) il byte "grezzo" r[i] va
// corretto con c[i] = (r[i] << 1) | (r[i+1] >> 7); il dato k e' c[9 + k].
// Se out == NULL confronta con 'expect' e ritorna il numero di differenze.
static uint16_t spiRead(uint32_t addr, uint8_t* out, uint16_t n,
                        const uint8_t* expect, uint16_t* firstIdx,
                        uint8_t* firstExp, uint8_t* firstGot) {
  uint16_t errors = 0;
  spiBegin();
  spiHeader(SPI_CMD_READ, addr);
  for (uint8_t i = 0; i < 4; i++) SPI.transfer(0x00);   // r[5..8]
  uint8_t prev = SPI.transfer(0x00);                   // r[9]
  for (uint16_t k = 0; k < n; k++) {
    uint8_t cur = SPI.transfer(0x00);                  // r[10 + k]
    uint8_t val = (uint8_t)((prev << 1) | (cur >> 7));
    prev = cur;
    if (out) out[k] = val;
    if (expect && val != expect[k]) {
      if (errors == 0) { *firstIdx = k; *firstExp = expect[k]; *firstGot = val; }
      errors++;
    }
  }
  spiEnd();
  return errors;
}

// ---------------------------- Gestione comandi ---------------------------------
static void handle(uint8_t cmd, uint16_t len) {
  switch (cmd) {
    case CMD_PING:
      sendResponse(ST_OK, (const uint8_t*)FW_VERSION, sizeof(FW_VERSION) - 1);
      break;

    case CMD_WRITE: {
      if (len < 6 || len - 5 > MAX_DATA) { sendResponse(ST_ERR_LEN, 0, 0); break; }
      uint32_t addr  = rd32(buf);
      uint8_t  flags = buf[4];
      uint8_t* data  = buf + 5;
      uint16_t n     = len - 5;
      spiWrite(addr, data, n);
      if (flags & 0x01) {
        uint16_t idx = 0; uint8_t e = 0, g = 0;
        uint16_t errs = spiRead(addr, NULL, n, data, &idx, &e, &g);
        if (errs) {
          uint8_t r[6] = { (uint8_t)(idx >> 8), (uint8_t)idx, e, g,
                           (uint8_t)(errs >> 8), (uint8_t)errs };
          sendResponse(ST_VERIFY_FAIL, r, 6);
          break;
        }
      }
      sendResponse(ST_OK, 0, 0);
      break;
    }

    case CMD_READ: {
      if (len != 6) { sendResponse(ST_ERR_LEN, 0, 0); break; }
      uint32_t addr = rd32(buf);
      uint16_t n    = rd16(buf + 4);
      if (n == 0 || n > MAX_PAYLOAD) { sendResponse(ST_ERR_ARG, 0, 0); break; }
      spiRead(addr, buf, n, NULL, NULL, NULL, NULL);
      sendResponse(ST_OK, buf, n);
      break;
    }

    case CMD_FILL: {
      if (len != 8) { sendResponse(ST_ERR_LEN, 0, 0); break; }
      uint32_t addr   = rd32(buf);
      uint32_t nbytes = rd32(buf + 4) * 4UL;
      while (nbytes) {
        uint16_t chunk = nbytes > MAX_DATA ? MAX_DATA : (uint16_t)nbytes;
        spiWrite(addr, NULL, chunk);
        addr   += chunk;
        nbytes -= chunk;
      }
      sendResponse(ST_OK, 0, 0);
      break;
    }

    case CMD_CTRL:
      if (len != 1) { sendResponse(ST_ERR_LEN, 0, 0); break; }
      setCtrl(buf[0] & 0x01, buf[0] & 0x02);
      sendResponse(ST_OK, 0, 0);
      break;

    case CMD_CLOCK:
      if (len != 3) { sendResponse(ST_ERR_LEN, 0, 0); break; }
#if HAS_CLK_OUT
      setClock(buf[0], rd16(buf + 1));
      sendResponse(ST_OK, 0, 0);
#else
      // clock non disponibile: ok solo la richiesta di tenerlo spento
      sendResponse(buf[0] ? ST_ERR_ARG : ST_OK, 0, 0);
#endif
      break;

    case CMD_STATUS: {
      uint8_t st = (digitalRead(PIN_EOC) ? 0x01 : 0) | (g_fetch << 1) | (g_rstn << 2);
      sendResponse(ST_OK, &st, 1);
      break;
    }

    case CMD_CONFIG: {
      if (len != 6) { sendResponse(ST_ERR_LEN, 0, 0); break; }
      uint32_t hz = rd32(buf);
      uint8_t mode = buf[4];
      if (hz == 0 || mode > 3) { sendResponse(ST_ERR_ARG, 0, 0); break; }
      static const uint8_t modes[4] = { SPI_MODE0, SPI_MODE1, SPI_MODE2, SPI_MODE3 };
      g_spiHz   = hz;
      g_spiMode = modes[mode];
      g_pad     = buf[5];
      sendResponse(ST_OK, 0, 0);
      break;
    }

#if HAS_UART
    case CMD_UART_CFG: {
      if (len != 6) { sendResponse(ST_ERR_LEN, 0, 0); break; }
      uint32_t baud = rd32(buf), real = 0;
      if (baud == 0) uartClose();
      else {
        real = uartOpen(baud, buf[4], buf[5]);
        if (!real) { sendResponse(ST_ERR_ARG, 0, 0); break; }
      }
      uint8_t r[4] = { (uint8_t)(real >> 24), (uint8_t)(real >> 16),
                       (uint8_t)(real >> 8), (uint8_t)real };
      sendResponse(ST_OK, r, 4);
      break;
    }

    case CMD_UART_READ: {
      static uint8_t out[4 + UART_CHUNK];
      uint32_t lost = uLost;
      uLost = 0;
      out[0] = lost >> 24; out[1] = lost >> 16; out[2] = lost >> 8; out[3] = lost;
      uint16_t n = 0;
      while (n < UART_CHUNK && uTail != uHead) out[4 + n++] = uRing[uTail++ & (UART_RING - 1)];
      sendResponse(ST_OK, out, 4 + n);
      break;
    }
#endif

    default:
      sendResponse(ST_ERR_CMD, 0, 0);
      break;
  }
}

// ---------------------------- Arduino -------------------------------------------
void setup() {
  pinMode(PIN_CS, OUTPUT);       // D10 deve essere OUTPUT per SPI master
  digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_FETCH_EN, OUTPUT);
  pinMode(PIN_RST_N, OUTPUT);
  setCtrl(0, 0);                 // PULPino fermo e in reset all'avvio
  pinMode(PIN_EOC, INPUT);
#if HAS_CLK_OUT
  pinMode(PIN_CLK_OUT, OUTPUT);
  digitalWrite(PIN_CLK_OUT, LOW);
#endif

  SPI.begin();
  Serial.begin(SERIAL_BAUD);
}

void loop() {
  uartPoll();
  if (!Serial.available()) return;
  if ((uint8_t)Serial.read() != SYNC_REQ) return;   // risincronizzazione

  uint8_t cmd, lo, hi, chk;
  if (!readByte(&cmd) || !readByte(&lo) || !readByte(&hi)) return;
  uint16_t len = ((uint16_t)hi << 8) | lo;

  if (len > MAX_PAYLOAD) {
    // scarta il resto del pacchetto
    for (uint16_t i = 0; i <= len; i++) { uint8_t d; if (!readByte(&d)) break; }
    sendResponse(ST_ERR_LEN, 0, 0);
    return;
  }

  uint8_t x = cmd ^ lo ^ hi;
  for (uint16_t i = 0; i < len; i++) {
    if (!readByte(&buf[i])) return;
    x ^= buf[i];
  }
  if (!readByte(&chk)) return;
  if (chk != x) { sendResponse(ST_ERR_CHK, 0, 0); return; }

  handle(cmd, len);
}
