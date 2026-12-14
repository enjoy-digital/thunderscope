/* SPDX-License-Identifier: BSD-2-Clause
 *
 * libthunderscope: LitePCIe backend (CSRs through the LitePCIe driver, samples through its DMA).
 *
 * "bridge:" devices use the same code with the CSRs accessed through a litex_server (Etherbone
 * over TCP: JTAGBone/UARTBone builds); there are no samples then (board bring-up and debug).
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>

#include "liblitepcie.h"
#include "csr.h"
#include "soc.h"

#include "ts_priv.h"

/* Definitions -----------------------------------------------------------------------------------*/

#define SPI_CONTROL_START   (1 << 0)
#define SPI_CONTROL_LENGTH  (1 << 8)
#define SPI_STATUS_DONE     (1 << 0)

#define I2C_SCL             0x01
#define I2C_SDAOE           0x02
#define I2C_SDAOUT          0x04
#define I2C_SDAIN           0x01

#define LMK61E2_I2C_ADDR    0x58
#define ZL30260_I2C_ADDR    0x74

#define PHY_FRAME_RST       (1 << CSR_ADC_PHY_CONTROL_FRAME_RST_OFFSET)
#define PHY_DELAY_RST       (1 << CSR_ADC_PHY_CONTROL_DELAY_RST_OFFSET)
#define PHY_DELAY_INC       (1 << CSR_ADC_PHY_CONTROL_DELAY_INC_OFFSET)
#define PHY_STAT_RST        (1 << CSR_ADC_PHY_CONTROL_STAT_RST_OFFSET)
#define FRONTEND_SETTLE_MS 150 /* After a relay change, before a capture. */
#define PHY_BITSLIP         (1 << CSR_ADC_PHY_CONTROL_BITSLIP_OFFSET)

#define CAPTURE_START       (1 << CSR_ADC_CAPTURE_CONTROL_START_OFFSET)
#define CAPTURE_STOP        (1 << CSR_ADC_CAPTURE_CONTROL_STOP_OFFSET)
#define CAPTURE_FORCE       (1 << CSR_ADC_CAPTURE_CONTROL_FORCE_OFFSET)
#define CAPTURE_STAT_RST    (1 << CSR_ADC_CAPTURE_CONTROL_STAT_RST_OFFSET)
#define CAPTURE_LATCH       (1 << CSR_ADC_CAPTURE_CONTROL_LATCH_OFFSET)

#define DMA_BUFFER_WORDS    (DMA_BUFFER_SIZE / TS_WORD_BYTES)

/* Boards -----------------------------------------------------------------------------------------*/

enum { PLL_LMK61E2, PLL_ZL30260 };

struct board {
    const char *tag;            /* In the SoC identifier: "(<variant>)". */
    int  adc_input[TS_CHANNELS];/* ADC input (IN1..IN4: 0..3) of each channel. */
    int  adc_invert;            /* ADC channels inverted (register 0x24). */
    int  adc_lvds_term;         /* ADC LVDS termination (no termination on the FPGA side). */
    int  attenuation;           /* Input attenuator factor. */
    int  attenuation_on_is_1x;  /* Attenuation relay: on = 1X (else: on = attenuated). */
    int  dac_addr;              /* MCP4728. */
    int  dpot_addr;             /* MCP4432 (offset trim range), 0: none. */
    int  pll;
    double dac_lsb;             /* Nominal offset (V at the PGA input) per DAC LSB (see the calibration). */
};

static const struct board boards[] = {
    /* 2022 board (thunderscope-e schematic). Channel mapping to check. */
    {"(beta)", {0, 1, 2, 3}, 0, 0, 10, 0, 0x61, 0x00, PLL_LMK61E2, 0.5e-3},
    /* Rev4 baseboard + XC7A50T module (values from EEVengers libtslitex, "beta" hardware). */
    {"(a50t)", {3, 2, 1, 0}, 1, 1, 50, 1, 0x60, 0x2c, PLL_ZL30260, -0.25e-3},
};

/* LMK61E2: 1GHz for the ADC (from TI's configuration tool). */
static const uint8_t lmk61e2_config[][2] = {
    {0x00, 0x10}, {0x01, 0x0b}, {0x02, 0x33}, {0x08, 0xb0}, {0x09, 0x01}, {0x10, 0x00}, {0x11, 0x80},
    {0x15, 0x01}, {0x16, 0x00}, {0x17, 0x05}, {0x19, 0x00}, {0x1a, 0x32}, {0x1b, 0x00}, {0x1c, 0x00},
    {0x1d, 0x00}, {0x1e, 0x00}, {0x1f, 0x00}, {0x20, 0x01}, {0x21, 0x0c}, {0x22, 0x28}, {0x23, 0x03},
    {0x24, 0x08}, {0x25, 0x00}, {0x26, 0x00}, {0x27, 0x00}, {0x2f, 0x00}, {0x30, 0x00}, {0x31, 0x10},
    {0x32, 0x00}, {0x33, 0x00}, {0x34, 0x00}, {0x35, 0x00}, {0x38, 0x00}, {0x48, 0x02},
};

/* ZL30260: 1GHz for the ADC (register, value; 0xffff: 10ms delay). From libtslitex (BSD-2-Clause,
 * Copyright (c) 2024 John Simons, Nate Meyer). */
static const uint16_t zl30260_config[][2] = {
    {0x0423, 0x08}, {0x0003, 0x01}, {0x0004, 0x02}, {0x0005, 0x21}, {0x0007, 0x01}, {0x0100, 0x42},
    {0x0101, 0x00}, {0x0102, 0x01}, {0x0106, 0x00}, {0x0107, 0x00}, {0x0108, 0x00}, {0x0109, 0x00},
    {0x010a, 0x20}, {0x010b, 0x03}, {0x0121, 0x60}, {0x0127, 0x90}, {0x0141, 0x00}, {0x0142, 0x00},
    {0x0143, 0x00}, {0x0144, 0x00}, {0x0145, 0xa0}, {0x0153, 0x00}, {0x0154, 0x50}, {0x0155, 0xce},
    {0x0180, 0x00}, {0x0200, 0x80}, {0x0201, 0x05}, {0x0250, 0x80}, {0x0251, 0x02}, {0x0430, 0x0c},
    {0x0430, 0x00}, {0xffff, 0x00}, {0x0100, 0x02}, {0x0100, 0x42}, {0xffff, 0x00},
};

/* MCP4432 wiper per PGA setting (preamp 10dB/30dB, ladder step), from the libtslitex defaults. */
static const uint8_t dpot_wiper[2][11] = {
    { 7,  5,  4,  4,  4,  4,  4,  4, 4, 4, 4},
    {20, 20, 20, 19, 19, 18, 18, 12, 9, 7, 7},
};
static const uint8_t dpot_channel[TS_CHANNELS] = {2, 0, 1, 3};   /* Wiper of each channel. */
static const uint8_t dpot_wiper_reg[4]         = {0x00, 0x01, 0x06, 0x07};

struct pcie_priv {
    int      fd;
    int      eb;            /* litex_server socket (bridge devices), else -1. */
    bool     eb_error;
    const struct board *board;
    char     path[256];
    /* Shadow of the hardware settings (only written on change). */
    bool     valid;
    uint32_t frontend_control;
    int64_t  settle_ms;     /* Time (ts_time_ms) the frontend is settled after a relay change. */
    int      pga[TS_CHANNELS];
    int      dac[TS_CHANNELS];
    int      dpot[TS_CHANNELS];
    int      adc_mode;
    int      adc_map[TS_CHANNELS];
    /* DMA. */
    struct litepcie_dma_ctrl dma;
    bool     dma_on;
    char    *cur;
    size_t   cur_off;
    bool     host_overflow;
    bool     aligned;
    int64_t  hw_count, sw_count;
    uint32_t hw_last;
};

/* Etherbone (litex_server) ----------------------------------------------------------------------*/

static void be32(uint8_t *b, uint32_t v) { b[0] = v >> 24; b[1] = v >> 16; b[2] = v >> 8; b[3] = v; }

static int eb_xfer(int fd, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    size_t done = 0;
    while (done < tx_len) {
        ssize_t n = send(fd, tx + done, tx_len - done, MSG_NOSIGNAL);
        if (n <= 0)
            return -1;
        done += n;
    }
    for (done = 0; done < rx_len; ) {
        ssize_t n = recv(fd, rx + done, rx_len - done, 0);
        if (n <= 0)
            return -1;
        done += n;
    }
    return 0;
}

static uint32_t eb_read(struct pcie_priv *p, uint32_t addr)
{
    /* Packet header (magic, version, 32-bit addresses/ports), record (1 read), return and read addresses. */
    uint8_t tx[20] = {0x4e, 0x6f, 0x10, 0x44, 0, 0, 0, 0, 0x00, 0x0f, 0x00, 0x01};
    uint8_t rx[20];
    be32(tx + 16, addr);
    if (eb_xfer(p->eb, tx, sizeof(tx), rx, sizeof(rx)) < 0) {
        if (!p->eb_error)
            fprintf(stderr, "thunderscope: bridge read failed.\n");
        p->eb_error = true;
        return 0;
    }
    return ((uint32_t)rx[16] << 24) | (rx[17] << 16) | (rx[18] << 8) | rx[19];
}

static void eb_write(struct pcie_priv *p, uint32_t addr, uint32_t v)
{
    uint8_t tx[20] = {0x4e, 0x6f, 0x10, 0x44, 0, 0, 0, 0, 0x00, 0x0f, 0x01, 0x00};
    be32(tx + 12, addr);
    be32(tx + 16, v);
    if (eb_xfer(p->eb, tx, sizeof(tx), NULL, 0) < 0) {
        if (!p->eb_error)
            fprintf(stderr, "thunderscope: bridge write failed.\n");
        p->eb_error = true;
    }
}

/* "[host[:port]]" (default: localhost:1234). */
static int eb_open(const char *args)
{
    char host[128] = "localhost", port[16] = "1234";
    struct addrinfo hints = {0}, *res, *ai;
    const char *colon = strchr(args, ':');
    int fd = -1, one = 1;
    if (*args && args != colon)
        snprintf(host, sizeof(host), "%.*s", colon ? (int)(colon - args) : (int)strlen(args), args);
    if (colon && colon[1])
        snprintf(port, sizeof(port), "%s", colon + 1);
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, port, &hints, &res))
        return -1;
    for (ai = res; ai; ai = ai->ai_next) {
        fd = socket(ai->ai_family, ai->ai_socktype | SOCK_CLOEXEC, ai->ai_protocol);
        if (fd < 0)
            continue;
        if (!connect(fd, ai->ai_addr, ai->ai_addrlen))
            break;
        close(fd);
        fd = -1;
    }
    freeaddrinfo(res);
    if (fd >= 0) {
        struct timeval tv = {5, 0};
        struct pollfd pfd = {fd, POLLIN, 0};
        char info[256];
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        /* The server first sends an (unframed) information string: dropped. */
        if (poll(&pfd, 1, 500) > 0 && recv(fd, info, sizeof(info), 0) <= 0) {
            close(fd);
            fd = -1;
        }
    }
    return fd;
}

static uint32_t rd(struct pcie_priv *p, uint32_t addr)
{
    return p->eb >= 0 ? eb_read(p, addr) : litepcie_readl(p->fd, addr);
}

static void wr(struct pcie_priv *p, uint32_t addr, uint32_t v)
{
    if (p->eb >= 0)
        eb_write(p, addr, v);
    else
        litepcie_writel(p->fd, addr, v);
}

/* SPI (LiteX SPIMaster, 24-bit) -----------------------------------------------------------------*/

static int spi_write(struct pcie_priv *p, uint32_t base, int cs, const uint8_t *data, int len)
{
    /* base: xxx_SPI_CONTROL; registers in order: control, status, mosi, miso, cs. */
    uint32_t mosi = 0;
    int i, timeout = 10000;
    for (i = 0; i < len; i++)
        mosi = (mosi << 8) | data[i];
    mosi <<= (24 - 8 * len);
    wr(p, base + (CSR_ADC_SPI_CS_ADDR - CSR_ADC_SPI_CONTROL_ADDR), 1 << cs);
    wr(p, base + (CSR_ADC_SPI_MOSI_ADDR - CSR_ADC_SPI_CONTROL_ADDR), mosi);
    wr(p, base, (8 * len) * SPI_CONTROL_LENGTH | SPI_CONTROL_START);
    while (!(rd(p, base + (CSR_ADC_SPI_STATUS_ADDR - CSR_ADC_SPI_CONTROL_ADDR)) & SPI_STATUS_DONE)) {
        if (--timeout == 0) {
            if (getenv("THUNDERSCOPE_DEBUG"))
                fprintf(stderr, "spi: timeout (0x%x)\n", base);
            return TS_ERR_IO;
        }
    }
    return TS_OK;
}

/* I2C (LiteX bitbang) ---------------------------------------------------------------------------*/

/* Bit-banged I2C: ~100kHz (a CSR write alone only takes ~1us: too fast for the bus). */
static void i2c_w(struct pcie_priv *p, uint32_t v)
{
    struct timespec t0, t;
    wr(p, CSR_I2C_W_ADDR, v);
    clock_gettime(CLOCK_MONOTONIC, &t0);
    do {
        clock_gettime(CLOCK_MONOTONIC, &t);
    } while ((t.tv_sec - t0.tv_sec) * 1000000000L + (t.tv_nsec - t0.tv_nsec) < 4000);
}

static void i2c_start(struct pcie_priv *p)
{
    i2c_w(p, I2C_SDAOE | I2C_SDAOUT | I2C_SCL);
    i2c_w(p, I2C_SDAOE | I2C_SCL);
    i2c_w(p, I2C_SDAOE);
}

static void i2c_stop(struct pcie_priv *p)
{
    i2c_w(p, I2C_SDAOE);
    i2c_w(p, I2C_SDAOE | I2C_SCL);
    i2c_w(p, I2C_SCL);
}

static int i2c_write_byte(struct pcie_priv *p, uint8_t byte)
{
    int bit, ack;
    for (bit = 7; bit >= 0; bit--) {
        uint32_t v = I2C_SDAOE | (((byte >> bit) & 1) ? I2C_SDAOUT : 0);
        i2c_w(p, v);
        i2c_w(p, v | I2C_SCL);
        i2c_w(p, v);
    }
    i2c_w(p, 0);
    i2c_w(p, I2C_SCL);
    ack = !(rd(p, CSR_I2C_R_ADDR) & I2C_SDAIN);
    i2c_w(p, 0);
    return ack;
}

static int i2c_write(struct pcie_priv *p, uint8_t addr, const uint8_t *data, int len)
{
    int i, ack, retry;
    for (retry = 0; retry < 16; retry++) {
        i2c_start(p);
        ack = i2c_write_byte(p, (addr & 0x7f) << 1);
        for (i = 0; i < len && ack; i++)
            ack = i2c_write_byte(p, data[i]);
        i2c_stop(p);
        if (ack)
            return TS_OK;
        usleep(1000);
    }
    if (getenv("THUNDERSCOPE_DEBUG"))
        fprintf(stderr, "i2c: no ack from 0x%02x (%d bytes, first 0x%02x), bus 0x%x\n", addr, len, data[0],
            rd(p, CSR_I2C_R_ADDR));
    return TS_ERR_IO;
}

/* Chips -----------------------------------------------------------------------------------------*/

static int adc_reg(struct pcie_priv *p, uint8_t reg, uint16_t value)
{
    uint8_t data[3] = {reg, value >> 8, value & 0xff};
    return spi_write(p, CSR_ADC_SPI_CONTROL_ADDR, 0, data, 3);
}

static int pga_write(struct pcie_priv *p, int channel, int preamp_db, int ladder_db, int bandwidth_mhz)
{
    uint16_t filter, value;
    uint8_t data[3];
    switch (bandwidth_mhz) {
    case 20:  filter = 1; break;
    case 100: filter = 2; break;
    case 200: filter = 3; break;
    case 350: filter = 4; break;
    case 650: filter = 5; break;
    case 750: filter = 6; break;
    default:  filter = 0; break; /* Full. */
    }
    value   = (1 << 10) | (filter << 6) | ((preamp_db == 30) << 4) | (ladder_db / 2); /* Aux Hi-Z. */
    data[0] = 0;
    data[1] = value >> 8;
    data[2] = value & 0xff;
    return spi_write(p, CSR_FRONTEND_SPI_CONTROL_ADDR, channel, data, 3);
}

static int dac_write(struct pcie_priv *p, int channel, int value)
{
    uint8_t data[3] = {0x40 | (channel << 1), (value >> 8) & 0x0f, value & 0xff};
    return i2c_write(p, p->board->dac_addr, data, 3);
}

static int dpot_write(struct pcie_priv *p, int channel, int value)
{
    uint8_t data[2] = {dpot_wiper_reg[dpot_channel[channel]] << 4, value};
    return i2c_write(p, p->board->dpot_addr, data, 2);
}

/* HMCAD1511 mode: 1 channel (4 ADCs interleaved on 1 input), 2 channels or 4 channels. */
static int adc_align(struct pcie_priv *p, int verbose);
static int adc_align_words(struct pcie_priv *p, int verbose);

static int adc_set_mode(struct pcie_priv *p, int channels, const int *map)
{
    uint16_t sel[4];
    int i, ret = 0;
    for (i = 0; i < 4; i++) {
        int input = channels == 1 ? map[0] : (channels == 2 ? map[i / 2] : map[i]);
        sel[i] = 1 << (p->board->adc_input[input] + 1);
    }
    ret |= adc_reg(p, 0x0f, 0x0200);                                   /* Power-down. */
    ret |= adc_reg(p, 0x31, channels == 1 ? 0x0001 : (channels == 2 ? 0x0102 : 0x0204)); /* Mode/Clock divider. */
    ret |= adc_reg(p, 0x0f, 0x0000);                                   /* Power-up. */
    ret |= adc_reg(p, 0x25, 0x0000);                                   /* No test pattern. */
    ret |= adc_reg(p, 0x45, 0x0000);
    ret |= adc_reg(p, 0x30, 0x0008);                                   /* Clock jitter adjustment. */
    ret |= adc_reg(p, 0x24, p->board->adc_invert ? 0x007f : 0x0000);   /* Channels polarity. */
    ret |= adc_reg(p, 0x3a, (sel[1] << 8) | sel[0]);                   /* Inputs of ADC1/2. */
    ret |= adc_reg(p, 0x3b, (sel[3] << 8) | sel[2]);                   /* Inputs of ADC3/4. */
    ret |= adc_reg(p, 0x33, 0x0001);                                   /* Coarse gain in x mode. */
    ret |= adc_reg(p, 0x2a, 0x2222);                                   /* x2 gain (4 channels). */
    ret |= adc_reg(p, 0x2b, 0x0222);                                   /* x2 gain (1/2 channels). */
    if (ret)
        return TS_ERR_IO;
    /* LVDS clocks restart: deserializers reset, then lanes alignment (delays: first time only). */
    usleep(5000);
    wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_FRAME_RST);
    usleep(20000);
    if (getenv("THUNDERSCOPE_NO_ALIGN"))
        return TS_OK;
    /* A failure is reported when the ADC is used (pcie_start): the test sources and the board
     * information do not need the lanes. */
    ret = p->aligned ? adc_align_words(p, 0) : TS_ERR_ALIGN;
    if (ret != TS_OK)
        ret = adc_align(p, 0);
    p->aligned = (ret == TS_OK);
    return TS_OK;
}

static int board_init(struct pcie_priv *p)
{
    size_t i;
    int ret = 0;
    /* Power: Frontend/ADC LDOs, PLL. */
    wr(p, CSR_FRONTEND_CONTROL_ADDR, rd(p, CSR_FRONTEND_CONTROL_ADDR) | (1 << CSR_FRONTEND_CONTROL_LDO_EN_OFFSET));
    wr(p, CSR_ADC_CONTROL_ADDR, (1 << CSR_ADC_CONTROL_LDO_EN_OFFSET) | (1 << CSR_ADC_CONTROL_PLL_EN_OFFSET));
    usleep(50000);
    /* PLL: ADC clock. */
    i2c_w(p, I2C_SCL);
    if (p->board->pll == PLL_LMK61E2) {
        for (i = 0; i < sizeof(lmk61e2_config) / sizeof(lmk61e2_config[0]); i++)
            if (i2c_write(p, LMK61E2_I2C_ADDR, lmk61e2_config[i], 2) < 0)
                return TS_ERR_IO;
    } else {
        /* Reset (pll_en pin), then configuration. */
        wr(p, CSR_ADC_CONTROL_ADDR, 1 << CSR_ADC_CONTROL_LDO_EN_OFFSET);
        usleep(10000);
        wr(p, CSR_ADC_CONTROL_ADDR, (1 << CSR_ADC_CONTROL_LDO_EN_OFFSET) | (1 << CSR_ADC_CONTROL_PLL_EN_OFFSET));
        usleep(10000);
        for (i = 0; i < sizeof(zl30260_config) / sizeof(zl30260_config[0]); i++) {
            uint8_t data[4] = {0x02, zl30260_config[i][0] >> 8, zl30260_config[i][0] & 0xff, zl30260_config[i][1]};
            if (zl30260_config[i][0] == 0xffff)
                usleep(10000);
            else if (i2c_write(p, ZL30260_I2C_ADDR, data, 4) < 0)
                return TS_ERR_IO;
        }
    }
    usleep(50000);
    /* ADC: reset. */
    ret |= adc_reg(p, 0x00, 0x0001);
    usleep(100000);
    ret |= adc_reg(p, 0x0f, 0x0200);
    usleep(100000);
    if (p->board->adc_lvds_term) {
        ret |= adc_reg(p, 0x11, 0x0222);                               /* LVDS drive: 1.5mA. */
        ret |= adc_reg(p, 0x12, 0x4333);                               /* LVDS termination: 94 Ohm. */
    }
    ret |= adc_reg(p, 0x53, 0x0000);                                   /* 8-bit samples (HMCAD1520). */
    ret |= adc_reg(p, 0x46, 0x0000);                                   /* Offset binary. */
    ret |= adc_reg(p, 0x0f, 0x0000);
    wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_FRAME_RST);
    return ret ? TS_ERR_IO : TS_OK;
}

/* DMA -------------------------------------------------------------------------------------------*/

/* Completed DMA buffers, from the gateware (the driver only counts them on interrupts, one every
 * DMA_BUFFER_PER_IRQ buffers: too coarse for short captures). */
static void dma_hw_update(struct pcie_priv *p)
{
    uint32_t status = rd(p, CSR_PCIE_DMA0_WRITER_TABLE_LOOP_STATUS_ADDR);
    uint32_t cur    = ((status >> 16) * DMA_BUFFER_COUNT + (status & 0xffff)) & 0xffffff;
    p->hw_count += (cur - p->hw_last) & 0xffffff;
    p->hw_last   = cur;
}

static void dma_poll(struct pcie_priv *p, int timeout_ms)
{
    struct litepcie_dma_ctrl *dma = &p->dma;
    int64_t deadline = ts_time_ms() + timeout_ms;
    for (;;) {
        dma_hw_update(p);
        if (p->hw_count != p->sw_count || ts_time_ms() >= deadline)
            break;
        usleep(200);
    }
    /* The DMA loops on its buffers: data is lost when the host is late by more than the ring. */
    if (p->hw_count - p->sw_count >= DMA_BUFFER_COUNT) {
        if (getenv("THUNDERSCOPE_DEBUG") && !p->host_overflow)
            fprintf(stderr, "dma overflow: hw %lld sw %lld, loop status 0x%08x\n", (long long)p->hw_count,
                (long long)p->sw_count, rd(p, CSR_PCIE_DMA0_WRITER_TABLE_LOOP_STATUS_ADDR));
        p->host_overflow = true;
    }
    dma->buffers_available_read = p->hw_count - p->sw_count;
    dma->usr_read_buf_offset    = p->sw_count % DMA_BUFFER_COUNT;
    p->sw_count                 = p->hw_count;
    dma->mmap_dma_update.sw_count = p->sw_count;
    checked_ioctl(dma->fds.fd, LITEPCIE_IOCTL_MMAP_DMA_WRITER_UPDATE, &dma->mmap_dma_update);
}

static void dma_stop(struct pcie_priv *p)
{
    if (p->dma_on)
        litepcie_dma_cleanup(&p->dma);
    p->dma_on = false;
    p->cur    = NULL;
}

/* Backend ---------------------------------------------------------------------------------------*/

static void priv_close(struct pcie_priv *p)
{
    if (p->fd >= 0)
        close(p->fd);
    if (p->eb >= 0)
        close(p->eb);
    free(p);
}

static int pcie_open(struct ts_dev *dev, const char *args)
{
    struct pcie_priv *p;
    char ident[64];
    int i;
    size_t b;

    p = calloc(1, sizeof(*p));
    if (!p)
        return TS_ERR_IO;
    p->fd = -1;
    p->eb = -1;
    if (!strncmp(args, "bridge", 6) && (args[6] == 0 || args[6] == ':')) {
        p->eb = eb_open(args[6] ? args + 7 : "");
        if (p->eb < 0) {
            free(p);
            return TS_ERR_NODEV;
        }
    } else {
        snprintf(p->path, sizeof(p->path), "%s", *args ? args : "/dev/litepcie0");
        p->fd = open(p->path, O_RDWR | O_CLOEXEC);
        if (p->fd < 0) {
            free(p);
            return TS_ERR_NODEV;
        }
    }
    for (i = 0; i < (int)sizeof(ident) - 1; i++)
        ident[i] = rd(p, CSR_IDENTIFIER_MEM_BASE + 4 * i) & 0xff;
    ident[i] = 0;
    if (strncmp(ident, "Thunderscope", 12)) {
        priv_close(p);
        return TS_ERR_NODEV;
    }
    p->board = &boards[0];
    for (b = 0; b < sizeof(boards) / sizeof(boards[0]); b++)
        if (strstr(ident, boards[b].tag))
            p->board = &boards[b];
    dev->attenuation = p->board->attenuation;
    dev->dac_lsb     = p->board->dac_lsb;
    /* Capture idle (a previous user may have left it running). */
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_STOP);
    /* THUNDERSCOPE_NO_INIT: keep the board as it is (debug). */
    if (!getenv("THUNDERSCOPE_NO_INIT") && board_init(p) < 0) {
        priv_close(p);
        return TS_ERR_IO;
    }
    dev->capture_depth_words = rd(p, CSR_ADC_CAPTURE_DEPTH_ADDR);
    dev->priv = p;
    return TS_OK;
}

static void pcie_close(struct ts_dev *dev)
{
    struct pcie_priv *p = dev->priv;
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_STOP);
    dma_stop(p);
    priv_close(p);
}

static int pcie_get_info(struct ts_dev *dev, struct ts_info *info)
{
    struct pcie_priv *p = dev->priv;
    int i;
    for (i = 0; i < (int)sizeof(info->ident) - 1; i++) {
        info->ident[i] = rd(p, CSR_IDENTIFIER_MEM_BASE + 4 * i) & 0xff;
        if (!info->ident[i])
            break;
    }
    info->ident[i]    = 0;
    info->dna         = ((uint64_t)rd(p, CSR_DNA_ID_ADDR) << 32) | rd(p, CSR_DNA_ID_ADDR + 4);
    info->temperature = rd(p, CSR_XADC_TEMPERATURE_ADDR) * 503.975 / 4096 - 273.15;
    info->vccint      = rd(p, CSR_XADC_VCCINT_ADDR)  * 3.0 / 4096;
    info->vccaux      = rd(p, CSR_XADC_VCCAUX_ADDR)  * 3.0 / 4096;
    info->vccbram     = rd(p, CSR_XADC_VCCBRAM_ADDR) * 3.0 / 4096;
    info->frontend_power_good = rd(p, CSR_FRONTEND_STATUS_ADDR) & 1;
    info->adc_power_good      = rd(p, CSR_ADC_STATUS_ADDR) & 1;
    return TS_OK;
}

static int pcie_apply_channels(struct ts_dev *dev)
{
    struct pcie_priv *p = dev->priv;
    uint32_t control = 1 << CSR_FRONTEND_CONTROL_LDO_EN_OFFSET;
    bool mode_change;
    int ch, ret = TS_OK;

    for (ch = 0; ch < TS_CHANNELS; ch++) {
        if (dev->chan[ch].coupling == TS_COUPLING_DC)
            control |= 1 << (CSR_FRONTEND_CONTROL_COUPLING_OFFSET + ch);
        if ((dev->chan_info[ch].attenuation == 1) == (p->board->attenuation_on_is_1x != 0))
            control |= 1 << (CSR_FRONTEND_CONTROL_ATTENUATION_OFFSET + ch);
    }
    if (!p->valid || control != p->frontend_control) {
        wr(p, CSR_FRONTEND_CONTROL_ADDR, control);
        /* Relays (attenuator, coupling): the input needs time to settle, mostly when the previous
         * path was overloaded by the signal (seen on the board: 4.8Vpp on the 1X path, then 80ms
         * to recover on the 50X path with an AC-coupled source). */
        p->settle_ms = ts_time_ms() + FRONTEND_SETTLE_MS;
    }
    p->frontend_control = control;

    for (ch = 0; ch < TS_CHANNELS && ret == TS_OK; ch++) {
        const struct ts_channel_info *ci = &dev->chan_info[ch];
        int pga = (ci->preamp_db << 16) | (ci->ladder_db << 8) | (dev->chan[ch].bandwidth_mhz / 10);
        if (!p->valid || pga != p->pga[ch])
            ret = pga_write(p, ch, ci->preamp_db, ci->ladder_db, dev->chan[ch].bandwidth_mhz);
        p->pga[ch] = pga;
        if (ret == TS_OK && (!p->valid || ci->dac != p->dac[ch]))
            ret = dac_write(p, ch, ci->dac);
        p->dac[ch] = ci->dac;
        if (p->board->dpot_addr) {
            int dpot = dpot_wiper[ci->preamp_db == 30][ci->ladder_db / 2];
            if (ret == TS_OK && (!p->valid || dpot != p->dpot[ch]))
                ret = dpot_write(p, ch, dpot);
            p->dpot[ch] = dpot;
        }
    }
    if (ret < 0)
        return ret;

    mode_change = !p->valid || p->adc_mode != dev->stream_channels ||
        memcmp(p->adc_map, dev->channel_map, sizeof(p->adc_map));
    if (mode_change) {
        ret = adc_set_mode(p, dev->stream_channels, dev->channel_map);
        p->adc_mode = ret == TS_OK ? dev->stream_channels : -1;
        memcpy(p->adc_map, dev->channel_map, sizeof(p->adc_map));
    }
    p->valid = (ret == TS_OK);
    return ret;
}

static void capture_configure(struct ts_dev *dev, uint32_t limit_words)
{
    struct pcie_priv *p = dev->priv;
    const struct ts_hw_config *hw = &dev->hw;
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_STOP);
    wr(p, CSR_ADC_CAPTURE_CONFIG_ADDR,
        (hw->source         << CSR_ADC_CAPTURE_CONFIG_SOURCE_OFFSET)         |
        (hw->sh             << CSR_ADC_CAPTURE_CONFIG_CHANNELS_OFFSET)       |
        (hw->mode           << CSR_ADC_CAPTURE_CONFIG_MODE_OFFSET)           |
        (hw->trigger_enable << CSR_ADC_CAPTURE_CONFIG_TRIGGER_ENABLE_OFFSET) |
        (hw->hires_shift    << CSR_ADC_CAPTURE_CONFIG_HIRES_SHIFT_OFFSET));
    wr(p, CSR_ADC_CAPTURE_DECIMATION_ADDR, hw->decimation);
    wr(p, CSR_ADC_CAPTURE_TRIGGER_ADDR,
        (hw->trigger_type          << CSR_ADC_CAPTURE_TRIGGER_TYPE_OFFSET)    |
        (hw->trigger_channel       << CSR_ADC_CAPTURE_TRIGGER_CHANNEL_OFFSET) |
        ((hw->trigger_lo & 0xff)   << CSR_ADC_CAPTURE_TRIGGER_LO_OFFSET)      |
        ((hw->trigger_hi & 0xff)   << CSR_ADC_CAPTURE_TRIGGER_HI_OFFSET));
    wr(p, CSR_ADC_CAPTURE_PRETRIGGER_ADDR, hw->pre_words);
    wr(p, CSR_ADC_CAPTURE_LIMIT_ADDR, limit_words);
}

static int pcie_start(struct ts_dev *dev)
{
    struct pcie_priv *p = dev->priv;
    uint32_t limit = dev->hw.limit_words;

    if (p->eb >= 0)
        return TS_ERR_UNSUP; /* No samples through a bridge. */

    /* Frontend settled after the last relay change. */
    if (dev->hw.source == TS_SOURCE_ADC) {
        int64_t wait_ms = p->settle_ms - ts_time_ms();
        if (wait_ms > 0 && wait_ms <= FRONTEND_SETTLE_MS)
            usleep(1000 * wait_ms);
    }

    /* ADC lanes (a failed alignment is retried here). */
    if (dev->hw.source == TS_SOURCE_ADC && !p->aligned && !getenv("THUNDERSCOPE_NO_ALIGN")) {
        if (adc_align(p, 0) != TS_OK)
            return TS_ERR_ALIGN;
        p->aligned = true;
    }

    /* The DMA delivers whole buffers, and a buffer is only seen complete when the next one
     * starts: the capture ends on a buffer boundary, one buffer after the requested data. */
    if (limit) {
        uint64_t rounded = (((uint64_t)limit + DMA_BUFFER_WORDS - 1) / DMA_BUFFER_WORDS + 1) * DMA_BUFFER_WORDS;
        if (rounded > 0xffffffffull)
            return TS_ERR_ARG;
        limit = (uint32_t)rounded;
    }
    capture_configure(dev, limit);

    /* DMA first (when disabled, it drops the data), then the capture. */
    dma_stop(p);
    memset(&p->dma, 0, sizeof(p->dma));
    p->dma.use_writer = 1;
    if (litepcie_dma_init(&p->dma, p->path, 1) < 0)
        return TS_ERR_IO;
    p->dma_on        = true;
    p->cur           = NULL;
    p->cur_off       = 0;
    p->host_overflow = false;
    p->hw_count      = 0;
    p->sw_count      = 0;
    p->hw_last       = 0;
    p->dma.writer_enable = 1;
    litepcie_dma_writer(p->dma.fds.fd, 1, &p->dma.writer_hw_count, &p->dma.writer_sw_count);
    /* Position of the DMA in its ring before the first data. */
    dma_hw_update(p);
    p->sw_count = p->hw_count;
    if (getenv("THUNDERSCOPE_DEBUG"))
        fprintf(stderr, "dma start: loop status 0x%08x, enable 0x%x\n",
            rd(p, CSR_PCIE_DMA0_WRITER_TABLE_LOOP_STATUS_ADDR), rd(p, CSR_PCIE_DMA0_WRITER_ENABLE_ADDR));

    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_START);
    return TS_OK;
}

static int pcie_stop(struct ts_dev *dev)
{
    struct pcie_priv *p = dev->priv;
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_STOP);
    dma_stop(p);
    return TS_OK;
}

static int pcie_force(struct ts_dev *dev)
{
    struct pcie_priv *p = dev->priv;
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_FORCE);
    return TS_OK;
}

static int pcie_read(struct ts_dev *dev, uint8_t *buf, size_t len, int timeout_ms)
{
    struct pcie_priv *p = dev->priv;
    size_t done = 0;
    bool polled = false;

    if (!p->dma_on)
        return TS_ERR_STATE;
    while (done < len) {
        size_t n;
        if (!p->cur) {
            p->cur     = litepcie_dma_next_read_buffer(&p->dma);
            p->cur_off = 0;
        }
        if (!p->cur) {
            if (done || polled)
                break;
            dma_poll(p, timeout_ms);
            polled = true;
            if (p->host_overflow)
                return TS_ERR_OVERFLOW;
            continue;
        }
        n = DMA_BUFFER_SIZE - p->cur_off;
        if (n > len - done)
            n = len - done;
        memcpy(buf + done, p->cur + p->cur_off, n);
        done       += n;
        p->cur_off += n;
        if (p->cur_off == DMA_BUFFER_SIZE)
            p->cur = NULL;
    }
    return (int)done;
}

static int pcie_status(struct ts_dev *dev, struct ts_hw_status *st)
{
    struct pcie_priv *p = dev->priv;
    uint32_t status = rd(p, CSR_ADC_CAPTURE_STATUS_ADDR);
    memset(st, 0, sizeof(*st));
    st->state          = (status >> CSR_ADC_CAPTURE_STATUS_STATE_OFFSET) & 0x7;
    st->triggered      = (status >> CSR_ADC_CAPTURE_STATUS_TRIGGERED_OFFSET) & 1;
    st->forced         = (status >> CSR_ADC_CAPTURE_STATUS_FORCED_OFFSET) & 1;
    st->overflow       = ((status >> CSR_ADC_CAPTURE_STATUS_OVERFLOW_OFFSET) & 1) |
                         ((status >> CSR_ADC_CAPTURE_STATUS_CDC_OVERFLOW_OFFSET) & 1) | p->host_overflow;
    st->trigger_offset = (status >> CSR_ADC_CAPTURE_STATUS_TRIGGER_OFFSET_OFFSET) & 0xf;
    st->pre_words      = rd(p, CSR_ADC_CAPTURE_PRE_WORDS_ADDR);
    st->trigger_phase  = rd(p, CSR_ADC_CAPTURE_TRIGGER_PHASE_ADDR);
    return TS_OK;
}

static int pcie_reg_read(struct ts_dev *dev, uint32_t addr, uint32_t *value)
{
    *value = rd(dev->priv, addr);
    return TS_OK;
}

static int pcie_reg_write(struct ts_dev *dev, uint32_t addr, uint32_t value)
{
    wr(dev->priv, addr, value);
    return TS_OK;
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static int pcie_measure_rate(struct ts_dev *dev, double *rate)
{
    struct pcie_priv *p = dev->priv;
    uint32_t w0, w1;
    double t0, t1;
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_LATCH);
    t0 = now_s();
    usleep(1000);
    w0 = rd(p, CSR_ADC_CAPTURE_ADC_WORDS_ADDR);
    usleep(200000);
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_LATCH);
    t1 = now_s();
    usleep(1000);
    w1 = rd(p, CSR_ADC_CAPTURE_ADC_WORDS_ADDR);
    *rate = (double)(uint32_t)(w1 - w0) * 8 / (t1 - t0); /* 8 samples per word. */
    return TS_OK;
}

static int pcie_ranges_stats(struct ts_dev *dev, int8_t *min, int8_t *max, int duration_ms)
{
    struct pcie_priv *p = dev->priv;
    uint32_t rmin, rmax;
    int i;
    /* Statistics are computed on the running datapath: untriggered capture (dropped by the DMA). */
    memset(&dev->hw, 0, sizeof(dev->hw));
    dev->hw.sh         = dev->stream_channels == 1 ? 0 : (dev->stream_channels == 2 ? 1 : 2);
    dev->hw.decimation = 1;
    capture_configure(dev, 0);
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_START);
    usleep(10000);
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_STAT_RST);
    usleep(1000 * (duration_ms > 0 ? duration_ms : 100));
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_LATCH);
    usleep(1000);
    rmin = rd(p, CSR_ADC_CAPTURE_RANGE_MIN_ADDR);
    rmax = rd(p, CSR_ADC_CAPTURE_RANGE_MAX_ADDR);
    wr(p, CSR_ADC_CAPTURE_CONTROL_ADDR, CAPTURE_STOP);
    for (i = 0; i < TS_CHANNELS; i++) {
        min[i] = (int8_t)(rmin >> (8 * i));
        max[i] = (int8_t)(rmax >> (8 * i));
    }
    return TS_OK;
}

/* LVDS lanes centering: with the ADC sending its deskew pattern (0101...), the taps of each lane
 * with a stable 0x55/0xaa byte form its eye; the lane is set at the center of the largest one. */
/* Widest run of good taps: its center (-1: none). */
static int eye_center(const bool *good, int *width)
{
    int tap, len = 0, best = 0, best_len = 0;
    for (tap = 0; tap < 32; tap++) {
        len = good[tap] ? len + 1 : 0;
        if (len > best_len) {
            best_len = len;
            best     = tap - len + 1;
        }
    }
    *width = best_len;
    return best_len ? best + best_len / 2 : -1;
}

static void phy_set_delay(struct pcie_priv *p, int lane, int tap)
{
    int i;
    wr(p, CSR_ADC_PHY_DELAY_MASK_ADDR, 1 << lane);
    wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_DELAY_RST);
    for (i = 0; i < tap; i++)
        wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_DELAY_INC);
}

static void print_eye(const char *name, int lane, const bool *good, int tap, int width)
{
    int i;
    if (lane >= 0)
        printf("%s %d: ", name, lane);
    else
        printf("%s  : ", name);
    for (i = 0; i < 32; i++)
        putchar(good[i] ? '1' : '0');
    if (tap < 0)
        printf(" -> FAIL\n");
    else
        printf(" -> tap %d (eye: %d taps)\n", tap, width);
}

/* LVDS alignment, with the ADC test patterns:
 * - Bits : delay (IDELAY, 78ps/tap, a bit: 1ns) of each lane at the center of the eye found with
 *          the deskew pattern (01010101).
 * - Words: bitslip of each lane until the sync pattern (11110000) is received.
 * The delays are kept until the next scan; the words are lost each time the ADC clocks stop
 * (mode change: PHY reset). */
static uint64_t phy_sample(struct pcie_priv *p)
{
    return ((uint64_t)rd(p, CSR_ADC_PHY_SAMPLE_ADDR) << 32) | rd(p, CSR_ADC_PHY_SAMPLE_ADDR + 4);
}

static bool phy_lane_check(struct pcie_priv *p, int lane, uint8_t byte, int ms)
{
    wr(p, CSR_ADC_PHY_PATTERN_ADDR, byte);
    wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_STAT_RST);
    usleep(1000 * ms);
    return !((rd(p, CSR_ADC_PHY_STATUS_ADDR) >> (CSR_ADC_PHY_STATUS_ERRORS_OFFSET + lane)) & 1);
}

static int adc_align_words(struct pcie_priv *p, int verbose)
{
    int lane, slips, ret = TS_OK;
    uint64_t sample;

    adc_reg(p, 0x25, 0x0000);
    adc_reg(p, 0x45, 0x0002); /* Sync pattern. */
    usleep(2000);
    for (lane = 0; lane < 8; lane++) {
        wr(p, CSR_ADC_PHY_DELAY_MASK_ADDR, 1 << lane);
        for (slips = 0; slips < 8; slips++) {
            usleep(500);
            if (((phy_sample(p) >> (8 * lane)) & 0xff) == 0xf0)
                break;
            wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_BITSLIP);
        }
        if (verbose)
            printf("Lane %d: %d bitslip(s)\n", lane, slips);
    }
    wr(p, CSR_ADC_PHY_DELAY_MASK_ADDR, 0x1ff);
    wr(p, CSR_ADC_PHY_PATTERN_ADDR, 0xf0);
    wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_STAT_RST);
    usleep(5000);
    sample = phy_sample(p);
    if (sample != 0xf0f0f0f0f0f0f0f0ull ||
        ((rd(p, CSR_ADC_PHY_STATUS_ADDR) >> CSR_ADC_PHY_STATUS_ERRORS_OFFSET) & 0xff))
        ret = TS_ERR_ALIGN;
    if (verbose)
        printf("Sync pattern: %016llx: %s.\n", (unsigned long long)sample, ret == TS_OK ? "ok" : "FAILED");
    adc_reg(p, 0x45, 0x0000);
    return ret;
}

static int adc_align(struct pcie_priv *p, int verbose)
{
    bool good[32];
    int lane, tap, width, ret = TS_OK;

    adc_reg(p, 0x25, 0x0000);
    adc_reg(p, 0x45, 0x0001); /* Deskew pattern. */
    usleep(2000);
    for (lane = 0; lane < 8; lane++) {
        phy_set_delay(p, lane, 0);
        for (tap = 0; tap < 32; tap++) {
            uint8_t byte;
            usleep(200);
            byte      = (phy_sample(p) >> (8 * lane)) & 0xff;
            good[tap] = (byte == 0x55 || byte == 0xaa) && phy_lane_check(p, lane, byte, 1);
            wr(p, CSR_ADC_PHY_CONTROL_ADDR, PHY_DELAY_INC);
        }
        tap = eye_center(good, &width);
        if (width < 4)
            tap = -1;
        if (verbose)
            print_eye("Lane", lane, good, tap, width);
        phy_set_delay(p, lane, tap < 0 ? 0 : tap);
        if (tap < 0)
            ret = TS_ERR_ALIGN;
    }
    wr(p, CSR_ADC_PHY_DELAY_MASK_ADDR, 0x1ff);
    if (ret == TS_OK)
        ret = adc_align_words(p, verbose);
    else
        adc_reg(p, 0x45, 0x0000);
    return ret;
}

static int pcie_adc_align(struct ts_dev *dev, int verbose)
{
    struct pcie_priv *p = dev->priv;
    int ret = adc_align(p, verbose);
    p->aligned = (ret == TS_OK);
    return ret;
}

static int pcie_adc_reg_write(struct ts_dev *dev, uint8_t reg, uint16_t value)
{
    return adc_reg(dev->priv, reg, value);
}

const struct ts_backend ts_backend_pcie = {
    .name           = "pcie",
    .open           = pcie_open,
    .close          = pcie_close,
    .get_info       = pcie_get_info,
    .apply_channels = pcie_apply_channels,
    .start          = pcie_start,
    .stop           = pcie_stop,
    .force          = pcie_force,
    .read           = pcie_read,
    .status         = pcie_status,
    .reg_read       = pcie_reg_read,
    .reg_write      = pcie_reg_write,
    .adc_align      = pcie_adc_align,
    .adc_reg_write  = pcie_adc_reg_write,
    .measure_rate   = pcie_measure_rate,
    .ranges_stats   = pcie_ranges_stats,
};
