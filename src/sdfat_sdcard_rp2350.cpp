/** 
 * SDIO_RP2350 - Copyright (c) 2022-2025 Rabbit Hole Computing™
 * SDFat - Copyright (c) 2011-2025 Bill Greiman
 * 
 * MIT License
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 * OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

// Driver for accessing SD card in SDIO mode on RP2350 using SdFat library

#include "sdio_rp2350.h"

#if SDIO_USE_SDFAT
#include <hardware/gpio.h>
#include <SdFat.h>
#include <SdCard/SdCardInfo.h>

static uint32_t g_sdio_ocr; // Operating condition register from card
static uint32_t g_sdio_rca; // Relative card address
static cid_t g_sdio_cid;
static csd_t g_sdio_csd;
static int g_sdio_error_line;
static sdio_status_t g_sdio_error;
static uint32_t g_sdio_tmp_buf[SDIO_BLOCK_SIZE / 4];
static uint32_t g_sdio_sector_count;
static int g_sdio_clk_hz;
static uint32_t g_sdio_crc_failure_count;
static rp2350_sdio_mode_t g_sdio_max_clk_mode = SDIO_DEFAULT_SPEED;
static rp2350_sdio_mode_t g_sdio_active_clk_mode;
static uint32_t g_sdio_write_cmd_sector; // First sector of the most recent WRITE_MULTIPLE_BLOCK command

// SEND_NUM_WR_BLOCKS: number of blocks the card stored in the last multi-block write
static const uint8_t SDIO_ACMD22 = 22;

#if SDIO_SDFAT_PREFETCH_BUFFER >= SDIO_BLOCK_SIZE
#define USE_PREFETCH
#define PREFETCH_BLOCKS (SDIO_SDFAT_PREFETCH_BUFFER / SDIO_BLOCK_SIZE)
#endif

#if SDIO_SDFAT_WRITE_BUFFER >= SDIO_BLOCK_SIZE
#define USE_WRITE_BUFFER
#define WRITE_BUFFER_BLOCKS (SDIO_SDFAT_WRITE_BUFFER / SDIO_BLOCK_SIZE)
#endif

#if defined(USE_PREFETCH) || defined(USE_WRITE_BUFFER)
// Prefetch and write buffering share the same memory. Only one of them can be in use at
// a time: a buffered write is completed before any read is started, and any prefetch is
// stopped before a write is started.
#if SDIO_SDFAT_WRITE_BUFFER > SDIO_SDFAT_PREFETCH_BUFFER
#define SHARED_BUFFER_BLOCKS (SDIO_SDFAT_WRITE_BUFFER / SDIO_BLOCK_SIZE)
#else
#define SHARED_BUFFER_BLOCKS (SDIO_SDFAT_PREFETCH_BUFFER / SDIO_BLOCK_SIZE)
#endif
static uint32_t g_sdio_prefetch_buf[SHARED_BUFFER_BLOCKS][SDIO_BLOCK_SIZE / 4];
#endif

#ifdef USE_WRITE_BUFFER
static struct {
    bool enabled;      // Set by rp2350_sdio_sdfat_set_write_buffering()
    bool bypass;       // writeSectors() is writing the part that does not fit in the buffer
    SdioCard *card;    // Card that the buffered write goes to
    uint32_t sector;   // First sector of the buffered write
    uint32_t count;    // Number of sectors in the buffer, 0 if no write is pending
    uint32_t failures; // Number of buffered writes that failed even after retry
} g_sdio_wrbuf;
#endif

#ifdef USE_PREFETCH
static struct {
    uint32_t sector; // First sector number of prefetch
    uint32_t readcnt; // Total number of blocks that have been read out from the buffer
    uint32_t writecnt; // Total number of blocks that have been written to the buffer

    uint32_t prefetch_start; // Value of 'writecnt' when prefetch operation started
    uint32_t prefetch_count; // Number of blocks queued for active read operation
} g_sdio_prefetch;
#endif

#define checkReturnOk(call) ((g_sdio_error = (call)) == SDIO_OK ? true : logSDError(__LINE__))
static bool logSDError(int line)
{
    g_sdio_error_line = line;
    SDIO_ERRMSG("SDIO error on line", line, g_sdio_error);
    return false;
}

static void prefetchClear();
static bool writeBufferPending();
static bool writeBufferFinish(bool wait, bool retry);

// Optional callback can be used to do co-operative multitasking while SdFat is reading data.
// When a transfer to/from buffer is detected, callback gets called during transfer.
static struct {
    sd_callback_t callback;
    const uint8_t *buffer;
    uint32_t bytes;         // Number of bytes transferred after current operation
    uint32_t bytes_start;   // Number of bytes transferred when operation started
} g_sd_callback;

void rp2350_sdio_sdfat_set_callback(sd_callback_t func, const uint8_t *buffer)
{
    g_sd_callback.callback = func;
    g_sd_callback.buffer = buffer;
    g_sd_callback.bytes = 0;
    g_sd_callback.bytes_start = 0;
}

// Check if the buffer pointer matches the one requested for the callback, and return the function pointer.
// Increments the internal stream count to check for sequential access to buffer.
static sd_callback_t get_stream_callback(const uint8_t *buf, uint32_t count, bool read, uint32_t sector)
{
    g_sd_callback.bytes_start = g_sd_callback.bytes;

    if (g_sd_callback.callback)
    {
        if (buf == g_sd_callback.buffer + g_sd_callback.bytes)
        {
            g_sd_callback.bytes += count;
            return g_sd_callback.callback;
        }
        else
        {
            if (read)
                SDIO_DBGMSG("SD card read does not match callback buffer", sector, count);
            else
                SDIO_DBGMSG("SD card write does not match callback buffer", sector, count);
            return NULL;
        }
    }
    
    return NULL;
}

static void sdiocard_error_monitor(SdioCard *card, sdio_status_t error)
{
    if (error == SDIO_ERR_DATA_CRC || error == SDIO_ERR_WRITE_CRC || error == SDIO_ERR_RESPONSE_CRC)
    {
        g_sdio_crc_failure_count++;

        if (g_sdio_crc_failure_count > SDIO_FALLBACK_CRC_ERROR_COUNT &&
            (int)g_sdio_active_clk_mode > SDIO_FALLBACK_MODE)
        {
            // Reduce the speed by one mode at a time. Initialization clears the error count, so
            // the speed is reduced further only if there are more errors at the new speed.
            rp2350_sdio_mode_t mode = (rp2350_sdio_mode_t)((int)g_sdio_active_clk_mode - 1);

            if (mode == SDIO_HIGHSPEED)
            {
                SDIO_CRITMSG("Multiple SDIO CRC errors, reducing clock to 50 MHz", g_sdio_crc_failure_count, g_sdio_active_clk_mode);
            }
            else if (mode == SDIO_STANDARD)
            {
                SDIO_CRITMSG("Multiple SDIO CRC errors, reducing clock to 25 MHz", g_sdio_crc_failure_count, g_sdio_active_clk_mode);
            }
            else
            {
                SDIO_CRITMSG("Multiple SDIO CRC errors, reducing clock to 20 MHz", g_sdio_crc_failure_count, g_sdio_active_clk_mode);
            }

            g_sdio_max_clk_mode = mode;

            SdioConfig defcfg;
            card->begin(defcfg);
        }
    }
}

// Read just a single sector. This is the most basic access mode and it is used
// for diagnostics and retry. The dst buffer must be aligned to 4 bytes.
static bool read_single_sector(SdioCard *card, uint32_t sector, uint8_t *dst)
{
    SDIO_DBGMSG("read_single_sector", sector, (uint32_t)dst);

    // Cards up to 2GB use byte addressing, SDHC cards use sector addressing
    uint32_t address = (card->type() == SD_CARD_TYPE_SDHC) ? sector : (sector * 512);

    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(16, SDIO_BLOCK_SIZE, &reply, 0)) || // SET_BLOCKLEN
        !checkReturnOk(rp2350_sdio_command_u32(CMD17, address, &reply, SDIO_FLAG_STOP_CLK)) || // READ_SINGLE_BLOCK
        !checkReturnOk(rp2350_sdio_rx_start(dst, 1, SDIO_BLOCK_SIZE))) // Prepare for reception
    {
        return false;
    }

    if (reply & 0xFFF80000)
    {
        // It is normal for the last sector to return OUT_OF_RANGE
        if (sector != g_sdio_sector_count - 1)
        {
            SDIO_ERRMSG("read_single_sector error", sector, reply);
            rp2350_sdio_stop();
            return false;
        }
    }

    do {
        g_sdio_error = rp2350_sdio_rx_poll(NULL);
    } while (g_sdio_error == SDIO_BUSY);

    rp2350_sdio_stop();

    if (g_sdio_error == SDIO_OK)
    {
        SDIO_DBGMSG("sector read success", *(uint32_t*)(dst + 0), *(uint32_t*)(dst + 4));
        return true;
    }
    else
    {
        SDIO_ERRMSG("sector read failure", *(uint32_t*)(dst + 0), g_sdio_error);
        sdiocard_error_monitor(card, g_sdio_error);

        return false;
    }
}

// Write just a single sector. This is the most basic access mode and it is used
// for diagnostics and retry. The src buffer must be aligned to 4 bytes.
static bool write_single_sector(SdioCard *card, uint32_t sector, const uint8_t *src)
{
    SDIO_DBGMSG("write_single_sector", sector, (uint32_t)src);

    // Cards up to 2GB use byte addressing, SDHC cards use sector addressing
    uint32_t address = (card->type() == SD_CARD_TYPE_SDHC) ? sector : (sector * 512);

    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(16, SDIO_BLOCK_SIZE, &reply, 0)) || // SET_BLOCKLEN
        !checkReturnOk(rp2350_sdio_command_u32(CMD24, address, &reply, SDIO_FLAG_STOP_CLK)) || // WRITE_BLOCK
        !checkReturnOk(rp2350_sdio_tx_start(src, 1, SDIO_BLOCK_SIZE))) // Start transmission
    {
        return false;
    }

    do {
        g_sdio_error = rp2350_sdio_tx_poll(NULL);
    } while (g_sdio_error == SDIO_BUSY);

    rp2350_sdio_stop();

    if (g_sdio_error == SDIO_OK)
    {
        SDIO_DBGMSG("sector write success", 0, 0);
        return true;
    }
    else
    {
        SDIO_ERRMSG("sector write failure", g_sdio_error, 0);
        sdiocard_error_monitor(card, g_sdio_error);
        return false;
    }
}

// Ask the card how many blocks of the last WRITE_MULTIPLE_BLOCK command it stored
// without errors (ACMD22, SEND_NUM_WR_BLOCKS). The count starts at the command's first
// sector, g_sdio_write_cmd_sector. The transfer must have been stopped first.
static bool read_num_written_blocks(uint32_t *count)
{
    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD55, g_sdio_rca, &reply, 0)) ||
        !checkReturnOk(rp2350_sdio_command_u32(SDIO_ACMD22, 0, &reply, SDIO_FLAG_STOP_CLK)))
    {
        rp2350_sdio_stop();
        return false;
    }

    // The reply is a single 32-bit big-endian number.
    uint32_t data = 0;
    if (!checkReturnOk(rp2350_sdio_rx_start((uint8_t*)&data, 1, 4)))
    {
        rp2350_sdio_stop();
        return false;
    }

    do {
        g_sdio_error = rp2350_sdio_rx_poll(NULL);
    } while (g_sdio_error == SDIO_BUSY);

    rp2350_sdio_stop();

    if (g_sdio_error != SDIO_OK)
    {
        SDIO_ERRMSG("SEND_NUM_WR_BLOCKS failed", g_sdio_error, 0);
        return false;
    }

    // DMA stores the bytes in the order they were received
    *count = __builtin_bswap32(data);
    return true;
}

// Check that bidirectional data communication with the SD card works.
// This reads and rewrites a single sector of the card with the same data.
// If the sector data has non-zero bytes, this is a reasonable check that
// the data bus communication works.
static bool sd_communication_check(SdioCard *card, const uint32_t *expected, uint32_t *actual)
{
    uint32_t test_sector = SDIO_COMMUNICATION_TEST_SECTOR_IDX;
    if (!read_single_sector(card, test_sector, (uint8_t*)&g_sdio_tmp_buf))
    {
        return false;
    }

    uint32_t checksum = 1;
    bool all_zero = true;
    for (int i = 0; i < SDIO_BLOCK_SIZE / 4; i++)
    {
        checksum ^= checksum << 13;
        checksum ^= checksum >> 17;
        checksum ^= checksum << 5;
        checksum += g_sdio_tmp_buf[i];
        all_zero &= (g_sdio_tmp_buf[i] == 0);
    }

    if (actual)
    {
        *actual = checksum;
    }

    if (expected && checksum != *expected)
    {
        SDIO_ERRMSG("Communication check checksum mismatch", checksum, *expected);
        return false;
    }

    if (all_zero)
    {
        SDIO_DBGMSG("Test sector is all-zero, communication check may not detect problems", test_sector, 0);
    }

#if SDIO_COMMUNICATION_TEST_DO_WRITE
    // If communication fails, we should get a CRC error and no data is written.
    if (!write_single_sector(card, test_sector, (uint8_t*)&g_sdio_tmp_buf))
    {
        return false;
    }
#endif

    return true;
}

// Timing used after the card has been selected, until the final speed is set.
static rp2350_sdio_timing_t get_setup_timing()
{
    rp2350_sdio_timing_t timing = rp2350_sdio_get_timing(SDIO_INITIALIZE);

    int divider = (clock_get_hz(clk_sys) + SDIO_SETUP_CLOCK_HZ - 1) / SDIO_SETUP_CLOCK_HZ;
    if (divider < SDIO_MIN_CMD_CLK_DIVIDER) divider = SDIO_MIN_CMD_CLK_DIVIDER;
    if (divider < SDIO_MIN_DATA_CLK_DIVIDER) divider = SDIO_MIN_DATA_CLK_DIVIDER;

    timing.cmd_clk_divider = divider;
    timing.data_clk_divider = divider;
    return timing;
}

// End any data transfer that the card may still have open, so that it releases the data lines.
//
// Reads are left open for prefetch, so the card can be in middle of sending data when it is
// reinitialized, or when the MCU has been reset without power cycling the card.
//
// The state of DAT3 during CMD0 selects between SD and SPI modes, so the card must not be
// sending data at that time. Some cards stop sending checksums in responses and data blocks
// if they receive CMD0 while driving the data lines low. Only a power cycle restores them.
static void stop_transfer_before_reset()
{
    // There is normally no response if there is no transfer in progress.
    uint32_t reply;
    rp2350_sdio_command_u32(CMD12, 0, &reply, SDIO_FLAG_NO_LOGMSG);

    uint32_t start = SDIO_TIME_US();
    while (!gpio_get(SDIO_D0) || !gpio_get(SDIO_D3))
    {
        if (SDIO_ELAPSED_US(start) > SDIO_INIT_TIMEOUT_US)
        {
            SDIO_ERRMSG("SD card data lines are not idle before reset", gpio_get(SDIO_D0), gpio_get(SDIO_D3));
            break;
        }
    }
}

bool SdioCard::begin(SdioConfig sdioConfig)
{
    uint32_t reply;
    sdio_status_t status;

    // Normally a buffered write has completed long before the card is reinitialized.
    // If it failed, it is not retried here, because the card may have been replaced.
    writeBufferFinish(true, false);

    m_curState = IDLE_STATE;
    prefetchClear();
    g_sdio_sector_count = 0;
    g_sdio_error = SDIO_OK;
    g_sdio_error_line = 0;
    g_sdio_clk_hz = 0;
    g_sdio_crc_failure_count = 0;

    // Initialize at 400 kHz clock speed
    rp2350_sdio_init(rp2350_sdio_get_timing(SDIO_INITIALIZE));

    // Wait for initial clock cycles
    SDIO_WAIT_US(1000);

    stop_transfer_before_reset();

    // Establish initial connection with the card
    for (int retries = 0; retries < 5; retries++)
    {
        SDIO_WAIT_US(1000);
        reply = 0;
        rp2350_sdio_command(CMD0, 0, NULL, 0, SDIO_FLAG_NO_LOGMSG); // GO_IDLE_STATE
        SDIO_WAIT_US(1000);
        status = rp2350_sdio_command_u32(CMD8, 0x1AA, &reply, SDIO_FLAG_NO_LOGMSG); // SEND_IF_COND
        
        if (status == SDIO_OK && reply == 0x1AA)
        {
            break;
        }
    }

    if (reply != 0x1AA || status != SDIO_OK)
    {
        SDIO_DBGMSG("No response to CMD8 SEND_IF_COND", status, reply);
        g_sdio_error = status;
        return false;
    }

    // Send ACMD41 to begin card initialization and wait for it to complete
    uint32_t start = SDIO_TIME_US();
    do {
        if (!checkReturnOk(rp2350_sdio_command_u32(CMD55, 0, &reply, 0)) || // APP_CMD
            !checkReturnOk(rp2350_sdio_command_u32(ACMD41, SDIO_CARD_OCR_MODE, &g_sdio_ocr, SDIO_FLAG_NO_CRC | SDIO_FLAG_NO_CMD_TAG)))
        {
            return false;
        }

        if (SDIO_ELAPSED_US(start) > SDIO_INIT_TIMEOUT_US)
        {
            SDIO_ERRMSG("SD card initialization timeout", g_sdio_ocr, 0);
            return false;
        }
    } while (!(g_sdio_ocr & (1 << 31)));

    // Get CID
    if (!checkReturnOk(rp2350_sdio_command(CMD2, 0, &g_sdio_cid, 16, SDIO_FLAG_NO_CRC | SDIO_FLAG_NO_CMD_TAG)))
    {
        SDIO_ERRMSG("Failed to read CID", 0, 0);
        return false;
    }

    // Get relative card address
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD3, 0, &g_sdio_rca, 0)))
    {
        SDIO_ERRMSG("Failed to read RCA", 0, 0);
        return false;
    }

    // Get CSD
    if (!checkReturnOk(rp2350_sdio_command(CMD9, g_sdio_rca, &g_sdio_csd, 16, SDIO_FLAG_NO_CRC | SDIO_FLAG_NO_CMD_TAG)))
    {
        SDIO_ERRMSG("Failed to read CSD", 0, 0);
        return false;
    }

    g_sdio_sector_count = sectorCount();

    // Select card
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD7, g_sdio_rca, &reply, 0)))
    {
        SDIO_ERRMSG("Failed to select card", 0, 0);
        return false;
    }

    // Set 4-bit bus mode
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD55, g_sdio_rca, &reply, 0)) ||
        !checkReturnOk(rp2350_sdio_command_u32(ACMD6, 2, &reply, 0)))
    {
        SDIO_ERRMSG("Failed to set bus width", 0, 0);
        return false;
    }

    // The slow clock rate is needed only for identification.
    rp2350_sdio_timing_t setup_timing = get_setup_timing();
    rp2350_sdio_init(setup_timing);

    // Check that data bus works at this moderate speed.
    uint32_t checksum;
    if (!sd_communication_check(this, NULL, &checksum))
    {
        SDIO_ERRMSG("Communication check failed, trying at initialization speed", g_sdio_error, 0);
        setup_timing = rp2350_sdio_get_timing(SDIO_INITIALIZE);
        rp2350_sdio_init(setup_timing);

        if (!sd_communication_check(this, NULL, &checksum))
        {
            SDIO_ERRMSG("SDIO data bus is not working", 0, 0);
            return false;
        }
    }

    rp2350_sdio_mode_t mode = SDIO_DEFAULT_SPEED;
    rp2350_sdio_timing_t timing;

    sd_max_speed_callback_t max_speed_callback = rp2350_sdio_get_max_speed_callback();
    if (max_speed_callback != NULL)
    {
        rp2350_sdio_mode_t requested = max_speed_callback();
        if ((int)requested >= SDIO_MMC && (int)requested <= SDIO_HIGHSPEED_OVERCLOCK)
        {
            SDIO_DBGMSG("SDIO max speed set by callback", (int)requested, 0);
            mode = requested;
        }
        else
        {
            SDIO_ERRMSG("Invalid SDIO mode from max speed callback, using default", (int)requested, (int)SDIO_DEFAULT_SPEED);
        }
    }

    if ((int)mode >= SDIO_HIGHSPEED)
    {
        // Check SD card class and do not attempt high-speed for old cards
        // SD card standard requires high speed mode only for class >= 10
        sds_t sds = {0};
        bool have_sds = readSDS(&sds) || readSDS(&sds); // Retry once

        if (!have_sds)
        {
            SDIO_CRITMSG("Failed to read SD card speed class, using standard speed", g_sdio_error, 0);
            mode = SDIO_STANDARD;
        }
        else if (sds.speedClass() < 10)
        {
            SDIO_DBGMSG("Using standard speed for card class < 10", sds.speedClass(), 0);
            mode = SDIO_STANDARD;
        }
    }

    if ((int)mode > g_sdio_max_clk_mode)
    {
        // Limit max speed after CRC failures
        SDIO_DBGMSG("SDIO speed limited after CRC errors", mode, g_sdio_max_clk_mode);
        mode = g_sdio_max_clk_mode;
    }

    bool success = false;
    while ((int)mode >= SDIO_MMC)
    {
        // Select clock rate to use
        timing = rp2350_sdio_get_timing(mode);
        
        // Configure card mode with CMD6
        // Speed is selected by function select group 1 (lowest 4 bits):
        // 0: SDR12 (25 MHz, 3.3 V)
        // 1: SDR25 (50 MHz, 3.3 V)
        // 2: SDR50 (100 MHz, 1.8 V)
        // 3: SDR104 (208 MHz, 1.8 V)
        // 4: DDR50 (50 MHz, 1.8 V)
        uint32_t arg = timing.use_high_speed ? 0x80FFFF01 : 0x80FFFF00;
        uint8_t *status_buf = (uint8_t*)&g_sdio_tmp_buf;
        bool ok = cardCMD6(arg, status_buf);

        if (!ok && (int)mode > SDIO_STANDARD)
        {
            SDIO_DBGMSG("Skipping mode after failed CMD6", mode, 0);
            mode = SDIO_STANDARD;
            continue;
        }
        
        // Apply new clock rate
        rp2350_sdio_init(timing);

        // Check that communication works at this clock rate
        if (!sd_communication_check(this, &checksum, NULL))
        {
            mode = (rp2350_sdio_mode_t)((int)mode - 1);
            SDIO_ERRMSG("SDIO communication check failed, reducing speed", (int)mode, 0);

            // Return to slow rate for running CMD6
            rp2350_sdio_init(setup_timing);
        }
        else
        {
            success = true;
            break;
        }
    }

    if (!success)
    {
        // We initially had communication, but lost it when trying to adjust speeds.
        SDIO_ERRMSG("SDIO failed after clock tests", 0, 0);
        return false;
    }

    g_sdio_clk_hz = clock_get_hz(clk_sys) / timing.data_clk_divider;
    g_sdio_active_clk_mode = mode;
    SDIO_DBGMSG("SDIO card initialization succeeded", g_sdio_clk_hz, mode);

    return true;
}

uint8_t SdioCard::errorCode() const
{
    return g_sdio_error;
}

uint32_t SdioCard::errorData() const
{
    return 0;
}

uint32_t SdioCard::errorLine() const
{
    return g_sdio_error_line;
}

bool SdioCard::isBusy()
{
    writeBufferFinish(false, true);
    if (writeBufferPending())
    {
        return true;
    }

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(false);
    }

    return gpio_get(SDIO_D0) == 0;
}

uint32_t SdioCard::kHzSdClk()
{
    return g_sdio_clk_hz / 1000;
}

bool SdioCard::readCID(cid_t* cid)
{
    *cid = g_sdio_cid;
    return true;
}

bool SdioCard::readCSD(csd_t* csd)
{
    *csd = g_sdio_csd;
    return true;
}

bool SdioCard::readSDS(sds_t* sds)
{
    writeBufferFinish(true, true);

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(false);
    }

    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD55, g_sdio_rca, &reply, 0)) ||
        !checkReturnOk(rp2350_sdio_command_u32(ACMD13, 0, &reply, SDIO_FLAG_STOP_CLK)))
    {
        rp2350_sdio_stop();
        return false;
    }

    rp2350_sdio_rx_start((uint8_t*)g_sdio_tmp_buf, 1, 64);

    do {
        g_sdio_error = rp2350_sdio_rx_poll(NULL);
    } while (g_sdio_error == SDIO_BUSY);

    rp2350_sdio_stop();

    if (g_sdio_error != SDIO_OK)
    {
        SDIO_ERRMSG("readSDS failed", g_sdio_error, 0);
        return false;
    }

    memcpy(sds, g_sdio_tmp_buf, sizeof(*sds));
    return true;
}

bool SdioCard::readOCR(uint32_t* ocr)
{
    *ocr = g_sdio_ocr;
    return true;
}

#ifndef USE_PREFETCH
static void prefetchClear() {}
static bool prefetchIsEmpty() { return true; }
static bool prefetchBusy(SdioCard *card) { return false; }
static bool prefetchProcess(SdioCard *card) { return false; }
static uint32_t prefetchStart(SdioCard *card, uint32_t sector) { return sector; }
static bool prefetchSeek(SdioCard *card, uint32_t sector) { return false; }
static void prefetchRead(SdioCard *card, uint8_t *dst)
{
    SDIO_ERRMSG("prefetchRead() called with prefetch disabled", 0, 0);
    assert(false);
}
#else
static void prefetchClear()
{
    memset(&g_sdio_prefetch, 0, sizeof(g_sdio_prefetch));
}

static bool prefetchIsEmpty()
{
    return g_sdio_prefetch.readcnt == g_sdio_prefetch.writecnt;
}

// Is a prefetch read operation in progress?
static bool prefetchBusy(SdioCard *card)
{
    return g_sdio_prefetch.prefetch_count > 0;
}

// Process any received prefetch blocks
static bool prefetchProcess(SdioCard *card)
{
    if (!prefetchBusy(card))
    {
        // Nothing in progress
        return true;
    }

    uint32_t blocks_done;
    g_sdio_error = rp2350_sdio_rx_poll(&blocks_done);

    g_sdio_prefetch.writecnt = g_sdio_prefetch.prefetch_start + blocks_done;

    if (g_sdio_error == SDIO_BUSY)
    {
        // Still transferring
        return true;
    }
    else if (g_sdio_error == SDIO_OK)
    {
        SDIO_DBGMSG("Prefetch transfer done",
            g_sdio_prefetch.sector + g_sdio_prefetch.prefetch_start,
            g_sdio_prefetch.prefetch_count);
        g_sdio_prefetch.writecnt = g_sdio_prefetch.prefetch_start + g_sdio_prefetch.prefetch_count;
        g_sdio_prefetch.prefetch_start = 0;
        g_sdio_prefetch.prefetch_count = 0;
        return true;
    }
    else
    {
        // Prefetch error
        // Capture the status before stopTransmission() overwrites g_sdio_error
        sdio_status_t err = g_sdio_error;
        SDIO_ERRMSG("Prefetch failed",
            g_sdio_prefetch.sector + g_sdio_prefetch.prefetch_start,
            g_sdio_prefetch.prefetch_count);
        card->stopTransmission(true);
        prefetchClear();
        // Count CRC errors even though the sectors can be read again.
        // Note that this reinitializes the card if there have been too many errors.
        sdiocard_error_monitor(card, err);
        return false;
    }
}

// Start a prefetch read of as many sectors as will fit in the buffer.
// Sector should be the index of next sector that is going to come from the card.
static uint32_t prefetchStart(SdioCard *card, uint32_t sector)
{
    if (prefetchBusy(card))
    {
        // Previous operation is not yet finished
        if (!prefetchProcess(card))
        {
            // Prefetch failed and the read command was stopped, so the card
            // is not going to send any more sectors.
            return 0;
        }

        if (prefetchBusy(card))
        {
            return sector;
        }
    }

    uint32_t oldsector = g_sdio_prefetch.sector + g_sdio_prefetch.writecnt;
    if (sector != oldsector)
    {
        SDIO_DBGMSG("Prefetch location changed", sector, oldsector);
        prefetchClear();
        g_sdio_prefetch.sector = sector;
    }

    // How many blocks can we read before buffer is full or wraps?
    uint32_t buffer_fill = g_sdio_prefetch.writecnt - g_sdio_prefetch.readcnt;
    uint32_t max_blocks = PREFETCH_BLOCKS - buffer_fill;
    uint32_t writeidx = g_sdio_prefetch.writecnt % PREFETCH_BLOCKS;
    uint32_t wrappos = PREFETCH_BLOCKS - writeidx;
    if (max_blocks > wrappos) max_blocks = wrappos;

    if (max_blocks == 0)
    {
        SDIO_DBGMSG("Prefetch buffer full", g_sdio_prefetch.writecnt, g_sdio_prefetch.readcnt);
        return sector;
    }

    g_sdio_prefetch.prefetch_start = g_sdio_prefetch.writecnt;
    g_sdio_prefetch.prefetch_count = max_blocks;

    if (!checkReturnOk(rp2350_sdio_rx_start((uint8_t*)&g_sdio_prefetch_buf[writeidx], max_blocks, SDIO_BLOCK_SIZE)))
    {
        SDIO_ERRMSG("Prefetch read start failed", g_sdio_error, sector);
        g_sdio_prefetch.prefetch_count = 0;
        card->stopTransmission(true);
    }

    SDIO_DBGMSG("Prefetch read started", sector, max_blocks);
    return sector + max_blocks;
}

// Query whether a given sector is available from prefetch buffer
// and advance read pointer to it.
static bool prefetchSeek(SdioCard *card, uint32_t sector)
{
    prefetchProcess(card);

    if (sector >= g_sdio_prefetch.sector + g_sdio_prefetch.writecnt &&
        sector < g_sdio_prefetch.sector + g_sdio_prefetch.prefetch_start + g_sdio_prefetch.prefetch_count &&
        sector < g_sdio_prefetch.sector + g_sdio_prefetch.writecnt + 3)
    {
        // Sector is part of currently running prefetch request and will be available
        // soon, wait for it.
        while (sector >= g_sdio_prefetch.sector + g_sdio_prefetch.writecnt)
        {
            if (!prefetchProcess(card)) return false;
        }
    }

    if (sector < g_sdio_prefetch.sector + g_sdio_prefetch.readcnt)
    {
        SDIO_DBGMSG("Prefetch miss under", sector, g_sdio_prefetch.sector + g_sdio_prefetch.readcnt);
        return false; // Sector has already been discarded or precedes operation
    }
    else if (sector >= g_sdio_prefetch.sector + g_sdio_prefetch.writecnt)
    {
        SDIO_DBGMSG("Prefetch miss over", sector, g_sdio_prefetch.sector + g_sdio_prefetch.writecnt);
        return false; // Sector has not yet been fetched
    }
    else
    {
        g_sdio_prefetch.readcnt = sector - g_sdio_prefetch.sector;
        SDIO_DBGMSG("Prefetch seek", sector, g_sdio_prefetch.readcnt);
        return true;
    }
}

// Copy data from prefetch read pointer and remove it from the buffer.
// prefetchSeek() should be called before this.
static void prefetchRead(SdioCard *card, uint8_t *dst)
{
    uint32_t pos = g_sdio_prefetch.readcnt % PREFETCH_BLOCKS;
    SDIO_DBGMSG("Prefetch read", g_sdio_prefetch.sector + g_sdio_prefetch.readcnt, pos);
    memcpy(dst, g_sdio_prefetch_buf[pos], SDIO_BLOCK_SIZE);
    g_sdio_prefetch.readcnt++;
}

#endif /* USE_PREFETCH */

#ifndef USE_WRITE_BUFFER
static bool writeBufferPending() { return false; }
static bool writeBufferFinish(bool wait, bool retry) { return true; }

void rp2350_sdio_sdfat_set_write_buffering(bool enable) {}
void rp2350_sdio_sdfat_poll(void) {}
uint32_t rp2350_sdio_sdfat_get_write_buffer_failures(void) { return 0; }
#else
static bool writeBufferPending()
{
    return g_sdio_wrbuf.count > 0;
}

// Complete a buffered write.
// If wait is false, returns immediately while the write is still in progress.
// If the write failed and retry is true, writes the sectors again one by one.
// Returns false if the data could not be written.
static bool writeBufferFinish(bool wait, bool retry)
{
    if (!writeBufferPending())
    {
        return true;
    }

    // The interrupt handler completes the write, polling only gets the status.
    sdio_status_t status;
    uint32_t blocks_done;
    do {
        status = rp2350_sdio_tx_poll(&blocks_done);
        if (status == SDIO_BUSY && !wait)
        {
            return true;
        }
    } while (status == SDIO_BUSY);

    // The write is no longer in progress. Clear the count before retrying, because the
    // SdioCard functions used for the retry complete any buffered write first.
    // The data stays in the buffer until the next write or prefetch is started.
    SdioCard *card = g_sdio_wrbuf.card;
    uint32_t sector = g_sdio_wrbuf.sector;
    uint32_t count = g_sdio_wrbuf.count;
    g_sdio_wrbuf.count = 0;

    if (status == SDIO_OK)
    {
        SDIO_DBGMSG("Buffered write done", sector, count);
        return true;
    }

    g_sdio_error = status;
    SDIO_ERRMSG("Buffered write failed", sector + blocks_done, status);

    if (!retry)
    {
        SDIO_CRITMSG("Buffered SD card write failed, sectors not written", sector, count);
        g_sdio_wrbuf.failures++;
        card->stopTransmission(true);
        return false;
    }

    card->stopTransmission(true);

    // Count CRC errors even if the retry succeeds.
    // Note that this reinitializes the card if there have been too many errors,
    // which does not touch the buffer contents.
    sdiocard_error_monitor(card, status);

    // Write all the sectors again, like writeSectors() does when a multi-block write fails.
    // Sectors that were already accepted by the card are rewritten with the same data.
    for (uint32_t i = 0; i < count; i++)
    {
        if (!card->writeSector(sector + i, (const uint8_t*)g_sdio_prefetch_buf[i]))
        {
            SDIO_CRITMSG("Buffered SD card write failed even after retry, sectors not written", sector + i, count - i);
            g_sdio_wrbuf.failures++;
            return false;
        }
    }

    SDIO_DBGMSG("Buffered write retry succeeded", sector, count);
    return true;
}

void rp2350_sdio_sdfat_set_write_buffering(bool enable)
{
    g_sdio_wrbuf.enabled = enable;
}

void rp2350_sdio_sdfat_poll(void)
{
    writeBufferFinish(false, true);
}

uint32_t rp2350_sdio_sdfat_get_write_buffer_failures(void)
{
    return g_sdio_wrbuf.failures;
}
#endif /* USE_WRITE_BUFFER */

bool SdioCard::readStart(uint32_t sector)
{
    writeBufferFinish(true, true);

    if (m_curState == READ_STATE)
    {
        if (m_curSector == sector && !prefetchBusy(this))
        {
            SDIO_DBGMSG("Continuing multi-sector read", sector, 0);
            prefetchClear();
            return true;
        }
        else if (prefetchSeek(this, sector))
        {
            SDIO_DBGMSG("readStart: Block is available from prefetch", sector, 0);
            return true;
        }
    }

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(true);
    }

    prefetchClear();

    // Cards up to 2GB use byte addressing, SDHC cards use sector addressing
    uint32_t address = (type() == SD_CARD_TYPE_SDHC) ? sector : (sector * 512);

    // Send the read command and then stop clock before first block
    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD18, address, &reply, SDIO_FLAG_STOP_CLK))) // READ_MULTIPLE_BLOCK
    {
        stopTransmission(false);
        return false;
    }

    m_curState = READ_STATE;
    m_curSector = sector;
    
    return true;
}

bool SdioCard::readData(uint8_t* dst)
{
    writeBufferFinish(true, true);

    if (m_curState != READ_STATE)
    {
        SDIO_ERRMSG("readData() called when not in READ_STATE", (int)m_curState, dst);
        return false;
    }

    // If readStart() doesn't find data in prefetch buffer,
    // it will clear it.
    if (!prefetchIsEmpty())
    {
        prefetchRead(this, dst);
        return true;
    }

    if (!checkReturnOk(rp2350_sdio_rx_start(dst, 1, SDIO_BLOCK_SIZE)))
    {
        SDIO_ERRMSG("rp2350_sdio_rx_start failed", g_sdio_error, 0);
        return false;
    }

    sd_callback_t callback = get_stream_callback(dst, SDIO_BLOCK_SIZE, true, m_curSector);
    
    do {
        uint32_t blocks_done;
        g_sdio_error = rp2350_sdio_rx_poll(&blocks_done);

        if (callback)
        {
            callback(g_sd_callback.bytes_start + SDIO_BLOCK_SIZE * blocks_done);
        }
    } while (g_sdio_error == SDIO_BUSY);

    if (g_sdio_error != SDIO_OK)
    {
        SDIO_ERRMSG("SdioCard::readData failed", g_sdio_error, m_curSector);
        sdiocard_error_monitor(this, g_sdio_error);
        return false;
    }

    m_curSector++;
    return true;
}

bool SdioCard::readStop()
{
    return stopTransmission(true);
}

uint32_t SdioCard::sectorCount()
{
    return g_sdio_csd.capacity();
}

uint32_t SdioCard::status()
{
    writeBufferFinish(true, true);

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(true);
    }

    uint32_t reply;
    if (checkReturnOk(rp2350_sdio_command_u32(CMD13, g_sdio_rca, &reply, 0)))
        return reply;
    else
        return 0;
}

bool SdioCard::stopTransmission(bool blocking)
{
    writeBufferFinish(true, true);

    // It's normal to get no response to CMD12 (STOP_TRANSMISSION)
    // if there is no transmission in progress. Running a command
    // also forces the low level code back to CMD state machine
    // and a continuously running clock.
    uint32_t reply;
    rp2350_sdio_command_u32(CMD12, 0, &reply, SDIO_FLAG_NO_LOGMSG);
    m_curState = IDLE_STATE;

    // Invalidate prefetch and read/write pointer
    m_curSector = 0;
    prefetchClear();
    
    if (!blocking)
    {
        return true;
    }
    else
    {
        uint32_t start = SDIO_TIME_US();
        while (SDIO_ELAPSED_US(start) < SDIO_TRANSFER_TIMEOUT_US)
        {
            if (isBusy()) continue;

            int state = (status() >> 9) & 0x0F;
            if (state != 5)
            {
                // Not busy and out of data state
                return true;
            }
        }
        
        SDIO_ERRMSG("SdioCard::stopTransmission() timeout", 0, 0);
        return false;
    }
}

bool SdioCard::syncDevice()
{
#ifdef USE_WRITE_BUFFER
    if (g_sdio_wrbuf.enabled && writeBufferPending())
    {
        // The application has asked for the write to complete in the background.
        // It is completed before any other operation is started.
        SDIO_DBGMSG("syncDevice: buffered write continues in background", g_sdio_wrbuf.sector, g_sdio_wrbuf.count);
        return true;
    }
#endif

    return stopTransmission(true);
}

uint8_t SdioCard::type() const
{
    if (g_sdio_ocr & (1 << 30))
        return SD_CARD_TYPE_SDHC;
    else
        return SD_CARD_TYPE_SD2;
}

bool SdioCard::writeStart(uint32_t sector)
{
    writeBufferFinish(true, true);

    if (m_curState == WRITE_STATE && m_curSector == sector)
    {
        SDIO_DBGMSG("Continuing multi-sector write", sector, 0);
        return true;
    }

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(true);
    }

    // Cards up to 2GB use byte addressing, SDHC cards use sector addressing
    uint32_t address = (type() == SD_CARD_TYPE_SDHC) ? sector : (sector * 512);

    // Send the read command and then stop clock before first block
    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD25, address, &reply, SDIO_FLAG_STOP_CLK))) // WRITE_MULTIPLE_BLOCK
    {
        stopTransmission(false);
        return false;
    }

    m_curState = WRITE_STATE;
    m_curSector = sector;
    g_sdio_write_cmd_sector = sector;

    return true;
}

bool SdioCard::writeData(const uint8_t* src)
{
    writeBufferFinish(true, true);

    if (m_curState != WRITE_STATE)
    {
        SDIO_ERRMSG("writeData() called when not in WRITE_STATE", (int)m_curState, src);
        return false;
    }

    if (!checkReturnOk(rp2350_sdio_tx_start(src, 1, SDIO_BLOCK_SIZE)))
    {
        SDIO_ERRMSG("rp2350_sdio_tx_start failed", g_sdio_error, 0);
        return false;
    }

    sd_callback_t callback = get_stream_callback(src, SDIO_BLOCK_SIZE, false, m_curSector);

    do {
        uint32_t blocks_done;
        g_sdio_error = rp2350_sdio_tx_poll(&blocks_done);

        if (callback)
        {
            callback(g_sd_callback.bytes_start + SDIO_BLOCK_SIZE * blocks_done);
        }
    } while (g_sdio_error == SDIO_BUSY);

    if (g_sdio_error != SDIO_OK)
    {
        SDIO_ERRMSG("SdioCard::writeData failed", g_sdio_error, m_curSector);
        sdiocard_error_monitor(this, g_sdio_error);
        return false;
    }

    m_curSector++;
    return true;
}

bool SdioCard::writeStop()
{
    return stopTransmission(true);
}

#ifndef SDIO_ERASE_TIMEOUT_US
// 30s was too short in practice (2026-09-14 hw test): a ~300MB chunk on a
// real card timed out with no other error logged, meaning the card was
// still legitimately busy erasing. 120s is a generous safety-net ceiling
// against a truly stuck card, not the expected normal per-chunk duration
// -- actual duration is bounded instead by the caller's chunk size
// (see ERASE_CHUNK_CAP_SECTORS in ZuluSCSI_usb_console_erase.cpp).
#define SDIO_ERASE_TIMEOUT_US (120 * 1000 * 1000)
#endif

bool SdioCard::erase(uint32_t firstSector, uint32_t lastSector)
{
    // Force the bus to a known-idle state before starting the erase
    // command sequence. isBusy() (used below to poll for erase completion)
    // has a side effect: if it's called while m_curState isn't IDLE_STATE,
    // it issues CMD12 (STOP_TRANSMISSION) as a side effect. That's the
    // correct way to end a READ/WRITE_MULTIPLE_BLOCK transfer, but CMD12
    // has no defined meaning while the card is busy from CMD38 (ERASE) --
    // if a stray multi-block read/write from earlier (e.g. scanning image
    // files at boot) left m_curState non-idle, the first isBusy() call
    // inside this function's busy-wait loop would inject CMD12 in the
    // middle of the card's internal erase, which could plausibly leave it
    // stuck signaling busy indefinitely. Doing this here, before CMD32,
    // guarantees m_curState is already IDLE_STATE for the entire busy-wait
    // below, so isBusy()'s CMD12 branch can never fire mid-erase.

    writeBufferFinish(true, true);

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(true);
    }

    if (!g_sdio_csd.eraseSingleBlock()) {
        // erase size mask
        uint8_t m = g_sdio_csd.eraseSize() - 1;
        if ((firstSector & m) != 0 || ((lastSector + 1) & m) != 0) {
            // error card can't erase specified area
            SDIO_ERRMSG("Can't erase specified area", firstSector, lastSector);
            return false;
        }
    }

    // Cards up to 2GB use byte addressing, SDHC cards use sector addressing
    uint32_t firstAddr = (type() == SD_CARD_TYPE_SDHC) ? firstSector : (firstSector * 512);
    uint32_t lastAddr = (type() == SD_CARD_TYPE_SDHC) ? lastSector : (lastSector * 512);

    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD32, firstAddr, &reply, 0)) || // SET_ERASE_START
        !checkReturnOk(rp2350_sdio_command_u32(CMD33, lastAddr, &reply, 0)) || // SET_ERASE_END
        !checkReturnOk(rp2350_sdio_command_u32(CMD38, 0, &reply, 0))) // ERASE
    {
        SDIO_ERRMSG("SdioCard::erase() command failed", firstSector, lastSector);
        return false;
    }

    uint32_t start = SDIO_TIME_US();
    while (isBusy())
    {
        platform_reset_watchdog();
        if (SDIO_ELAPSED_US(start) > SDIO_ERASE_TIMEOUT_US)
        {
            SDIO_ERRMSG("SdioCard::erase() timed out", firstSector, lastSector);
            return false;
        }
    }

    return true;
}

bool SdioCard::cardCMD6(uint32_t arg, uint8_t* status) {
    SDIO_DBGMSG("cardCMD6", arg, 0);

    writeBufferFinish(true, true);

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(true);
    }

    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD6, arg, &reply, SDIO_FLAG_STOP_CLK))) // SWITCH_FUNCTION
    {
        SDIO_ERRMSG("CMD6 failed", arg, reply);
        rp2350_sdio_stop();
        return false;
    }

    rp2350_sdio_rx_start(status, 1, 64);

    do {
        g_sdio_error = rp2350_sdio_rx_poll(NULL);
    } while (g_sdio_error == SDIO_BUSY);

    rp2350_sdio_stop();
    SDIO_WAIT_US(1000); // Wait for function switch to complete

    SDIO_DBGMSG("CMD6 response status", reply, status[16]);

    if (g_sdio_error != SDIO_OK)
    {
        SDIO_ERRMSG("CMD6 response read failure", arg, g_sdio_error);
        return false;
    }
    else if (reply & 0x80)
    {
        SDIO_ERRMSG("CMD6 reports CARD_STATUS_SWITCH_ERROR", arg, reply);
        return false;
    }
    else
    {
        SDIO_DBGMSG("CMD6 switch success", arg, reply);
        return true;
    }
}


bool SdioCard::readSCR(scr_t* scr)
{
    writeBufferFinish(true, true);

    if (m_curState != IDLE_STATE)
    {
        stopTransmission(false);
    }

    uint32_t reply;
    if (!checkReturnOk(rp2350_sdio_command_u32(CMD55, g_sdio_rca, &reply, 0)) ||
        !checkReturnOk(rp2350_sdio_command_u32(ACMD51, 0, &reply, SDIO_FLAG_STOP_CLK)))
    {
        rp2350_sdio_stop();
        return false;
    }

    rp2350_sdio_rx_start((uint8_t*)g_sdio_tmp_buf, 1, 8);

    do {
        g_sdio_error = rp2350_sdio_rx_poll(NULL);
    } while (g_sdio_error == SDIO_BUSY);

    rp2350_sdio_stop();

    if (g_sdio_error != SDIO_OK)
    {
        SDIO_ERRMSG("readSCR failed", g_sdio_error, 0);
        return false;
    }

    memcpy(scr, g_sdio_tmp_buf, sizeof(*scr));
    return true;
}

/* Writing and reading, with progress callback */

bool SdioCard::writeSector(uint32_t sector, const uint8_t* src)
{
    const uint8_t *real_src = src;
    if (((uint32_t)src & 3) != 0)
    {
        // Buffer is not aligned, need to memcpy() the data to a temporary buffer.
        memcpy(g_sdio_tmp_buf, src, sizeof(g_sdio_tmp_buf));
        src = (uint8_t*)g_sdio_tmp_buf;
    }

    SDIO_DBGMSG("writeSector", sector, src);

    if (!writeStart(sector) || !writeData(src))
    {
        stopTransmission(true);

        // Retry with the write_single_sector code, which is more fault-tolerant
        bool success = false;
        for (int i = 0; i < SDIO_MAX_RETRYCOUNT; i++)
        {
            SDIO_DBGMSG("Retrying write_single_sector", sector, i);

            if (src != real_src)
            {
                // Copy the data again, because g_sdio_tmp_buf gets overwritten
                // if the card is reinitialized after CRC errors.
                memcpy(g_sdio_tmp_buf, real_src, sizeof(g_sdio_tmp_buf));
            }

            if (write_single_sector(this, sector, src))
            {
                success = true;
                break;
            }
        }

        if (!success)
        {
            SDIO_CRITMSG("SdioCard::writeSector failed even after retry", sector, 0);
            return false;
        }
    }

    return true;
}

bool SdioCard::writeSectors(uint32_t sector, const uint8_t* src, size_t n)
{
#ifdef USE_WRITE_BUFFER
    if (g_sdio_wrbuf.enabled && !g_sdio_wrbuf.bypass &&
        n > 0 && sector < g_sdio_sector_count && n < g_sdio_sector_count - sector)
    {
        // Write directly the part that does not fit in the buffer.
        size_t buffered = (n > WRITE_BUFFER_BLOCKS) ? WRITE_BUFFER_BLOCKS : n;
        size_t direct = n - buffered;
        if (direct > 0)
        {
            g_sdio_wrbuf.bypass = true;
            bool ok = writeSectors(sector, src, direct);
            g_sdio_wrbuf.bypass = false;
            if (!ok) return false;

            sector += direct;
            src += direct * SDIO_BLOCK_SIZE;
        }

        // Continue the multi-block write, or start a new one. This completes any earlier
        // buffered write and stops any prefetch, which frees the shared buffer.
        if (writeStart(sector))
        {
            memcpy(g_sdio_prefetch_buf, src, SDIO_BLOCK_SIZE * buffered);

            if (checkReturnOk(rp2350_sdio_tx_start((const uint8_t*)g_sdio_prefetch_buf, buffered, SDIO_BLOCK_SIZE)))
            {
                SDIO_DBGMSG("writeSectors buffered", sector, buffered);
                g_sdio_wrbuf.card = this;
                g_sdio_wrbuf.sector = sector;
                g_sdio_wrbuf.count = buffered;
                m_curSector += buffered;

                // The source data has been copied, so the caller can reuse its buffer.
                sd_callback_t callback = get_stream_callback(src, SDIO_BLOCK_SIZE * buffered, false, sector);
                if (callback)
                {
                    callback(g_sd_callback.bytes_start + SDIO_BLOCK_SIZE * buffered);
                }
                return true;
            }

            stopTransmission(true);
        }

        // Fall back to writing the remaining sectors directly
        SDIO_ERRMSG("writeSectors could not start buffered write", sector, g_sdio_error);
        g_sdio_wrbuf.bypass = true;
        bool ok = writeSectors(sector, src, buffered);
        g_sdio_wrbuf.bypass = false;
        return ok;
    }
#endif

    while (n > SDIO_MAX_BLOCKS_PER_REQ)
    {
        // Split large requests
        if (!writeSectors(sector, src, SDIO_MAX_BLOCKS_PER_REQ)) return false;
        n -= SDIO_MAX_BLOCKS_PER_REQ;
        sector += SDIO_MAX_BLOCKS_PER_REQ;
        src += SDIO_MAX_BLOCKS_PER_REQ * SDIO_BLOCK_SIZE;
    }

    if (n > 1 && ((uint32_t)src & 3) == 0 && sector + n < g_sdio_sector_count)
    {
        SDIO_DBGMSG("writeSectors multi-block", sector, n);

        // This is same as writeData() except we issue multi-sector transfer
        // to the lower layer.
        if (writeStart(sector) &&
            checkReturnOk(rp2350_sdio_tx_start(src, n, SDIO_BLOCK_SIZE)))
        {
            sd_callback_t callback = get_stream_callback(src, SDIO_BLOCK_SIZE * n, false, sector);

            // Blocks handed back to the caller through the callback. The caller may reuse
            // their memory at once, for example to receive the next data from the SCSI bus.
            uint32_t blocks_released = 0;

            do {
                uint32_t blocks_done;
                g_sdio_error = rp2350_sdio_tx_poll(&blocks_done);

                if (callback)
                {
                    callback(g_sd_callback.bytes_start + SDIO_BLOCK_SIZE * blocks_done);
                    blocks_released = blocks_done;
                }
            } while (g_sdio_error == SDIO_BUSY);

            if (g_sdio_error == SDIO_OK)
            {
                m_curSector += n;
                return true;
            }
            else
            {
                // Capture the status before stopTransmission() overwrites g_sdio_error
                sdio_status_t err = g_sdio_error;
                SDIO_CRITMSG("SD card multi-block write failed, retrying from sector", sector + blocks_released, err);
                stopTransmission(true);

                if (blocks_released > 0)
                {
                    // The released blocks were accepted by the card (good CRC status), but a
                    // write error can still leave some of them unstored. Their data may be
                    // gone from the buffer, so they cannot be written again: fail instead.
                    uint32_t stored = 0;
                    uint32_t sent = sector + n - g_sdio_write_cmd_sector;
                    if (!read_num_written_blocks(&stored) || stored > sent)
                    {
                        SDIO_CRITMSG("Could not check which sectors the SD card stored, assuming the accepted ones",
                                     g_sdio_write_cmd_sector, stored);
                    }
                    else if (g_sdio_write_cmd_sector + stored < sector + blocks_released)
                    {
                        SDIO_CRITMSG("SD card did not store sectors whose data was already released, write failed",
                                     g_sdio_write_cmd_sector + stored, sector + blocks_released);
                        sdiocard_error_monitor(this, err);
                        g_sdio_error = err;
                        return false;
                    }
                }

                // Count CRC errors even if the retry below succeeds. This reinitializes
                // the card after too many errors, so it must come after the check above.
                sdiocard_error_monitor(this, err);

                // Rewriting the released blocks from src would store whatever the caller
                // has put there since, so retry only the rest.
                sector += blocks_released;
                src += SDIO_BLOCK_SIZE * blocks_released;
                n -= blocks_released;
                // Fall through to retry sector-by-sector
            }
        }
    }

    // Unaligned read or end-of-drive read, execute sector-by-sector
    // Or if the multi-block read failed for some reason.
    SDIO_DBGMSG("writeSectors single block", sector, 0);

    // Unaligned write, execute sector-by-sector
    for (size_t i = 0; i < n; i++)
    {
        if (!writeSector(sector + i, src + 512 * i))
        {
            return false;
        }
    }
    return true;
}

bool SdioCard::readSector(uint32_t sector, uint8_t* dst)
{
    if (sector >= g_sdio_sector_count)
    {
        // The card does not send any data for these, so the read and its retry would
        // fail only after SDIO_TRANSFER_TIMEOUT_US. This happens for example when SdFat
        // looks for a partition table on a card that does not have one.
        SDIO_ERRMSG("readSector past the end of card", sector, g_sdio_sector_count);
        g_sdio_error = SDIO_ERR_INVALID_PARAM;
        return false;
    }

    uint8_t *real_dst = dst;
    if (((uint32_t)dst & 3) != 0)
    {
        // Buffer is not aligned, need to memcpy() the data from a temporary buffer.
        dst = (uint8_t*)g_sdio_tmp_buf;
    }

    SDIO_DBGMSG("readSector", sector, dst);

    if (!readStart(sector) || !readData(dst))
    {
        stopTransmission(true);

        // Retry with the read_single_sector code, which is more fault-tolerant
        bool success = false;
        for (int i = 0; i < SDIO_MAX_RETRYCOUNT; i++)
        {
            SDIO_DBGMSG("Retrying read_single_sector", sector, i);
            if (read_single_sector(this, sector, dst))
            {
                success = true;
                break;
            }
        }
        
        if (!success)
        {
            SDIO_CRITMSG("SdioCard::readSector failed even after retry", sector, 0);
            return false;
        }
    }

    // Copy the data before handling prefetch, because g_sdio_tmp_buf gets overwritten
    // if the card is reinitialized after prefetch errors.
    if (dst != real_dst)
    {
        memcpy(real_dst, g_sdio_tmp_buf, sizeof(g_sdio_tmp_buf));
    }

    m_curSector = prefetchStart(this, m_curSector);

    return true;
}

bool SdioCard::readSectors(uint32_t sector, uint8_t* dst, size_t n)
{
    while (n > SDIO_MAX_BLOCKS_PER_REQ)
    {
        // Split large requests
        if (!readSectors(sector, dst, SDIO_MAX_BLOCKS_PER_REQ)) return false;
        n -= SDIO_MAX_BLOCKS_PER_REQ;
        sector += SDIO_MAX_BLOCKS_PER_REQ;
        dst += SDIO_MAX_BLOCKS_PER_REQ * SDIO_BLOCK_SIZE;
    }

    if (n > 1 && ((uint32_t)dst & 3) == 0 &&
        sector < g_sdio_sector_count && n < g_sdio_sector_count - sector && readStart(sector))
    {
        SDIO_DBGMSG("readSectors multi-block", sector, n);

        while (!prefetchIsEmpty() && n > 0)
        {
            sd_callback_t callback = get_stream_callback(dst, SDIO_BLOCK_SIZE, true, sector);
            prefetchRead(this, dst);

            if (callback)
            {
                callback(g_sd_callback.bytes_start + SDIO_BLOCK_SIZE);
            }

            dst += SDIO_BLOCK_SIZE;
            n -= 1;
            sector++;

            while (prefetchIsEmpty() && prefetchBusy(this))
            {
                prefetchProcess(this);
            }
        }

        if (n == 0)
        {
            SDIO_DBGMSG("readSectors satisfied from prefetch", 0, 0);
            m_curSector = prefetchStart(this, m_curSector);
            return true;
        }

        SDIO_DBGMSG("readSectors start receiving", sector, n);

        // This is same as readData() except we issue multi-sector transfer
        // to the lower layer.
        //
        // If the prefetch failed above, the read command has been stopped and it must be
        // issued again for the remaining sectors. Otherwise the card would not send anything
        // and the reception would fail only after SDIO_TRANSFER_TIMEOUT_US.
        if ((m_curState == READ_STATE || readStart(sector)) &&
            checkReturnOk(rp2350_sdio_rx_start(dst, n, SDIO_BLOCK_SIZE)))
        {
            sd_callback_t callback = get_stream_callback(dst, SDIO_BLOCK_SIZE * n, true, sector);

            // Blocks handed to the caller through the callback, which may already be
            // sending them on, for example to the SCSI bus.
            uint32_t blocks_released = 0;

            do {
                uint32_t blocks_done;
                g_sdio_error = rp2350_sdio_rx_poll(&blocks_done);

                // On an error blocks_done can include a block that failed its checksum.
                // While the status is SDIO_BUSY or SDIO_OK, all counted blocks are verified.
                if (callback && (g_sdio_error == SDIO_BUSY || g_sdio_error == SDIO_OK))
                {
                    callback(g_sd_callback.bytes_start + SDIO_BLOCK_SIZE * blocks_done);
                    blocks_released = blocks_done;
                }
            } while (g_sdio_error == SDIO_BUSY);

            if (g_sdio_error == SDIO_OK)
            {
                m_curSector += n;
                m_curSector = prefetchStart(this, m_curSector);
                return true;
            }
            else
            {
                // Capture the status before stopTransmission() overwrites g_sdio_error
                sdio_status_t err = g_sdio_error;
                SDIO_CRITMSG("SD card multi-block read failed, retrying from sector", sector + blocks_released, err);
                stopTransmission(true);
                // Count CRC errors even if the sector-by-sector retry below succeeds
                sdiocard_error_monitor(this, err);

                // The released blocks are verified and may be in use by the caller, so
                // don't read them into the buffer again.
                sector += blocks_released;
                dst += SDIO_BLOCK_SIZE * blocks_released;
                n -= blocks_released;
                // Fall through to retry sector-by-sector
            }
        }
    }

    // Unaligned read or end-of-drive read, execute sector-by-sector
    // Or if the multi-block read failed for some reason.
    SDIO_DBGMSG("readSectors single block", sector, 0);
    
    for (size_t i = 0; i < n; i++)
    {
        if (!readSector(sector + i, dst + 512 * i))
        {
            return false;
        }
    }

    return true;
}

#endif /* SDIO_USE_SDFAT */
