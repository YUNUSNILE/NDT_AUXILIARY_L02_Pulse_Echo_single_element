/* M24M01E-F 1-Mbit I2C EEPROM — chip-level driver only, no record format.
 * ST datasheet DS13858 Rev 4. */

#include "m24m01e.h"

/* Device-select codes (Table 9):
 *   memory  1010 C2 C1 A16 -> 0x50 | (ce << 1) | A16
 *   feature 1011 C2 C1 X   -> 0x58 | (ce << 1) */
#define DSEL_MEM_BASE      (0x50u)  /* 1010 000b */
#define DSEL_FEATURE_BASE  (0x58u)  /* 1011 000b */

/* First-address-byte selectors for feature access (Table 10). */
#define FA_DTI     (0xE0u) // Device Type Identifier
#define FA_CDA     (0xC0u) // Configurable device address
#define FA_SWP     (0xA0u) // Software write protection
#define FA_ID      (0x00u) // Identification page
#define FA_ID_LOCK (0x60u) // Identification page lock

#define DEFAULT_POLL_TRIES (32u)


static inline uint8_t mem_dsel7(const m24m01e_t *dev, uint32_t addr)
{
    uint8_t a16 = (uint8_t)((addr >> 16) & 0x1u);
    return (uint8_t)(DSEL_MEM_BASE | ((dev->ce & 0x3u) << 1) | a16);
}

static inline uint8_t feature_dsel7(const m24m01e_t *dev)
{
    return (uint8_t)(DSEL_FEATURE_BASE | ((dev->ce & 0x3u) << 1));
}

static inline m24m01e_status_t map_io(int rc)
{
    if (rc == 0)                return M24M01E_OK;
    if (rc == M24M01E_ERR_NACK) return M24M01E_ERR_NACK;
    return M24M01E_ERR_IO;
}

m24m01e_status_t m24m01e_init(m24m01e_t *dev, const m24m01e_io_t *io, uint8_t ce)
{
    if (dev == NULL || io == NULL || io->write == NULL || io->write_read == NULL)
        return M24M01E_ERR_PARAM;
    if (ce > 3u)
        return M24M01E_ERR_PARAM;

    dev->io         = *io;
    dev->ce         = ce;
    dev->poll_tries = DEFAULT_POLL_TRIES;
    return M24M01E_OK;
}

/* Address-only transaction: an ACK means the device is present. */
m24m01e_status_t m24m01e_probe(m24m01e_t *dev)
{
    if (dev == NULL) return M24M01E_ERR_PARAM;
    int rc = dev->io.write(dev->io.ctx, mem_dsel7(dev, 0u), NULL, 0u);
    return map_io(rc);
}

/* ACK polling until the internal write cycle completes. */
m24m01e_status_t m24m01e_wait_ready(m24m01e_t *dev)
{
    if (dev == NULL) return M24M01E_ERR_PARAM;

    uint16_t tries = dev->poll_tries ? dev->poll_tries : DEFAULT_POLL_TRIES;
    uint8_t  addr7 = mem_dsel7(dev, 0u);

    for (uint16_t i = 0; i < tries; ++i) {
        if (dev->io.write(dev->io.ctx, addr7, NULL, 0u) == 0)
            return M24M01E_OK;
        if (dev->io.delay_ms != NULL)
            dev->io.delay_ms(dev->io.ctx, 1u);
    }
    return M24M01E_ERR_TIMEOUT;
}

m24m01e_status_t m24m01e_read(m24m01e_t *dev, uint32_t addr,
                              uint8_t *buf, size_t len)
{
    if (dev == NULL || buf == NULL)                  return M24M01E_ERR_PARAM;
    if (len == 0u)                                   return M24M01E_OK;
    if (addr > M24M01E_ADDR_MAX)                     return M24M01E_ERR_RANGE;
    if ((uint32_t)(addr + len) > M24M01E_SIZE_BYTES) return M24M01E_ERR_RANGE;

    /* A16 lives in the device-select byte, so restart at the 64 KB edge. */
    while (len > 0u) {
        uint32_t half_end = ((addr >> 16) + 1u) << 16;
        uint32_t chunk    = half_end - addr;
        if (chunk > len) chunk = (uint32_t)len;

        uint8_t addr_bytes[2] = {
            (uint8_t)((addr >> 8) & 0xFFu),
            (uint8_t)(addr & 0xFFu)
        };

        int rc = dev->io.write_read(dev->io.ctx, mem_dsel7(dev, addr),
                                    addr_bytes, 2u, buf, (uint16_t)chunk);
        m24m01e_status_t st = map_io(rc);
        if (st != M24M01E_OK) return st;

        addr += chunk;
        buf  += chunk;
        len  -= chunk;
    }
    return M24M01E_OK;
}

m24m01e_status_t m24m01e_read_byte(m24m01e_t *dev, uint32_t addr, uint8_t *val)
{
    return m24m01e_read(dev, addr, val, 1u);
}

static m24m01e_status_t write_page_chunk(m24m01e_t *dev, uint32_t addr,
                                         const uint8_t *buf, uint16_t len)
{
    uint8_t frame[2 + M24M01E_PAGE_SIZE];
    frame[0] = (uint8_t)((addr >> 8) & 0xFFu);
    frame[1] = (uint8_t)(addr & 0xFFu);
    for (uint16_t i = 0; i < len; ++i)
        frame[2 + i] = buf[i];

    int rc = dev->io.write(dev->io.ctx, mem_dsel7(dev, addr),
                           frame, (uint16_t)(len + 2u));
    if (rc != 0) {
        /* A NACK here normally means write protection is enabled. */
        return (rc == M24M01E_ERR_NACK) ? M24M01E_ERR_WRITE_PROTECT
                                        : M24M01E_ERR_IO;
    }
    return m24m01e_wait_ready(dev);
}

m24m01e_status_t m24m01e_write(m24m01e_t *dev, uint32_t addr,
                               const uint8_t *buf, size_t len)
{
    if (dev == NULL || buf == NULL)                  return M24M01E_ERR_PARAM;
    if (len == 0u)                                   return M24M01E_OK;
    if (addr > M24M01E_ADDR_MAX)                     return M24M01E_ERR_RANGE;
    if ((uint32_t)(addr + len) > M24M01E_SIZE_BYTES) return M24M01E_ERR_RANGE;

    /* Writes may not cross a page boundary. */
    while (len > 0u) {
        uint32_t page_room = M24M01E_PAGE_SIZE - (addr % M24M01E_PAGE_SIZE);
        uint32_t chunk     = (page_room < len) ? page_room : (uint32_t)len;

        m24m01e_status_t st = write_page_chunk(dev, addr, buf, (uint16_t)chunk);
        if (st != M24M01E_OK) return st;

        addr += chunk;
        buf  += chunk;
        len  -= chunk;
    }
    return M24M01E_OK;
}

m24m01e_status_t m24m01e_write_byte(m24m01e_t *dev, uint32_t addr, uint8_t val)
{
    return m24m01e_write(dev, addr, &val, 1u);
}

/* Identification page: a separate 256-byte area reached through FA_ID. */

m24m01e_status_t m24m01e_id_page_read(m24m01e_t *dev, uint8_t offset,
                                      uint8_t *buf, size_t len)
{
    if (dev == NULL || buf == NULL)                    return M24M01E_ERR_PARAM;
    if (len == 0u)                                     return M24M01E_OK;
    if ((uint32_t)offset + len > M24M01E_ID_PAGE_SIZE) return M24M01E_ERR_RANGE;

    uint8_t addr_bytes[2] = { FA_ID, offset };
    int rc = dev->io.write_read(dev->io.ctx, feature_dsel7(dev),
                                addr_bytes, 2u, buf, (uint16_t)len);
    return map_io(rc);
}

m24m01e_status_t m24m01e_id_page_write(m24m01e_t *dev, uint8_t offset,
                                       const uint8_t *buf, size_t len)
{
    if (dev == NULL || buf == NULL)                    return M24M01E_ERR_PARAM;
    if (len == 0u)                                     return M24M01E_OK;
    if ((uint32_t)offset + len > M24M01E_ID_PAGE_SIZE) return M24M01E_ERR_RANGE;

    uint8_t frame[2 + M24M01E_ID_PAGE_SIZE];
    frame[0] = FA_ID;
    frame[1] = offset;
    for (size_t i = 0; i < len; ++i)
        frame[2 + i] = buf[i];

    int rc = dev->io.write(dev->io.ctx, feature_dsel7(dev),
                           frame, (uint16_t)(len + 2u));
    if (rc != 0) {
        return (rc == M24M01E_ERR_NACK) ? M24M01E_ERR_WRITE_PROTECT
                                        : M24M01E_ERR_IO;
    }
    return m24m01e_wait_ready(dev);
}

/* Irreversible. */
m24m01e_status_t m24m01e_id_page_lock(m24m01e_t *dev)
{
    if (dev == NULL) return M24M01E_ERR_PARAM;

    uint8_t frame[3] = { FA_ID_LOCK, 0x00u, 0x02u };   /* 0x02 = lock */
    int rc = dev->io.write(dev->io.ctx, feature_dsel7(dev), frame, 3u);
    if (rc != 0) {
        return (rc == M24M01E_ERR_NACK) ? M24M01E_ERR_WRITE_PROTECT
                                        : M24M01E_ERR_IO;
    }
    return m24m01e_wait_ready(dev);
}

/* Needs a no-STOP probe: a locked page answers with a NACK. */
m24m01e_status_t m24m01e_id_page_is_locked(m24m01e_t *dev, bool *locked)
{
    if (dev == NULL || locked == NULL) return M24M01E_ERR_PARAM;
    if (dev->io.probe_no_stop == NULL) return M24M01E_ERR_UNSUPPORTED;

    uint8_t frame[3] = { FA_ID_LOCK, 0x00u, 0x00u };
    int rc = dev->io.probe_no_stop(dev->io.ctx, feature_dsel7(dev), frame, 3u);
    *locked = (rc != 0);
    return M24M01E_OK;
}

const char *m24m01e_strerror(m24m01e_status_t s)
{
    switch (s) {
    case M24M01E_OK:                return "ok";
    case M24M01E_ERR_PARAM:         return "invalid parameter";
    case M24M01E_ERR_RANGE:         return "address/length out of range";
    case M24M01E_ERR_IO:            return "i2c bus error";
    case M24M01E_ERR_NACK:          return "no acknowledge";
    case M24M01E_ERR_WRITE_PROTECT: return "write protected";
    case M24M01E_ERR_TIMEOUT:       return "write-cycle timeout";
    case M24M01E_ERR_UNSUPPORTED:   return "unsupported (missing io callback)";
    default:                        return "unknown";
    }
}
