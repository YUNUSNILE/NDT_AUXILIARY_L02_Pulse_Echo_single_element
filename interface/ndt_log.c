#include <stddef.h>
#include "ndt_log.h"
#include "Hardware/Hal/ndt_mcu.h"

#define ENTRY_LEN   NDT_LOG_ENTRY_BYTES

#define OFF_MAGIC0  (0u)
#define OFF_MAGIC1  (1u)
#define OFF_VERSION (2u)
#define OFF_EVENT   (3u)
#define OFF_SEQ     (4u)
#define OFF_TMS     (8u)
#define OFF_STATUS  (10u)
#define OFF_DETAIL  (12u)
#define OFF_REPEAT  (13u)
#define OFF_CRC     (14u)

#define CRC_SPAN    (OFF_CRC)

/* Static, not locals: .stack is only 0x200 words, and m24m01e_write() already
 * puts a 258-word frame on it regardless of payload size. */
static uint8_t s_entry[ENTRY_LEN];
static uint8_t s_pending[ENTRY_LEN];

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)( v        & 0xFFu);
    p[1] = (uint8_t)((v >> 8)  & 0xFFu);
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)( v        & 0xFFu);
    p[1] = (uint8_t)((v >> 8)  & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((p[0] & 0xFFu) | ((uint16_t)(p[1] & 0xFFu) << 8));
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)(p[0] & 0xFFu)
         | ((uint32_t)(p[1] & 0xFFu) << 8)
         | ((uint32_t)(p[2] & 0xFFu) << 16)
         | ((uint32_t)(p[3] & 0xFFu) << 24);
}

static ndt_log_status_t map_dev(m24m01e_status_t s)
{
    switch (s) {
    case M24M01E_OK:         return NDT_LOG_OK;
    case M24M01E_ERR_PARAM:  return NDT_LOG_ERR_PARAM;
    case M24M01E_ERR_RANGE:  return NDT_LOG_ERR_RANGE;
    default:                 return NDT_LOG_ERR_IO;
    }
}

static uint32_t entry_addr(uint16_t index)
{
    return (uint32_t)NDT_LOG_BASE_ADDR + ((uint32_t)index * ENTRY_LEN);
}

static uint16_t crc16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint16_t b;

    for (i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)(p[i] & 0xFFu) << 8);

        for (b = 0u; b < 8u; b++) {
            crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                          : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

static bool entry_is_blank(const uint8_t *e)
{
    uint16_t i;

    for (i = 0u; i < ENTRY_LEN; i++) {
        if ((e[i] & 0xFFu) != 0xFFu) { return false; }
    }

    return true;
}

static bool entry_is_valid(const uint8_t *e)
{
    if ((e[OFF_MAGIC0]  & 0xFFu) != NDT_LOG_MAGIC0)  { return false; }
    if ((e[OFF_MAGIC1]  & 0xFFu) != NDT_LOG_MAGIC1)  { return false; }
    if ((e[OFF_VERSION] & 0xFFu) != NDT_LOG_VERSION) { return false; }
    if (get32(&e[OFF_SEQ]) == 0u)                    { return false; }

    return crc16(e, CRC_SPAN) == get16(&e[OFF_CRC]);
}

static ndt_log_status_t read_entry(ndt_log_t *lg, uint16_t index, uint8_t *out)
{
    return map_dev(m24m01e_read(lg->dev, entry_addr(index), out, ENTRY_LEN));
}

static ndt_log_status_t program(ndt_log_t *lg, uint16_t index,
                                const uint8_t *src)
{
    ndt_log_status_t rc;

    if (lg->down != 0u)                                    { return NDT_LOG_ERR_DOWN; }
    if (lg->writes >= NDT_LOG_MAX_WRITES_PER_BOOT)         { return NDT_LOG_ERR_BUDGET; }

    rc = map_dev(m24m01e_write(lg->dev, entry_addr(index), src, ENTRY_LEN));

    lg->writes++;
    lg->lastWriteMs = ndt_mcu_millis();

    if (rc != NDT_LOG_OK) { lg->down = 1u; }

    return rc;
}

static uint16_t ev_class(uint16_t event)
{
    switch (event) {
    case NDT_LOGEV_THERMAL_ENTER:
    case NDT_LOGEV_THERMAL_LEAVE:
    case NDT_LOGEV_THERMAL_CYCLE:
        return 1u;

    case NDT_LOGEV_SWEEP_DONE:
        return 2u;

    case NDT_LOGEV_EEPROM_FAIL:
        return 3u;

    case NDT_LOGEV_BOOT:
        return 4u;

    default:
        return 0u;
    }
}

static bool coalesces(const ndt_log_t *lg, uint16_t event, uint16_t detail)
{
    uint16_t cls;

    if (lg->valid == 0u)     { return false; }
    if (ev_class(event) == 0u) { return false; }

    cls = ev_class((uint16_t)(s_pending[OFF_EVENT] & 0xFFu));
    if (cls != ev_class(event)) { return false; }

    if (event == NDT_LOGEV_SWEEP_DONE) {
        return (uint16_t)(s_pending[OFF_DETAIL] & 0xFFu) == (detail & 0xFFu);
    }

    return true;
}

static void pending_bump_repeat(void)
{
    uint16_t r = (uint16_t)(s_pending[OFF_REPEAT] & 0xFFu);

    if (r < NDT_LOG_REPEAT_MAX) { r++; }

    s_pending[OFF_REPEAT] = (uint8_t)r;
    put16(&s_pending[OFF_CRC], crc16(s_pending, CRC_SPAN));
}

static void pending_build(uint16_t event, uint16_t detail,
                          uint16_t status_flags, uint32_t seq)
{
    uint16_t i;

    for (i = 0u; i < ENTRY_LEN; i++) { s_pending[i] = 0u; }

    s_pending[OFF_MAGIC0]  = NDT_LOG_MAGIC0;
    s_pending[OFF_MAGIC1]  = NDT_LOG_MAGIC1;
    s_pending[OFF_VERSION] = NDT_LOG_VERSION;
    s_pending[OFF_EVENT]   = (uint8_t)(event & 0xFFu);

    put32(&s_pending[OFF_SEQ], seq);

    put16(&s_pending[OFF_TMS],    (uint16_t)(ndt_mcu_millis() & 0xFFFFu));
    put16(&s_pending[OFF_STATUS], status_flags);

    s_pending[OFF_DETAIL] = (uint8_t)(detail & 0xFFu);
    s_pending[OFF_REPEAT] = 0u;

    put16(&s_pending[OFF_CRC], crc16(s_pending, CRC_SPAN));
}

ndt_log_status_t ndt_log_init(ndt_log_t *lg, m24m01e_t *dev)
{
    uint16_t i;
    uint16_t k;
    uint16_t newest    = 0u;
    uint16_t firstFree = NDT_LOG_ENTRIES;
    uint32_t max_seq   = 0u;
    bool     found     = false;

    if ((lg == NULL) || (dev == NULL)) { return NDT_LOG_ERR_PARAM; }

    lg->dev         = dev;
    lg->cursor      = 0u;
    lg->next_seq    = 1u;
    lg->writes      = 0u;
    lg->down        = 0u;
    lg->valid       = 0u;
    lg->pendSlot    = 0u;
    lg->pendDirty   = 0u;
    lg->lastWriteMs = ndt_mcu_millis();

    for (i = 0u; i < NDT_LOG_ENTRIES; i++) {
        ndt_mcu_wd_service();

        if (read_entry(lg, i, s_entry) != NDT_LOG_OK) {
            lg->down = 1u;
            return NDT_LOG_ERR_IO;
        }

        if (entry_is_blank(s_entry)) {
            if (firstFree == NDT_LOG_ENTRIES) { firstFree = i; }
            continue;
        }

        if (!entry_is_valid(s_entry)) {
            continue;
        }

        lg->valid++;

        if (get32(&s_entry[OFF_SEQ]) > max_seq) {
            max_seq = get32(&s_entry[OFF_SEQ]);
            newest  = i;
            found   = true;

            for (k = 0u; k < ENTRY_LEN; k++) {
                s_pending[k] = s_entry[k];
            }
        }
    }

    if (found) {
        lg->next_seq = max_seq + 1u;
        lg->pendSlot = newest;
        lg->cursor   = (uint16_t)((newest + 1u) % NDT_LOG_ENTRIES);
    } else {
        lg->cursor = (firstFree == NDT_LOG_ENTRIES) ? 0u : firstFree;
    }

    return NDT_LOG_OK;
}

ndt_log_status_t ndt_log_boot(ndt_log_t *lg, uint16_t status_flags)
{
    if (lg == NULL)     { return NDT_LOG_ERR_PARAM; }
    if (lg->down != 0u) { return NDT_LOG_ERR_DOWN; }

    if ((lg->valid != 0u) &&
        ((uint16_t)(s_pending[OFF_EVENT] & 0xFFu) == NDT_LOGEV_BOOT) &&
        ((get16(&s_pending[OFF_STATUS]) & STATUS_WD_RESET) != 0u) &&
        ((status_flags & STATUS_WD_RESET) != 0u))
    {
        pending_bump_repeat();
        lg->pendDirty = 0u;
        return program(lg, lg->pendSlot, s_pending);
    }

    return ndt_log_append(lg, NDT_LOGEV_BOOT, 0u, status_flags);
}

ndt_log_status_t ndt_log_append(ndt_log_t *lg, uint16_t event,
                                uint16_t detail, uint16_t status_flags)
{
    ndt_log_status_t rc;

    if (lg == NULL)                     { return NDT_LOG_ERR_PARAM; }
    if (lg->down != 0u)                 { return NDT_LOG_ERR_DOWN; }
    if ((event == 0u) || (event > 0x7Fu)) { return NDT_LOG_ERR_PARAM; }

    if (lg->writes >= NDT_LOG_MAX_WRITES_PER_BOOT) {
        return NDT_LOG_ERR_BUDGET;
    }

    if ((lg->writes == (NDT_LOG_MAX_WRITES_PER_BOOT - 1u)) &&
        (event != NDT_LOGEV_LOG_BUDGET))
    {
        event  = NDT_LOGEV_LOG_BUDGET;
        detail = 0u;
    }

    if (coalesces(lg, event, detail)) {
        if (ev_class(event) == 1u) {
            s_pending[OFF_EVENT] = (uint8_t)NDT_LOGEV_THERMAL_CYCLE;
        }

        s_pending[OFF_STATUS + 0u] = (uint8_t)( status_flags       & 0xFFu);
        s_pending[OFF_STATUS + 1u] = (uint8_t)((status_flags >> 8) & 0xFFu);

        pending_bump_repeat();
        lg->pendDirty = 1u;

        if ((uint32_t)(ndt_mcu_millis() - lg->lastWriteMs)
                < NDT_LOG_MIN_WRITE_MS) {
            return NDT_LOG_ERR_DEFERRED;
        }

        rc = program(lg, lg->pendSlot, s_pending);
        if (rc == NDT_LOG_OK) { lg->pendDirty = 0u; }

        return (rc == NDT_LOG_OK) ? NDT_LOG_ERR_DEFERRED : rc;
    }

    if (lg->pendDirty != 0u) {
        (void)program(lg, lg->pendSlot, s_pending);
        lg->pendDirty = 0u;

        if (lg->down != 0u) { return NDT_LOG_ERR_DOWN; }
    }

    pending_build(event, detail, status_flags, lg->next_seq);

    rc = program(lg, lg->cursor, s_pending);
    if (rc != NDT_LOG_OK) { return rc; }

    lg->pendSlot  = lg->cursor;
    lg->pendDirty = 0u;
    lg->cursor    = (uint16_t)((lg->cursor + 1u) % NDT_LOG_ENTRIES);
    lg->next_seq++;

    if (lg->valid < NDT_LOG_ENTRIES) { lg->valid++; }

    return NDT_LOG_OK;
}

ndt_log_status_t ndt_log_flush(ndt_log_t *lg)
{
    ndt_log_status_t rc;

    if (lg == NULL)         { return NDT_LOG_ERR_PARAM; }
    if (lg->down != 0u)     { return NDT_LOG_ERR_DOWN; }
    if (lg->pendDirty == 0u) { return NDT_LOG_OK; }

    if (lg->writes >= NDT_LOG_MAX_WRITES_PER_BOOT) {
        return NDT_LOG_ERR_BUDGET;
    }

    rc = program(lg, lg->pendSlot, s_pending);
    if (rc == NDT_LOG_OK) { lg->pendDirty = 0u; }

    return rc;
}

ndt_log_status_t ndt_log_to_stream(ndt_log_t *lg, uint16_t index,
                                   volatile uint16_t *out)
{
    ndt_log_status_t rc;
    uint16_t         slot = 0u;
    uint16_t         fetch;
    uint16_t         i;

    if ((lg == NULL) || (out == NULL)) { return NDT_LOG_ERR_PARAM; }

    for (i = 0u; i < NDT_LOG_STREAM_LEN; i++) { out[i] = 0u; }

    if (index >= NDT_LOG_ENTRIES) { return NDT_LOG_ERR_RANGE; }

    if (lg->down != 0u) {
        out[3] = NDT_LOG_FETCH_DOWN;
        return NDT_LOG_ERR_DOWN;
    }

    slot = (uint16_t)((lg->cursor + NDT_LOG_ENTRIES - 1u - index)
                      % NDT_LOG_ENTRIES);

    out[0] = (uint16_t)( index       & 0xFFu);
    out[1] = (uint16_t)((index >> 8) & 0xFFu);
    out[2] = (uint16_t)(slot         & 0xFFu);

    rc = read_entry(lg, slot, s_entry);
    if (rc != NDT_LOG_OK) {
        lg->down = 1u;
        out[3]   = NDT_LOG_FETCH_DOWN;
        return rc;
    }

    if (entry_is_blank(s_entry)) {
        fetch = NDT_LOG_FETCH_BLANK;
        rc    = NDT_LOG_ERR_BLANK;
    } else if (!entry_is_valid(s_entry)) {
        fetch = NDT_LOG_FETCH_CORRUPT;
        rc    = NDT_LOG_ERR_CORRUPT;
    } else {
        fetch = NDT_LOG_FETCH_OK;
        rc    = NDT_LOG_OK;
    }

    out[3] = fetch;

    for (i = 0u; i < ENTRY_LEN; i++) {
        out[4u + i] = (uint16_t)(s_entry[i] & 0xFFu);
    }

    return rc;
}

uint16_t ndt_log_count(const ndt_log_t *lg)
{
    return (lg != NULL) ? lg->valid : 0u;
}

const char *ndt_log_strerror(ndt_log_status_t s)
{
    switch (s) {
    case NDT_LOG_OK:          return "ok";
    case NDT_LOG_ERR_PARAM:   return "bad argument";
    case NDT_LOG_ERR_RANGE:   return "index out of range";
    case NDT_LOG_ERR_IO:      return "eeprom i/o error";
    case NDT_LOG_ERR_BLANK:   return "entry blank";
    case NDT_LOG_ERR_CORRUPT: return "entry corrupt";
    case NDT_LOG_ERR_DOWN:    return "log latched off";
    case NDT_LOG_ERR_BUDGET:  return "write budget spent";
    case NDT_LOG_ERR_DEFERRED: return "coalesced, not written";
    default:                  return "unknown";
    }
}
