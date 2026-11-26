#include <stddef.h>
#include "ndt_store.h"
#include "ndt_init.h"
#include "Hardware/Hal/ndt_mcu.h"

#define META_LEN        NDT_STORE_META_BYTES
#define STORE_MAGIC0    (0x4Eu)
#define STORE_MAGIC1    (0x45u)

#define STORE_VERSION   (0x03u)

/* Static, not a local: .stack is only 0x200 words. */
static uint8_t s_stage[NDT_STORE_PAGE_SIZE];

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

static ndt_store_status_t map_dev(m24m01e_status_t s)
{
    switch (s) {
    case M24M01E_OK:            return NDT_STORE_OK;
    case M24M01E_ERR_PARAM:     return NDT_STORE_ERR_PARAM;
    case M24M01E_ERR_RANGE:     return NDT_STORE_ERR_RANGE;
    default:                    return NDT_STORE_ERR_IO;
    }
}

static uint32_t slot_addr(uint16_t slot)
{
    return (uint32_t)slot * NDT_STORE_SLOT_BYTES;
}

static uint16_t env_checksum(const uint16_t *data)
{
    uint32_t sum = 0u;
    uint16_t i;

    for (i = 0u; i < NDT_REC_WINDOW; ++i) { sum += data[i]; }
    return (uint16_t)(sum & 0xFFFFu);
}

#define SAMPLES_PER_PAGE  (NDT_STORE_PAGE_SIZE / 2u)

static ndt_store_status_t write_data_page(ndt_store_t *st, uint16_t slot,
                                          uint16_t page, const uint16_t *data)
{
    uint16_t i;

    for (i = 0u; i < SAMPLES_PER_PAGE; ++i) {
        s_stage[2u * i]        = (uint8_t)( data[i]       & 0xFFu);
        s_stage[(2u * i) + 1u] = (uint8_t)((data[i] >> 8) & 0xFFu);
    }

    return map_dev(m24m01e_write(st->dev,
                                 slot_addr(slot) + NDT_STORE_DATA_OFFSET +
                                 ((uint32_t)page * NDT_STORE_PAGE_SIZE),
                                 s_stage, NDT_STORE_PAGE_SIZE));
}

static ndt_store_status_t read_data_page(ndt_store_t *st, uint16_t slot,
                                         uint16_t page, uint16_t *data)
{
    uint16_t i;
    ndt_store_status_t rc =
        map_dev(m24m01e_read(st->dev,
                             slot_addr(slot) + NDT_STORE_DATA_OFFSET +
                             ((uint32_t)page * NDT_STORE_PAGE_SIZE),
                             s_stage, NDT_STORE_PAGE_SIZE));
    if (rc != NDT_STORE_OK) { return rc; }

    for (i = 0u; i < SAMPLES_PER_PAGE; ++i) {
        data[i] = (uint16_t)((s_stage[2u * i] & 0xFFu) |
                  ((uint16_t)(s_stage[(2u * i) + 1u] & 0xFFu) << 8));
    }
    return NDT_STORE_OK;
}

static ndt_store_status_t read_meta(ndt_store_t *st, uint16_t slot,
                                    ndt_env_info_t *info, uint32_t *seq,
                                    uint16_t *checksum)
{
    uint8_t raw[META_LEN];
    ndt_store_status_t rc = map_dev(m24m01e_read(st->dev, slot_addr(slot),
                                                 raw, META_LEN));
    if (rc != NDT_STORE_OK) { return rc; }

    if ((raw[0] & 0xFFu) != STORE_MAGIC0 ||
        (raw[1] & 0xFFu) != STORE_MAGIC1 ||
        (raw[2] & 0xFFu) != STORE_VERSION)
    {
        return NDT_STORE_ERR_NOT_FOUND;
    }

    if (info != NULL) {
        info->cmd_id     = get16(&raw[4]);
        info->channel    = (uint16_t)(raw[6] & 0xFFu);
        info->trip_flags = (uint16_t)(raw[7] & 0xFFu);
        info->t_ns       = get32(&raw[8]);
        info->range_cm   = get16(&raw[12]);
        info->peak       = get16(&raw[14]);
        info->samples    = get16(&raw[16]);
        info->trig_index = get16(&raw[28]);
        info->valid      = 1u;
    }
    if (seq      != NULL) { *seq      = get32(&raw[20]); }
    if (checksum != NULL) { *checksum = get16(&raw[26]); }

    return NDT_STORE_OK;
}

ndt_store_status_t ndt_store_init(ndt_store_t *st, m24m01e_t *dev)
{
    uint32_t max_seq = 0u;
    int32_t  newest  = -1;
    int32_t  firstFree = -1;
    uint16_t s;

    if (st == NULL || dev == NULL) { return NDT_STORE_ERR_PARAM; }

    st->dev      = dev;
    st->cursor   = 0u;
    st->next_seq = 1u;

    for (s = 0u; s < NDT_STORE_SLOT_COUNT; ++s)
    {
        uint32_t seq;
        ndt_store_status_t rc = read_meta(st, s, NULL, &seq, NULL);

        ndt_mcu_wd_service();

        if (rc == NDT_STORE_ERR_NOT_FOUND) {
            if (firstFree < 0) { firstFree = (int32_t)s; }
            continue;
        }
        if (rc != NDT_STORE_OK) { return rc; }

        if (seq >= max_seq) { max_seq = seq; newest = (int32_t)s; }
    }

    st->next_seq = max_seq + 1u;

    if (newest >= 0) {
        st->cursor = (uint16_t)(((uint16_t)newest + 1u) % NDT_STORE_SLOT_COUNT);
    } else if (firstFree >= 0) {
        st->cursor = (uint16_t)firstFree;
    }

    return NDT_STORE_OK;
}

ndt_store_status_t ndt_store_save_record(ndt_store_t *st,
                                         const ndt_env_info_t *info,
                                         const uint16_t *data,
                                         uint16_t status_flags,
                                         uint16_t *slot)
{
    uint16_t target;
    uint16_t page;
    uint16_t i;
    ndt_store_status_t rc;

    if (st == NULL || st->dev == NULL || info == NULL || data == NULL) {
        return NDT_STORE_ERR_PARAM;
    }
    if (info->valid == 0u) { return NDT_STORE_ERR_EMPTY; }

    target = st->cursor;

    for (page = 0u; page < NDT_STORE_DATA_PAGES; ++page)
    {
        rc = write_data_page(st, target, page,
                             &data[(uint32_t)page * SAMPLES_PER_PAGE]);

        ndt_mcu_wd_service();

        if (rc != NDT_STORE_OK) { return rc; }
    }

    for (i = 0u; i < META_LEN; ++i) { s_stage[i] = 0u; }

    s_stage[0] = STORE_MAGIC0;
    s_stage[1] = STORE_MAGIC1;
    s_stage[2] = STORE_VERSION;
    put16(&s_stage[4], info->cmd_id);
    s_stage[6] = (uint8_t)(info->channel    & 0xFFu);
    s_stage[7] = (uint8_t)(info->trip_flags & 0xFFu);
    put32(&s_stage[8],  info->t_ns);
    put16(&s_stage[12], info->range_cm);
    put16(&s_stage[14], info->peak);
    put16(&s_stage[16], NDT_REC_WINDOW);
    put16(&s_stage[18], SAMPLE_PERIOD_NS);
    put32(&s_stage[20], st->next_seq);
    put16(&s_stage[24], status_flags);
    put16(&s_stage[26], env_checksum(data));
    put16(&s_stage[28], NDT_REC_PRE_SAMPLES);

    rc = map_dev(m24m01e_write(st->dev, slot_addr(target),
                               s_stage, META_LEN));
    ndt_mcu_wd_service();

    if (rc != NDT_STORE_OK) { return rc; }

    st->cursor = (uint16_t)((target + 1u) % NDT_STORE_SLOT_COUNT);
    st->next_seq++;

    if (slot != NULL) { *slot = target; }
    return NDT_STORE_OK;
}

ndt_store_status_t ndt_store_load_slot(ndt_store_t *st, uint16_t slot,
                                       ndt_env_info_t *info, uint16_t *data)
{
    uint16_t stored_ck;
    uint16_t i;
    ndt_store_status_t rc;

    if (st == NULL || st->dev == NULL || info == NULL) {
        return NDT_STORE_ERR_PARAM;
    }
    if (slot >= NDT_STORE_SLOT_COUNT) { return NDT_STORE_ERR_RANGE; }

    rc = read_meta(st, slot, info, NULL, &stored_ck);
    if (rc != NDT_STORE_OK) { return rc; }

    if (data == NULL) { return NDT_STORE_OK; }

    for (i = 0u; i < NDT_STORE_DATA_PAGES; ++i) {
        rc = read_data_page(st, slot, i,
                            &data[(uint32_t)i * SAMPLES_PER_PAGE]);
        ndt_mcu_wd_service();
        if (rc != NDT_STORE_OK) { return rc; }
    }

    return (env_checksum(data) == stored_ck) ? NDT_STORE_OK
                                             : NDT_STORE_ERR_CORRUPT;
}

void ndt_store_summary_to_stream(const ndt_sweep_result_t *res,
                                 uint16_t status_flags,
                                 uint16_t save_first_slot,
                                 uint16_t save_count,
                                 volatile uint16_t *out)
{
    uint16_t i;

    if (res == NULL || out == NULL) { return; }

    out[0]  = (uint16_t)( res->cmd_id              & 0xFFu);
    out[1]  = (uint16_t)((res->cmd_id        >> 8) & 0xFFu);
    out[2]  = (uint16_t)( status_flags             & 0xFFu);
    out[3]  = (uint16_t)((status_flags       >> 8) & 0xFFu);
    out[4]  = (uint16_t)( res->count               & 0xFFu);
    out[5]  = (uint16_t)((res->count         >> 8) & 0xFFu);
    out[6]  = (uint16_t)( res->early               & 0xFFu);
    out[7]  = (uint16_t)((res->early         >> 8) & 0xFFu);
    out[8]  = (uint16_t)( res->timedout            & 0xFFu);
    out[9]  = (uint16_t)((res->timedout      >> 8) & 0xFFu);
    out[10] = (uint16_t)( res->missed            & 0xFFu);
    out[11] = (uint16_t)((res->missed      >> 8) & 0xFFu);
    out[12] = (uint16_t)( res->channels_done       & 0xFFu);
    out[13] = (uint16_t)((res->channels_done >> 8) & 0xFFu);

    for (i = 0u; i < NDT_CH_COUNT; i++) {
        out[14u + i] = (uint16_t)(res->per_ch[i] & 0xFFu);
    }

    out[22] = (uint16_t)( (uint16_t)SAMPLE_PERIOD_NS        & 0xFFu);
    out[23] = (uint16_t)(((uint16_t)SAMPLE_PERIOD_NS  >> 8) & 0xFFu);

    out[24] = (uint16_t)( save_first_slot       & 0xFFu);
    out[25] = (uint16_t)((save_first_slot >> 8) & 0xFFu);
    out[26] = (uint16_t)( save_count           & 0xFFu);
    out[27] = (uint16_t)((save_count     >> 8) & 0xFFu);
}

void ndt_store_info_to_stream(const ndt_env_info_t *info,
                              volatile uint16_t *out)
{
    if (info == NULL || out == NULL) { return; }

    out[0]  = (uint16_t)( info->cmd_id            & 0xFFu);
    out[1]  = (uint16_t)((info->cmd_id      >> 8) & 0xFFu);
    out[2]  = (uint16_t)( info->channel           & 0xFFu);
    out[3]  = (uint16_t)( info->valid             & 0xFFu);
    out[4]  = (uint16_t)( info->t_ns              & 0xFFu);
    out[5]  = (uint16_t)((info->t_ns        >> 8) & 0xFFu);
    out[6]  = (uint16_t)((info->t_ns       >> 16) & 0xFFu);
    out[7]  = (uint16_t)((info->t_ns       >> 24) & 0xFFu);
    out[8]  = (uint16_t)( info->range_cm          & 0xFFu);
    out[9]  = (uint16_t)((info->range_cm    >> 8) & 0xFFu);
    out[10] = (uint16_t)( info->peak              & 0xFFu);
    out[11] = (uint16_t)((info->peak        >> 8) & 0xFFu);
    out[12] = (uint16_t)( info->trip_flags        & 0xFFu);
    out[13] = 0u;

    out[14] = (uint16_t)( info->samples           & 0xFFu);
    out[15] = (uint16_t)((info->samples     >> 8) & 0xFFu);
    out[16] = (uint16_t)( info->trig_index        & 0xFFu);
    out[17] = (uint16_t)((info->trig_index  >> 8) & 0xFFu);
}

const char *ndt_store_strerror(ndt_store_status_t s)
{
    switch (s) {
    case NDT_STORE_OK:            return "ok";
    case NDT_STORE_ERR_PARAM:     return "invalid parameter";
    case NDT_STORE_ERR_RANGE:     return "slot out of range";
    case NDT_STORE_ERR_IO:        return "eeprom i/o error";
    case NDT_STORE_ERR_NOT_FOUND: return "record not found";
    case NDT_STORE_ERR_CORRUPT:   return "record checksum mismatch";
    case NDT_STORE_ERR_EMPTY:     return "no valid envelopes to save";
    default:                      return "unknown";
    }
}
