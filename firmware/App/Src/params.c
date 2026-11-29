#include "params.h"

#include <stdbool.h>
#include <string.h>

#include "main.h"

#define PARAMS_MAGIC   0x464F4331UL // "FOC1"
#define PARAMS_VERSION 1U           // change when params_calib_t changes

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size; // sizeof(params_calib_t), second guard against a changed layout
    params_calib_t data;
    uint32_t crc;  // CRC-32 of everything above
    uint32_t pad;
} record_t;

_Static_assert(sizeof(record_t) % 8U == 0U, "Flash is written in 64-bit double words");
_Static_assert(sizeof(record_t) <= FLASH_PAGE_SIZE, "record must fit in one page");

extern uint32_t _sidata; // linker: Flash copy of .data, the last thing the startup code reads from Flash
extern uint32_t _sdata;
extern uint32_t _edata;

static bool room_ok;

static uint32_t crc32(const uint8_t *p, uint32_t n)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t k = 0U; k < n; k++)
    {
        crc ^= p[k];
        for (uint32_t b = 0U; b < 8U; b++)
        {
            crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320UL : crc >> 1; // reflected CRC-32, same as zlib
        }
    }
    return ~crc;
}

static uint32_t record_crc(const record_t *r)
{
    return crc32((const uint8_t *)r, (uint32_t)offsetof(record_t, crc));
}

mod_status_t params_init(void)
{
    uint32_t code_end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
    room_ok = code_end <= PARAMS_FLASH_ADDR;
    return room_ok ? MOD_OK : MOD_FAIL;
}

params_status_t params_load(params_calib_t *out)
{
    record_t r;
    memcpy(&r, (const void *)PARAMS_FLASH_ADDR, sizeof(r));
    if (r.magic != PARAMS_MAGIC)
    {
        return PARAMS_EMPTY;
    }
    if (r.version != PARAMS_VERSION || r.size != sizeof(params_calib_t))
    {
        return PARAMS_BAD_VERSION;
    }
    if (r.crc != record_crc(&r))
    {
        return PARAMS_BAD_CRC;
    }
    *out = r.data;
    return PARAMS_OK;
}

params_status_t params_save(const params_calib_t *in)
{
    if (!room_ok)
    {
        return PARAMS_NO_ROOM;
    }
    record_t r;
    memset(&r, 0, sizeof(r)); // padding bytes too: they go into the CRC
    r.magic = PARAMS_MAGIC;
    r.version = PARAMS_VERSION;
    r.size = (uint16_t)sizeof(params_calib_t);
    r.data = *in;
    r.crc = record_crc(&r);

    FLASH_EraseInitTypeDef erase = { .TypeErase = FLASH_TYPEERASE_PAGES, .Banks = FLASH_BANK_1,
                                     .Page = PARAMS_FLASH_PAGE, .NbPages = 1U };
    uint32_t bad_page = 0U;
    bool ok = true;
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS); // an old error flag would block the next operation
    if (HAL_FLASHEx_Erase(&erase, &bad_page) != HAL_OK)
    {
        ok = false;
    }
    for (uint32_t off = 0U; ok && off < sizeof(r); off += 8U)
    {
        uint64_t dw;
        memcpy(&dw, (const uint8_t *)&r + off, 8U);
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, PARAMS_FLASH_ADDR + off, dw) == HAL_OK;
    }
    HAL_FLASH_Lock();

    if (!ok || memcmp(&r, (const void *)PARAMS_FLASH_ADDR, sizeof(r)) != 0)
    {
        return PARAMS_FLASH_ERR;
    }
    return PARAMS_OK;
}

const char *params_status_str(params_status_t s)
{
    switch (s)
    {
    case PARAMS_OK:          return "OK";
    case PARAMS_EMPTY:       return "empty (nothing saved)";
    case PARAMS_BAD_VERSION: return "saved by other firmware layout, run 'calib start' + 'calib save'";
    case PARAMS_BAD_CRC:     return "damaged (CRC), run 'calib start' + 'calib save'";
    case PARAMS_FLASH_ERR:   return "Flash erase/write failed";
    case PARAMS_NO_ROOM:     return "code overlaps the params page, check the linker script";
    default:                 return "?";
    }
}

/*
Register legend: none touched directly, HAL does it (FLASH_KEYR unlock keys, FLASH_CR PER/PNB/STRT/PG, FLASH_SR BSY/errors).
RM0440 Rev 9 https://www.st.com/resource/en/reference_manual/rm0440.pdf, chapter 5 (category 2 = G431):
  5.3.1 p.189  organization, Ctrl+F "Page size of 2 Kbytes"
  5.3.5 p.194  CPU waits while Flash is busy, Ctrl+F "stalls the bus"
  5.3.6 p.195  page erase sequence
  5.3.7 p.196  programming, Ctrl+F "It is only possible to program double word"
*/
