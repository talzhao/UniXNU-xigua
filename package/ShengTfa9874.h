#ifndef SHENG_TFA9874_H
#define SHENG_TFA9874_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TFA9874_AMPS       2u
#define TFA9874_ADDR_LEFT  0x34u
#define TFA9874_ADDR_RIGHT 0x35u

/* STATUS_FLAGS0 (reg 0x10) */
#define TFA9874_REG_STATUS0    0x10u
#define TFA9874_STATUS0_VDDS   (1u << 0)
#define TFA9874_STATUS0_TDMERR (1u << 6)
#define TFA9874_STATUS0_NOCLK  (1u << 7)

/* STATUS_FLAGS1 (reg 0x11) */
#define TFA9874_REG_STATUS1    0x11u
#define TFA9874_STATUS1_PLLS   (1u << 6)
#define TFA9874_STATUS1_CLKS   (1u << 7)
#define TFA9874_STATUS1_SWS    (1u << 13)
#define TFA9874_STATUS1_AMPS   (1u << 14)
#define TFA9874_STATUS1_AREFS  (1u << 15)

typedef enum {
    TFA9874_OP_WRITE = 0, /* Full 16-bit BE register write */
    TFA9874_OP_RMW   = 1, /* 16-bit BE read-modify-write: (old & ~mask) | value */
    TFA9874_OP_DELAY = 2, /* Busy/sleep delay in microseconds */
} Tfa9874OpKind;

typedef struct {
    uint8_t  kind;
    uint8_t  reg;
    uint16_t mask;
    uint16_t value;
} Tfa9874Op;

/* GENI I2C RX puts first wire byte in [7:0], second wire byte in [15:8] */
static inline uint16_t tfa9874_wire_to_u16(uint32_t rx) {
    return (uint16_t)(((rx & 0xffu) << 8) | ((rx >> 8) & 0xffu));
}

static inline void tfa9874_encode_write(uint8_t reg, uint16_t val, uint8_t out[3]) {
    out[0] = reg;
    out[1] = (uint8_t)((val >> 8) & 0xffu);
    out[2] = (uint8_t)(val & 0xffu);
}

uint8_t          tfa9874_amp_address(unsigned amp);
const Tfa9874Op *tfa9874_init_ops(unsigned amp, size_t *count);
const Tfa9874Op *tfa9874_power_up_ops(unsigned amp, size_t *count);
const Tfa9874Op *tfa9874_power_down_ops(unsigned amp, size_t *count);

#ifdef __cplusplus
}
#endif

#endif /* SHENG_TFA9874_H */
