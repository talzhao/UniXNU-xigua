#include "ShengTfa9874.h"

#define TFA_WR(r, v) \
    { TFA9874_OP_WRITE, (uint8_t)(r), 0xffffu, (uint16_t)(v) }

#define TFA_BF(r, hi, lo, v) \
    { TFA9874_OP_RMW, (uint8_t)(r), \
      (uint16_t)((((1u << ((hi) - (lo) + 1u)) - 1u) << (lo)) & 0xffffu), \
      (uint16_t)((((uint32_t)(v) << (lo)) & (((1u << ((hi) - (lo) + 1u)) - 1u) << (lo))) & 0xffffu) }

#define TFA_US(us) \
    { TFA9874_OP_DELAY, 0u, 0u, (uint16_t)(us) }

/*
 * Factory init & speaker/speakerR profile extracted from OnePlus Ace 2 Pro
 * /odm/firmware/tfa98xx.cnt (NXP TFA9874, customer=OPPO, Secondary MI2S 48kHz 24-bit 2ch).
 */
#define TFA9874_COMMON_UNLOCK_AND_TDM(s26_hi, s27_lo, s26_lo, s26_mid, g61, g70, g76) \
    /* Unlock protected registers */                                                   \
    TFA_WR(0x0f, 0x5a6b),                                                              \
    TFA_WR(0xa1, 0x005a),                                                              \
    TFA_WR(0xa0, 0x005a),                                                              \
    /* TDM / MI2S interface */                                                         \
    TFA_BF(0x20, 15, 12, 0x02),                                                        \
    TFA_BF(0x21,  8,  4, 0x1f),                                                        \
    TFA_BF(0x22,  6,  2, 0x1f),                                                        \
    TFA_BF(0x23,  3,  3, 0x01),                                                        \
    TFA_BF(0x23,  4,  4, 0x00),                                                        \
    TFA_BF(0x23,  1,  1, 0x01),                                                        \
    TFA_BF(0x26, 15, 12, (s26_hi)),                                                    \
    TFA_BF(0x27,  3,  0, (s27_lo)),                                                    \
    TFA_BF(0x26,  3,  0, (s26_lo)),                                                    \
    TFA_BF(0x26,  7,  4, (s26_mid)),                                                   \
    /* Clock & amplifier core */                                                       \
    TFA_BF(0x02,  4,  4, 0x00),                                                        \
    TFA_BF(0x02, 10,  5, 0x16),                                                        \
    TFA_BF(0x04,  1,  0, 0x00),                                                        \
    TFA_BF(0x61,  9,  6, (g61)),                                                       \
    TFA_BF(0x61,  5,  2, 0x0f),                                                        \
    TFA_BF(0x68,  2,  0, 0x03),                                                        \
    TFA_BF(0x68,  4,  3, 0x01),                                                        \
    TFA_BF(0x68,  6,  5, 0x02),                                                        \
    /* Protection, boost & power (full match to /odm/firmware/tfa98xx.cnt) */           \
    TFA_BF(0x52, 12,  5, 0xbe),                                                        \
    TFA_BF(0x87,  9,  9, 0x00),                                                        \
    TFA_BF(0x65,  5,  0, 0x01),                                                        \
    TFA_BF(0x53,  5,  5, 0x01),                                                        \
    TFA_BF(0x64, 15, 14, 0x00),                                                        \
    TFA_BF(0x56,  9,  9, 0x00),                                                        \
    TFA_BF(0x6f,  2,  0, 0x05),                                                        \
    TFA_BF(0x6f,  9,  7, 0x01),                                                        \
    TFA_BF(0x70,  8,  7, 0x03),                                                        \
    TFA_BF(0x74,  3,  3, 0x01),                                                        \
    TFA_BF(0x74, 13,  9, 0x08),                                                        \
    TFA_BF(0x75, 15, 15, 0x01),                                                        \
    TFA_BF(0x74, 15, 15, 0x00),                                                        \
    TFA_BF(0x80,  1,  0, 0x00),                                                        \
    TFA_BF(0x83,  5,  0, 0x19),                                                        \
    TFA_BF(0x83, 10,  6, 0x1e),                                                        \
    TFA_BF(0x84,  8,  5, 0x04),                                                        \
    TFA_BF(0x51,  5,  5, 0x00),                                                        \
    TFA_BF(0x58,  8,  4, 0x01),                                                        \
    TFA_BF(0x6f,  5,  5, 0x01),                                                        \
    TFA_BF(0x85,  1,  1, 0x01),                                                        \
    TFA_BF(0x85,  3,  3, 0x00),                                                        \
    TFA_BF(0x85,  4,  4, 0x00),                                                        \
    TFA_BF(0x88,  1,  0, 0x02),                                                        \
    TFA_BF(0x84,  4,  4, 0x00),                                                        \
    TFA_BF(0xc4, 13, 13, 0x00),                                                        \
    TFA_BF(0xb0,  5,  5, 0x00),                                                        \
    TFA_BF(0x70,  6,  3, (g70)),                                                       \
    TFA_BF(0x74,  8,  4, 0x0a),                                                        \
    TFA_BF(0x75,  7,  3, 0x05),                                                        \
    TFA_BF(0x75, 12,  8, 0x10),                                                        \
    TFA_BF(0x76,  8,  3, 0x1e),                                                        \
    TFA_BF(0x76, 14,  9, (g76)),                                                       \
    /* speaker / speakerR profile */                                                   \
    TFA_BF(0x64, 15, 14, 0x00),                                                        \
    TFA_BF(0x23,  1,  1, 0x01),                                                        \
    TFA_BF(0x00,  4,  4, 0x01),                                                        \
    TFA_BF(0x61,  9,  6, (g61)),                                                       \
    TFA_BF(0x02,  4,  4, 0x00),                                                        \
    TFA_BF(0x62, 15, 14, 0x00)

static const Tfa9874Op kInitLeft[] = {
    TFA9874_COMMON_UNLOCK_AND_TDM(0x0, 0x1, 0x0, 0x1, 0x7, 0xa, 0x26),
};

static const Tfa9874Op kInitRight[] = {
    TFA9874_COMMON_UNLOCK_AND_TDM(0x1, 0x0, 0x1, 0x0, 0x5, 0xb, 0x37),
};

static const Tfa9874Op kPowerUp[] = {
    TFA_BF(0x00, 0, 0, 0x0), /* Clear PWDN */
    TFA_US(10000),           /* Wait for TDM/PLL clocks to settle */
    TFA_BF(0x00, 4, 4, 0x1), /* Set AMPE */
    TFA_BF(0x01, 2, 2, 0x1), /* Set MANSCONF */
    TFA_US(25000),           /* Wait for STATUS0.AMPS (bit 14) */
};

static const Tfa9874Op kPowerDown[] = {
    TFA_BF(0x00, 4, 4, 0x0), /* Clear AMPE */
    TFA_BF(0x00, 0, 0, 0x1), /* Set PWDN */
    TFA_US(2000),
};

uint8_t tfa9874_amp_address(unsigned amp) {
    return (amp == 0u) ? TFA9874_ADDR_LEFT : TFA9874_ADDR_RIGHT;
}

const Tfa9874Op *tfa9874_init_ops(unsigned amp, size_t *count) {
    if (amp == 0u) {
        *count = sizeof(kInitLeft) / sizeof(kInitLeft[0]);
        return kInitLeft;
    }
    *count = sizeof(kInitRight) / sizeof(kInitRight[0]);
    return kInitRight;
}

const Tfa9874Op *tfa9874_power_up_ops(unsigned amp, size_t *count) {
    (void)amp;
    *count = sizeof(kPowerUp) / sizeof(kPowerUp[0]);
    return kPowerUp;
}

const Tfa9874Op *tfa9874_power_down_ops(unsigned amp, size_t *count) {
    (void)amp;
    *count = sizeof(kPowerDown) / sizeof(kPowerDown[0]);
    return kPowerDown;
}
