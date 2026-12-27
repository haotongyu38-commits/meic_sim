#ifndef MEIC_V2_H
#define MEIC_V2_H
/* C99 reference codec. Do not map a UART buffer to a packed struct.
 * The motor task MUST separately enforce arming, action IDs and the watchdog.
 * See docs/SERIAL.md. No lift or wheel actuation is implemented here. */
#include <stdint.h>
#include <string.h>

enum { MEIC_CMD_LEN = 22, MEIC_STATE_LEN = 27 };
enum { MEIC_STOP, MEIC_DRIVE, MEIC_STAIRS, MEIC_LEDGE, MEIC_RAMP_UP, MEIC_RAMP_DOWN,
       MEIC_LEFT, MEIC_RIGHT, MEIC_ACQUIRE, MEIC_PLACE, MEIC_STAIRS_DOWN, MEIC_LEDGE_DOWN };
enum { MEIC_ENABLE=1, MEIC_BRAKE=2, MEIC_REQUEST=4, MEIC_EXECUTE=8, MEIC_HEADING=16, MEIC_TERRAIN=32 };
enum { MEIC_READY=1, MEIC_ESTOP=2, MEIC_HOLDING=4, MEIC_BRAKE_OK=8, MEIC_UP_OK=16, MEIC_DOWN_OK=32 };
enum { MEIC_IDLE, MEIC_RUNNING, MEIC_SUCCEEDED, MEIC_FAILED };

typedef struct {
    uint32_t task;
    uint16_t seq;
    int16_t vx, vy; /* mm/s, +forward, +left */
    uint8_t flag, bits;
} meic_cmd_t;

typedef struct {
    uint8_t buf[MEIC_CMD_LEN], n, synced;
    uint16_t last;
} meic_rx_t;

static inline uint16_t meic_crc(const uint8_t *p, unsigned len) {
    uint16_t crc = 0xffffu;
    while (len--) {
        crc ^= (uint16_t)*p++ << 8;
        for (int i=0; i<8; ++i)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}
static inline uint16_t meic_get16(const uint8_t *p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static inline int16_t meic_signed(const uint8_t *p) {
    int32_t v = meic_get16(p);
    return (int16_t)(v >= 32768 ? v-65536 : v);
}
static inline void meic_put16(uint8_t *p, uint16_t x) {
    p[0] = (uint8_t)x; p[1] = (uint8_t)(x >> 8);
}
static inline void meic_put32(uint8_t *p, uint32_t x) {
    meic_put16(p, (uint16_t)x); meic_put16(p+2, (uint16_t)(x >> 16));
}

static inline int meic_decode(const uint8_t *p, meic_cmd_t *out) {
    if (memcmp(p, "MEIC\x02\x01\x0a\x00", 8) || meic_crc(p+4,16) != meic_get16(p+20))
        return 0;
    meic_cmd_t c;
    c.seq = meic_get16(p+8);
    c.task = meic_get16(p+10) | ((uint32_t)meic_get16(p+12) << 16);
    c.vx = meic_signed(p+14); c.vy = meic_signed(p+16);
    c.flag = p[18]; c.bits = p[19];
    int moving = c.vx || c.vy;
    int climb = c.flag == MEIC_STAIRS || c.flag == MEIC_LEDGE ||
                c.flag == MEIC_STAIRS_DOWN || c.flag == MEIC_LEDGE_DOWN;
    int ramp = c.flag == MEIC_RAMP_UP || c.flag == MEIC_RAMP_DOWN;
    int action = climb || c.flag == MEIC_ACQUIRE || c.flag == MEIC_PLACE;
    if (c.flag > MEIC_LEDGE_DOWN || action != (c.task != 0) ||
        (moving && !climb && !ramp && c.flag != MEIC_DRIVE) ||
        (moving && action && !(c.bits & MEIC_EXECUTE)) ||
        (climb && (c.vx < 0 || c.vx > 160 || c.vy < -35 || c.vy > 35)) ||
        (ramp && (c.vx < 0 || c.vx > 360 || c.vy < -100 || c.vy > 100)) ||
        c.vx < -10000 || c.vx > 10000 || c.vy < -10000 || c.vy > 10000)
        return 0;
    uint8_t bits = c.flag == MEIC_STOP ? MEIC_BRAKE : MEIC_ENABLE;
    if (climb || ramp) bits |= MEIC_TERRAIN | MEIC_HEADING;
    if (c.flag == MEIC_DRIVE) bits |= MEIC_HEADING;
    if (action) bits |= (c.bits & MEIC_EXECUTE) ? MEIC_EXECUTE : MEIC_REQUEST;
    if (bits != c.bits) return 0;
    *out = c;
    return 1;
}

/* Zero-initialize rx on boot and after a watchdog trip. First accepted frame
 * must be STOP. A duplicate must not feed the watchdog. */
static inline int meic_push(meic_rx_t *rx, uint8_t byte, meic_cmd_t *out) {
    rx->buf[rx->n++] = byte;
    if (rx->n < MEIC_CMD_LEN) return 0;
    meic_cmd_t c;
    if (!meic_decode(rx->buf, &c)) {
        memmove(rx->buf, rx->buf+1, --rx->n);
        return 0;
    }
    rx->n = 0;
    uint16_t step = (uint16_t)(c.seq-rx->last);
    if (rx->synced ? (!step || step >= 0x8000u) : c.flag != MEIC_STOP) return 0;
    rx->synced = 1; rx->last = c.seq;
    *out = c;
    return 1;
}

static inline void meic_status(uint8_t *p, uint16_t seq, uint8_t bits, uint8_t status,
                               uint32_t task, int32_t remaining, uint8_t echo,
                               uint16_t ack_seq, uint16_t fault) {
    memcpy(p, "MEIC\x02\x81\x0f\x00", 8);
    meic_put16(p+8,seq);
    p[10]=bits; p[11]=status;
    meic_put32(p+12,task); meic_put32(p+16,(uint32_t)remaining);
    p[20]=echo;
    meic_put16(p+21,ack_seq); meic_put16(p+23,fault);
    meic_put16(p+25,meic_crc(p+4,21));
}
#endif
