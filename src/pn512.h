/* NXP PN512 NFC front end, as the Tamagotchi 4U drives it over its UART. */
#ifndef PN512_H
#define PN512_H

#include <stdint.h>

#define PN_FRAME_MAX 280 /* a frame can run past the 64-byte FIFO when the host keeps it fed */

/* a frame on the air, from one PN512 to the other */
typedef struct {
  uint8_t data[PN_FRAME_MAX];
  uint8_t len;
  uint8_t bits;          /* valid bits in the last byte, 0 = 8 */
} pn_frame_t;

typedef struct {
  uint8_t reg[64];
  uint8_t fifo[64];
  uint8_t fn;            /* bytes in the FIFO */
  uint8_t addr, want_data;
  uint8_t out[128];      /* UART bytes on the way back to the host */
  uint8_t on, oh;        /* count, read index */
  uint8_t cfg[25];       /* Config command memory (target NFCID, SENS_RES...) */
  uint8_t rid[10];       /* GenerateRandomID's NFCID */
  uint8_t state;         /* PN_* below */
  uint8_t selected;      /* target: activated by an initiator */
  uint8_t ext_rf;        /* another device's RF field is on */
  uint64_t clock;        /* 13.56 MHz ticks run */
  uint32_t timer_left;   /* 13.56 MHz ticks until TimerIRq, 0 = stopped */
  pn_frame_t tx;         /* the frame last sent */
  uint8_t tx_ready;
} pn512_t;

enum { PN_IDLE, PN_TX_WAIT, PN_RX_WAIT, PN_AUTOCOLL, PN_TARGET_RX };

void pn_reset(pn512_t *p);
/* one byte from the host UART */
void pn_uart_in(pn512_t *p, uint8_t b);
/* reply bytes for the host */
int pn_uart_out(pn512_t *p, uint8_t *b);
/* the IRQ pin (active level as configured) */
int pn_irq(const pn512_t *p);
/* advance the PN512's own timer by `ticks` of its 13.56 MHz clock */
void pn_tick(pn512_t *p, uint32_t ticks);

/* the air: the RF field it keeps on, the frame it just sent (once), whether
   it is waiting for one, a frame arriving, another device's field */
int pn_field(const pn512_t *p);
int pn_pop_tx(pn512_t *p, pn_frame_t *f);
int pn_listening(const pn512_t *p);
void pn_rx_frame(pn512_t *p, const pn_frame_t *f);
void pn_ext_field(pn512_t *p, int on);

#endif
