#ifndef AMR_BT_H
#define AMR_BT_H

#include <stdbool.h>
#include <stdint.h>

/* HC-04 / HC-05 link on USART3 (PB10 = TX, PC11 = RX, 9600 8N1).
 *
 * The trial hands out a start cell and an exit cell that are not known when
 * the firmware is built, so the operator has to type them in. The link also
 * mirrors the telemetry line once a second. */
typedef enum {
    AMR_BT_NONE = 0,
    AMR_BT_GO,
    AMR_BT_STOP,
    AMR_BT_RESET,
    AMR_BT_SET_START,
    AMR_BT_SET_GOAL,
    AMR_BT_FORWARD,
    AMR_BT_TURN,
    AMR_BT_COURSE,
    AMR_BT_VIEW,
    AMR_BT_CAL,
    AMR_BT_PULSE,
    AMR_BT_KNOB,
    AMR_BT_DUMP,
    AMR_BT_MAPBT,
    AMR_BT_QPUSH,
    AMR_BT_QCLEAR,
    AMR_BT_QRUN
} AmrBtCommand;

void amr_bt_init(void);

/* Also accept the same commands on the ST-Link virtual COM port (USART2 RX),
 * so a laptop can drive a run over the single USB cable. */
void amr_cmd_init_vcp(void);

/* Drain the receiver, return one command per call (AMR_BT_NONE when idle). */
AmrBtCommand amr_bt_poll(float *x, float *y);

void amr_bt_write(const char *text);
void amr_bt_write_async(const char *text);

/* Bytes the asynchronous transmit ring can still accept. */
unsigned amr_bt_tx_free(void);

/* Optional: mirror every VCP line to the Bluetooth link. */
void amr_bt_set_mirror(bool on);
bool amr_bt_mirror(void);

#endif
