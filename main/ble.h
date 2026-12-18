/*
 * ble.h - BLE data transfer for the clicker logger
 *
 * Service 0xFFE0
 *   RX 0xFFE1 (write)   ASCII commands:  "L" list cal / "T" list trace
 *                                       "c<n>" send cal slot n
 *                                       "t<n>" send trace slot n
 *   TX 0xFFE2 (notify)  framed binary:
 *       0x02 META : [0x02][kind u8][total u32]      (kind 1=cal 2=trace)
 *       0x03 DATA : [0x03][offset u32][payload]     (payload <= ~235 B)
 *       0x04 END  : [0x04]
 *       0x05 CALLIST : [0x05][count u8][ (idx u8, seq u32) x count ]
 *       0x06 TRLIST  : [0x06][count u16][ bitmap 32 B ]
 *
 * The phone reassembles by offset and parses the raw partition bytes,
 * so the firmware never has to repack anything.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

bool ble_init(void);          /* start NimBLE + advertising; false if BT not compiled in */
bool ble_connected(void);
int  ble_mtu(void);
/* Stop the NimBLE host + controller (radio off) for autooff; resume restarts + advertises. */
bool ble_suspend(void);
bool ble_resume(void);
