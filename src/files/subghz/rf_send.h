#ifndef __RF_SEND_H__
#define __RF_SEND_H__

#include <string>
#include "structs.h"

void sendCustomRF();
// bool txSubFile(FS *fs, String filepath);
bool txSubFile(String filepath);

void sendRfCommand(struct RfCodes rfcode);
void RCSwitch_send(uint64_t data, unsigned int bits, int pulse = 0, int protocol = 1, int repeat = 10);

void RCSwitch_RAW_Bit_send(RfCodes data);
void RCSwitch_RAW_send(int *ptrtransmittimings);

#define LED 2
#define RXLED 1
#define LED_ON HIGH
#define LED_OFF LOW

#endif
