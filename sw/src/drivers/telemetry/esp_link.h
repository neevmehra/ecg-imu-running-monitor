#ifndef ESP_LINK_H
#define ESP_LINK_H

#include "../../common/telemetry_protocol.h"

void ESPLink_Init(void);
void ESPLink_SendFrame(const TelemetryFrame *frame);
void ESPLink_SendStatus(const char *status);

#endif
