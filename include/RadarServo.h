#ifndef RADARSERVO_H
#define RADARSERVO_H

#include <stdint.h>

#define RADAR_CENTER_US 1530U
#define RADAR_MIN_US 830U
#define RADAR_MAX_US 2230U

#define RADAR_LEFT_US RADAR_MAX_US
#define RADAR_RIGHT_US RADAR_MIN_US
#define RADAR_LEFT_INNER_US 1880U
#define RADAR_RIGHT_INNER_US 1180U

void RadarServo_Init(void);
void RadarServo_SetPulse(uint16_t pulse_us);

#endif
