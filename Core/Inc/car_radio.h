#ifndef CAR_RADIO_H
#define CAR_RADIO_H

#include "car_control.h"

void Radio_Start(void);
void Radio_Poll(void);
CarControl Radio_Read(void);
bool Radio_TakeArmHome(void);

#endif
