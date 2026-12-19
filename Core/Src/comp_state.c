#include "comp_state.h"

volatile gray_t gray_state;
volatile Motion_t motion;
volatile Phase_t phase;
volatile System_t system;
volatile Model_t model;
volatile TrackField_t track_field = FIELD_BLUE;
volatile uint8_t finish_locked = 0u;
