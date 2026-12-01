// Wokwi custom chip: sine signal generator for the ADC "oscilloscope" (lesson 45).
// OUT = offset + amplitude * sin(2*pi*f*t), clamped to 0..3.3 V, updated every 100 us of sim time.
#include "wokwi-api.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
  pin_t out;
  uint32_t attr_f, attr_a, attr_o;
} chip_state_t;

static void tick(void *user_data) {
  chip_state_t *c = (chip_state_t *)user_data;
  const double t = get_sim_nanos() / 1e9;
  double v = attr_read_float(c->attr_o) + attr_read_float(c->attr_a) * sin(2.0 * M_PI * attr_read_float(c->attr_f) * t);
  if (v < 0) v = 0;
  if (v > 3.3) v = 3.3;
  pin_dac_write(c->out, (float)v);
}

void chip_init(void) {
  chip_state_t *c = malloc(sizeof(chip_state_t));
  memset(c, 0, sizeof(*c));
  c->out = pin_init("OUT", ANALOG);
  c->attr_f = attr_init_float("frequency", 5.0);
  c->attr_a = attr_init_float("amplitude", 1.0);
  c->attr_o = attr_init_float("offset", 1.5);
  const timer_config_t cfg = { .callback = tick, .user_data = c };
  timer_start(timer_init(&cfg), 100, true);
}
