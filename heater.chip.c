// Wokwi custom chip: a heater with thermal inertia and a temperature sensor (lesson 55, PID).
// PWM (input): heater power = measured duty cycle of the signal (0..1).
// TEMP (output, analog): 10 mV per °C, like an LM35 (25 °C -> 0.25 V).
// Model (first order + dead time), updated every 10 ms of simulation time:
//   dT/dt = (gain * duty(t - delay) - (T - ambient)) / tau
#include "wokwi-api.h"
#include <stdlib.h>
#include <string.h>

#define STEP_US   10000
#define HIST      128           // up to 1.28 s of dead time

typedef struct {
  pin_t pwm, out;
  uint32_t a_amb, a_gain, a_tau, a_delay;
  uint64_t last_edge, win_start;
  double   high_ns;
  bool     level;
  double   hist[HIST];
  int      head;
  double   temp;
} chip_t;

static void pwm_changed(void *ud, pin_t pin, uint32_t value) {
  chip_t *c = ud;
  const uint64_t now = get_sim_nanos();
  if (c->level) c->high_ns += (double)(now - c->last_edge);
  c->last_edge = now;
  c->level = value;
}

static void step(void *ud) {
  chip_t *c = ud;
  const uint64_t now = get_sim_nanos();
  if (c->level) c->high_ns += (double)(now - c->last_edge);
  c->last_edge = now;
  const double win = (double)(now - c->win_start);
  double duty = win > 0 ? c->high_ns / win : 0;
  if (duty < 0) duty = 0; if (duty > 1) duty = 1;
  c->high_ns = 0;
  c->win_start = now;

  c->head = (c->head + 1) % HIST;
  c->hist[c->head] = duty;
  int lag = (int)(attr_read_float(c->a_delay) * 1e6 / STEP_US + 0.5);
  if (lag >= HIST) lag = HIST - 1;
  const double d = c->hist[(c->head - lag + HIST) % HIST];

  const double amb = attr_read_float(c->a_amb);
  const double tau = attr_read_float(c->a_tau);
  const double dt  = STEP_US / 1e6;
  c->temp += dt * (attr_read_float(c->a_gain) * d - (c->temp - amb)) / (tau > 0.1 ? tau : 0.1);

  double v = c->temp * 0.01;
  if (v < 0) v = 0; if (v > 3.3) v = 3.3;
  pin_dac_write(c->out, (float)v);
}

void chip_init(void) {
  chip_t *c = malloc(sizeof(chip_t));
  memset(c, 0, sizeof(*c));
  c->a_amb   = attr_init_float("ambient", 25.0);
  c->a_gain  = attr_init_float("gain", 100.0);
  c->a_tau   = attr_init_float("tau", 5.0);
  c->a_delay = attr_init_float("delay", 0.3);
  c->temp = attr_read_float(c->a_amb);
  c->pwm = pin_init("PWM", INPUT);
  c->out = pin_init("TEMP", ANALOG);
  c->level = pin_read(c->pwm);
  const pin_watch_config_t w = { .edge = BOTH, .pin_change = pwm_changed, .user_data = c };
  pin_watch(c->pwm, &w);
  const timer_config_t t = { .callback = step, .user_data = c };
  timer_start(timer_init(&t), STEP_US, true);
}
