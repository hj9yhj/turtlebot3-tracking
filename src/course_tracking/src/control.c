#include "control.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

double limit(double w, double prev) {
  return fmin(.8, fmax(-.8, fmin(prev + .1, fmax(prev - .1, w))));
}
double pid_step(PID *p, double e, double prev, double period) {
  double de = p->ready ? (e - p->last) / period : 0;
  // Preserve the derivative filter's time constant across control rates.
  double alpha = period == .05 ? .75 : pow(.75, period / .05);
  p->d = alpha * p->d + (1 - alpha) * de;
  p->last = e;
  p->ready = 1;
  double i = fmax(-.35, fmin(.35, p->i + period * e));
  double w = p->kp * e + p->kd * p->d + p->ki * i;
  if ((w - limit(w, prev)) * e <= 0)
    p->i = i;
  return p->kp * e + p->kd * p->d + p->ki * p->i;
}
int load_model(Model *m, const char *file) {
  FILE *f = fopen(file, "rb");
  if (!f)
    return 0;
  char id[4];
  int ok = fread(id, 1, 4, f) == 4 && !memcmp(id, "BC01", 4) &&
           fread(m, sizeof *m, 1, f) == 1 && fgetc(f) == EOF;
  fclose(f);
  if (!ok)
    return 0;
  for (size_t i = 0; i < sizeof *m; i += sizeof(float)) {
    float v;
    memcpy(&v, (char *)m + i, sizeof v);
    if (!isfinite(v))
      return 0;
  }
  for (int i = 0; i < 43; i++)
    if (m->scale[i] <= 0)
      return 0;
  return 1;
}
float predict(const Model *m, const float *x) {
  float z[43], a[32], y = m->b3;
  for (int j = 0; j < 43; j++)
    z[j] = (x[j] - m->mean[j]) / m->scale[j];
  for (int i = 0; i < 32; i++) {
    float h = m->b1[i];
    for (int j = 0; j < 43; j++)
      h += z[j] * m->w1[i][j];
    a[i] = h > 0 ? h : 0;
  }
  for (int i = 0; i < 32; i++) {
    float h = m->b2[i];
    for (int j = 0; j < 32; j++)
      h += a[j] * m->w2[i][j];
    if (h > 0)
      y += h * m->w3[i];
  }
  return y;
}
