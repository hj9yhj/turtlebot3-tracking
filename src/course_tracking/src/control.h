#pragma once
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
  double kp, ki, kd, i, d, last;
  int ready;
} PID;
typedef struct {
  float mean[43], scale[43], w1[32][43], b1[32], w2[32][32], b2[32], w3[32], b3;
} Model;
double limit(double w, double prev);
double pid_step(PID *p, double e, double prev, double period);
int load_model(Model *m, const char *file);
float predict(const Model *m, const float *x);
#ifdef __cplusplus
}
#endif
