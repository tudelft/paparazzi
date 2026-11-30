/*
 * Test of the nn_avoid forward pass against recorded test vectors.
 * Built and run by test_nn_policy.py; reads raw float32 files from the given folder:
 * image (T, H, W, 3), proprio (T, P), action (T, A) and, with a GRU, h_out (T, G).
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "nn_policy.h"

static float *load(const char *dir, const char *name, size_t n)
{
  char path[1024];
  snprintf(path, sizeof(path), "%s/%s.f32", dir, name);
  FILE *f = fopen(path, "rb");
  if (!f) { return NULL; }
  float *d = malloc(n * sizeof(float));
  size_t r = fread(d, sizeof(float), n, f);
  fclose(f);
  if (r != n) { free(d); return NULL; }
  return d;
}

int main(int argc, char **argv)
{
  if (argc != 3) { fprintf(stderr, "usage: %s <dir> <steps>\n", argv[0]); return 2; }
  int T = atoi(argv[2]);
  const int npx = NN_IMG_H * NN_IMG_W * 3;
  float *img = load(argv[1], "image", (size_t)T * npx);
  float *prop = load(argv[1], "proprio", (size_t)T * NN_PROPRIO_DIM);
  float *act = load(argv[1], "action", (size_t)T * NN_ACT_DIM);
  if (!img || !prop || !act) { fprintf(stderr, "can't read the test vectors\n"); return 2; }
  nn_policy_reset();
  float err = 0.f, a[NN_ACT_DIM];
  for (int t = 0; t < T; t++) {
    nn_policy_run(&img[t * npx], &prop[t * NN_PROPRIO_DIM], a);
    for (int i = 0; i < NN_ACT_DIM; i++) {
      float e = fabsf(a[i] - act[t * NN_ACT_DIM + i]);
      if (e > err) { err = e; }
    }
  }
  printf("%s: %d steps, max abs action error %.2e %s\n", NN_POLICY_NAME, T, err, err < 1e-4f ? "ok" : "FAIL");
  return err < 1e-4f ? 0 : 1;
}
