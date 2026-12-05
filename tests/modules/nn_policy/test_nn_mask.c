/*
 * Test of the nn_avoid mask network against recorded test vectors.
 * Built and run by test_nn_policy.py; reads raw float32 files from the given folder:
 * image (N, H, W, 3) and logit (N, H, W).
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "nn_mask.h"

int main(int argc, char **argv)
{
  if (argc != 3) { fprintf(stderr, "usage: %s <dir> <n>\n", argv[0]); return 2; }
  int N = atoi(argv[2]);
  const int npx = NN_MASK_H * NN_MASK_W;
  float *img = malloc((size_t)N * npx * 3 * sizeof(float)), *ref = malloc((size_t)N * npx * sizeof(float));
  char path[1024];
  snprintf(path, sizeof(path), "%s/image.f32", argv[1]);
  FILE *f = fopen(path, "rb");
  if (!f || fread(img, sizeof(float), (size_t)N * npx * 3, f) != (size_t)N * npx * 3) { return 2; }
  fclose(f);
  snprintf(path, sizeof(path), "%s/logit.f32", argv[1]);
  f = fopen(path, "rb");
  if (!f || fread(ref, sizeof(float), (size_t)N * npx, f) != (size_t)N * npx) { return 2; }
  fclose(f);
  static float logit[NN_MASK_H * NN_MASK_W], mask[NN_MASK_H * NN_MASK_W];
  float err = 0.f, scale = 0.f;
  int flips = 0;
  for (int n = 0; n < N; n++) {
    nn_mask_run(&img[n * npx * 3], logit, mask);
    for (int i = 0; i < npx; i++) {
      float r = ref[n * npx + i];
      err = fmaxf(err, fabsf(logit[i] - r));
      scale = fmaxf(scale, fabsf(r));
      if ((logit[i] > 0.f) != (r > 0.f)) { flips++; }
    }
  }
  int ok = err < 1e-5f * fmaxf(scale, 1.f) && flips == 0;
  printf("%s: %d images, max abs logit error %.2e (logits up to %.0f), %d pixels flipped %s\n",
         NN_MASK_NAME, N, err, scale, flips, ok ? "ok" : "FAIL");
  return ok ? 0 : 1;
}
