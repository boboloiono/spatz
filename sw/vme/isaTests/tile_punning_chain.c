// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Pei-Yu Lin, ETH Zürich
//
// Exercise the producer/consumer chain used by a tile-punned FP16 MLP:
// FP32 accumulator -> mover -> FP16 narrowing -> mover -> FP16 tile store.

#include <stdint.h>

#include "vector_macros.h"
#include "vector_matrix_macros.h"

enum { TileEdge = 16 };

static void configure_tile(uint32_t tew) {
  const uintptr_t edge = TileEdge;
  if (tew == 16) {
    asm volatile("vsetvli zero, %0, e16, m1, ta, ma" :: "r"(edge)
                 : "memory");
    asm volatile("msetmtypei 1, 1, 0" ::: "memory");
  } else {
    asm volatile("vsetvli zero, %0, e32, m1, ta, ma" :: "r"(edge)
                 : "memory");
    asm volatile("msetmtypei 1, 2, 0" ::: "memory");
  }
  asm volatile("msettn zero, %0" :: "r"(edge) : "memory");
  asm volatile("msettm zero, %0" :: "r"(edge) : "memory");
}

static uint32_t check_row(const uint16_t *observed, uint32_t row) {
  uint32_t errors = 0;
  for (uint32_t col = 0; col < TileEdge; ++col) {
    // ReLU maps the alternating -1 and 2 inputs to exactly representable 0/2.
    const uint16_t expected = ((row + col) & 1u) ? 0x4000u : 0x0000u;
    if (observed[col] != expected) {
      if (errors == 0)
        printf("row %u col %u: got 0x%04x, expected 0x%04x\n", row,
               col, observed[col], expected);
      ++errors;
    }
  }
  return errors;
}

static void run_single_row(void) {
  float *source = snrt_l1alloc(TileEdge * sizeof(*source));
  uint16_t *destination = snrt_l1alloc(TileEdge * sizeof(*destination));
  for (uint32_t col = 0; col < TileEdge; ++col)
    source[col] = (col & 1u) ? 2.0f : -1.0f;

  asm volatile("vsetivli zero, 16, e32, m1, ta, ma\n"
               "vle32.v v8, (%[src])"
               :: [src] "r"(source)
               : "v8", "memory");
  configure_tile(32);
  uintptr_t tss = TSS_ROW(0, 0);
  asm volatile("vtmv.t.v %[tss], v8\n"
               "vtmv.v.t v0, %[tss]\n"
               "fmv.w.x ft0, zero\n"
               "vfmax.vf v0, v0, ft0\n"
               "vsetivli zero, 16, e16, mf2, ta, ma\n"
               "vfncvt.f.f.w v16, v0\n"
               "vsetivli zero, 16, e16, m1, ta, ma\n"
               "vmv.v.v v24, v16"
               :: [tss] "r"(tss)
               : "ft0", "v0", "v16", "v24", "memory");

  configure_tile(16);
  tss = TSS_ROW(0, 0);
  asm volatile("vtmv.t.v %[tss], v24\n"
               "vtse16 %[tss], (%[dst])\n"
               "fence rw, rw"
               :: [tss] "r"(tss), [dst] "r"(destination)
               : "memory");

  if (check_row(destination, 0)) {
    ++num_failed;
    printf("[TC 1] single-row narrowing and punning FAILED.\n");
  } else {
    printf("[TC 1] single-row narrowing and punning PASSED.\n");
  }
  asm volatile("vtdiscard" ::: "memory");
}

static void run_eight_row_burst(void) {
  float *source = snrt_l1alloc(8 * TileEdge * sizeof(*source));
  uint16_t *destination = snrt_l1alloc(8 * TileEdge * sizeof(*destination));
  for (uint32_t row = 0; row < 8; ++row)
    for (uint32_t col = 0; col < TileEdge; ++col)
      source[row * TileEdge + col] = ((row + col) & 1u) ? 2.0f : -1.0f;

  configure_tile(32);
  asm volatile(
      "vsetivli zero, 16, e32, m1, ta, ma\n"
      "mv t0, %[src]\n"
      "li t1, 0\n"
      "vle32.v v0, (t0)\nvtmv.t.v t1, v0\naddi t0, t0, 64\naddi t1, t1, 1\n"
      "vle32.v v1, (t0)\nvtmv.t.v t1, v1\naddi t0, t0, 64\naddi t1, t1, 1\n"
      "vle32.v v2, (t0)\nvtmv.t.v t1, v2\naddi t0, t0, 64\naddi t1, t1, 1\n"
      "vle32.v v3, (t0)\nvtmv.t.v t1, v3\naddi t0, t0, 64\naddi t1, t1, 1\n"
      "vle32.v v4, (t0)\nvtmv.t.v t1, v4\naddi t0, t0, 64\naddi t1, t1, 1\n"
      "vle32.v v5, (t0)\nvtmv.t.v t1, v5\naddi t0, t0, 64\naddi t1, t1, 1\n"
      "vle32.v v6, (t0)\nvtmv.t.v t1, v6\naddi t0, t0, 64\naddi t1, t1, 1\n"
      "vle32.v v7, (t0)\nvtmv.t.v t1, v7"
      :: [src] "r"(source)
      : "t0", "t1", "v0", "v1", "v2", "v3", "v4", "v5", "v6",
        "v7", "memory");

  asm volatile(
      "vsetivli zero, 16, e32, m1, ta, ma\n"
      "li t0, 0\n"
      "vtmv.v.t v0, t0\naddi t0, t0, 1\n"
      "vtmv.v.t v1, t0\naddi t0, t0, 1\n"
      "vtmv.v.t v2, t0\naddi t0, t0, 1\n"
      "vtmv.v.t v3, t0\naddi t0, t0, 1\n"
      "vtmv.v.t v4, t0\naddi t0, t0, 1\n"
      "vtmv.v.t v5, t0\naddi t0, t0, 1\n"
      "vtmv.v.t v6, t0\naddi t0, t0, 1\n"
      "vtmv.v.t v7, t0\n"
      "fmv.w.x ft0, zero\n"
      "vfmax.vf v0, v0, ft0\nvfmax.vf v1, v1, ft0\n"
      "vfmax.vf v2, v2, ft0\nvfmax.vf v3, v3, ft0\n"
      "vfmax.vf v4, v4, ft0\nvfmax.vf v5, v5, ft0\n"
      "vfmax.vf v6, v6, ft0\nvfmax.vf v7, v7, ft0\n"
      "vsetivli zero, 16, e16, mf2, ta, ma\n"
      "vfncvt.f.f.w v16, v0\n"
      "vfncvt.f.f.w v17, v1\n"
      "vfncvt.f.f.w v18, v2\n"
      "vfncvt.f.f.w v19, v3\n"
      "vfncvt.f.f.w v20, v4\n"
      "vfncvt.f.f.w v21, v5\n"
      "vfncvt.f.f.w v22, v6\n"
      "vfncvt.f.f.w v23, v7\n"
      "vsetivli zero, 16, e16, m1, ta, ma\n"
      "vmv.v.v v24, v16\nvmv.v.v v25, v17\n"
      "vmv.v.v v26, v18\nvmv.v.v v27, v19\n"
      "vmv.v.v v28, v20\nvmv.v.v v29, v21\n"
      "vmv.v.v v30, v22\nvmv.v.v v31, v23"
      ::: "t0", "ft0", "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
      "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
      "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31",
      "memory");

  configure_tile(16);
  asm volatile(
      "li t0, 0\n"
      "mv t1, %[dst]\n"
      "vtmv.t.v t0, v24\nvtse16 t0, (t1)\naddi t0, t0, 1\naddi t1, t1, 32\n"
      "vtmv.t.v t0, v25\nvtse16 t0, (t1)\naddi t0, t0, 1\naddi t1, t1, 32\n"
      "vtmv.t.v t0, v26\nvtse16 t0, (t1)\naddi t0, t0, 1\naddi t1, t1, 32\n"
      "vtmv.t.v t0, v27\nvtse16 t0, (t1)\naddi t0, t0, 1\naddi t1, t1, 32\n"
      "vtmv.t.v t0, v28\nvtse16 t0, (t1)\naddi t0, t0, 1\naddi t1, t1, 32\n"
      "vtmv.t.v t0, v29\nvtse16 t0, (t1)\naddi t0, t0, 1\naddi t1, t1, 32\n"
      "vtmv.t.v t0, v30\nvtse16 t0, (t1)\naddi t0, t0, 1\naddi t1, t1, 32\n"
      "vtmv.t.v t0, v31\nvtse16 t0, (t1)\n"
      "fence rw, rw"
      :: [dst] "r"(destination)
      : "t0", "t1", "memory");

  uint32_t errors = 0;
  for (uint32_t row = 0; row < 8; ++row)
    errors += check_row(destination + row * TileEdge, row);
  if (errors) {
    ++num_failed;
    printf("[TC 2] eight-row chained burst FAILED (%u mismatches).\n", errors);
  } else {
    printf("[TC 2] eight-row chained burst PASSED.\n");
  }
  asm volatile("vtdiscard" ::: "memory");
}

int main(void) {
  INIT_CHECK();
  run_single_row();
  run_eight_row_burst();
  EXIT_CHECK();
}
