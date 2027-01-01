// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Pei-Yu Lin, ETH Zürich
//
// Verify the Zvt v0.4 byte-level tile-punning layout across TEW changes.

#include <stdint.h>

#include "vector_macros.h"
#include "vector_matrix_macros.h"

enum {
    TileEdge = 16,
    TileElements = TileEdge * TileEdge,
    TileStateBytes = 16 * TileElements,
};

static uint32_t punning_offset(uint32_t tile, uint32_t row, uint32_t col,
                               uint32_t tew) {
    uint32_t physical_tile;
    uint32_t minor_offset;
    uint32_t major_offset;

    switch (tew) {
        case 8:
            physical_tile = tile;
            minor_offset = (row % 4) * 4 + col % 4;
            major_offset = (row / 4) * (TileEdge / 4) + col / 4;
            break;
        case 16:
            physical_tile = tile + ((row & 2) >> 1);
            minor_offset = (row % 2) * 4 + (col % 2) * 2 +
                           ((col / 2) % 2) * 8;
            major_offset = (row / 4) * (TileEdge / 4) + col / 4;
            break;
        default:
            physical_tile = tile + 2 * (row / (TileEdge / 2)) +
                            ((col & 2) >> 1);
            minor_offset = (row % 2) * 8 + (col % 2) * 4;
            major_offset = ((row / 2) % (TileEdge / 4)) * (TileEdge / 4) +
                           col / 4;
            break;
    }

    return physical_tile * TileElements + major_offset * 16 + minor_offset;
}

static uint8_t pattern_byte(uint32_t offset, uint32_t seed) {
    return (uint8_t)(offset * 29u + seed);
}

static uint32_t expected_element(uint32_t tile, uint32_t row, uint32_t col,
                                 uint32_t tew, uint32_t seed) {
    const uint32_t bytes = tew >> 3;
    const uint32_t offset = punning_offset(tile, row, col, tew);
    uint32_t value = 0;

    for (uint32_t byte = 0; byte < bytes; ++byte) {
        value |= (uint32_t)pattern_byte(offset + byte, seed) << (byte * 8);
    }
    return value;
}

static int configure_tew(uint32_t tew) {
    const uintptr_t dimension = TileEdge;
    uintptr_t mtype;

    if (tew == 8) {
        asm volatile("msetmtypei 1, 0, 0" ::: "memory");
    } else if (tew == 16) {
        asm volatile("msetmtypei 1, 1, 0" ::: "memory");
    } else {
        asm volatile("msetmtypei 1, 2, 0" ::: "memory");
    }
    asm volatile("csrr %0, 0xC23" : "=r"(mtype));
    if ((mtype & 3u) == 0) return 0;

    asm volatile("msettn zero, %0" :: "r"(dimension) : "memory");
    asm volatile("msettm zero, %0" :: "r"(dimension) : "memory");
    return 1;
}

static int configure_move(uint32_t tew) {
    const uintptr_t dimension = TileEdge;

    if (tew == 8) {
        asm volatile("vsetvli zero, %0, e8, m1, ta, ma" :: "r"(dimension)
                     : "memory");
    } else if (tew == 16) {
        asm volatile("vsetvli zero, %0, e16, m1, ta, ma" :: "r"(dimension)
                     : "memory");
    } else {
        asm volatile("vsetvli zero, %0, e32, m1, ta, ma" :: "r"(dimension)
                     : "memory");
    }
    return configure_tew(tew);
}

static int configure_widened_tew(uint32_t tew) {
    const uintptr_t dimension = TileEdge;
    uintptr_t mtype;

    if (tew == 8) {
        asm volatile("msetmtypei 1, 0, 0" ::: "memory");
    } else if (tew == 16) {
        asm volatile("msetmtypei 2, 0, 0" ::: "memory");
    } else {
        asm volatile("msetmtypei 2, 1, 0" ::: "memory");
    }
    asm volatile("csrr %0, 0xC23" : "=r"(mtype));
    if ((mtype & 3u) == 0) return 0;

    asm volatile("msettn zero, %0" :: "r"(dimension) : "memory");
    asm volatile("msettm zero, %0" :: "r"(dimension) : "memory");
    return 1;
}

static void prepare_source(uint8_t *source, uint32_t tew, uint32_t seed) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t tile_count = 16 / tile_step;

    for (uint32_t slot = 0; slot < tile_count; ++slot) {
        const uint32_t tile = slot * tile_step;
        for (uint32_t row = 0; row < TileEdge; ++row) {
            for (uint32_t col = 0; col < TileEdge; ++col) {
                const uint32_t value =
                    expected_element(tile, row, col, tew, seed);
                const uint32_t index = slot * TileElements + row * TileEdge + col;
                if (tew == 8) {
                    ((uint8_t *)source)[index] = (uint8_t)value;
                } else if (tew == 16) {
                    ((uint16_t *)source)[index] = (uint16_t)value;
                } else {
                    ((uint32_t *)source)[index] = value;
                }
            }
        }
    }
}

static int load_tile_state(const uint8_t *source, uint32_t tew) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t tile_count = 16 / tile_step;
    const uint32_t row_bytes = TileEdge * tile_step;

    if (!configure_tew(tew)) return 0;
    for (uint32_t slot = 0; slot < tile_count; ++slot) {
        const uint32_t tile = slot * tile_step;
        for (uint32_t row = 0; row < TileEdge; ++row) {
            const uintptr_t tss = TSS_ROW(tile, row);
            const void *row_source =
                source + (slot * TileEdge + row) * row_bytes;
            if (tew == 8) {
                asm volatile("vtle8 %0, (%1)" :: "r"(tss), "r"(row_source)
                             : "memory");
            } else if (tew == 16) {
                asm volatile("vtle16 %0, (%1)" :: "r"(tss), "r"(row_source)
                             : "memory");
            } else {
                asm volatile("vtle32 %0, (%1)" :: "r"(tss), "r"(row_source)
                             : "memory");
            }
        }
    }
    asm volatile("fence rw, rw" ::: "memory");
    return 1;
}

static int store_tile_state(uint8_t *destination, uint32_t tew) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t tile_count = 16 / tile_step;
    const uint32_t row_bytes = TileEdge * tile_step;

    if (!configure_tew(tew)) return 0;
    for (uint32_t slot = 0; slot < tile_count; ++slot) {
        const uint32_t tile = slot * tile_step;
        for (uint32_t row = 0; row < TileEdge; ++row) {
            const uintptr_t tss = TSS_ROW(tile, row);
            void *row_destination =
                destination + (slot * TileEdge + row) * row_bytes;
            if (tew == 8) {
                asm volatile("vtse8 %0, (%1)" :: "r"(tss),
                             "r"(row_destination) : "memory");
            } else if (tew == 16) {
                asm volatile("vtse16 %0, (%1)" :: "r"(tss),
                             "r"(row_destination) : "memory");
            } else {
                asm volatile("vtse32 %0, (%1)" :: "r"(tss),
                             "r"(row_destination) : "memory");
            }
        }
    }
    asm volatile("fence rw, rw" ::: "memory");
    return 1;
}

static uint32_t read_element(const uint8_t *source, uint32_t index,
                             uint32_t tew) {
    if (tew == 8) return ((const uint8_t *)source)[index];
    if (tew == 16) return ((const uint16_t *)source)[index];
    return ((const uint32_t *)source)[index];
}

static void check_tile_state(const uint8_t *destination, uint32_t write_tew,
                             uint32_t read_tew, uint32_t seed,
                             uint32_t test_case);

static void run_tss_alias_case(uint8_t *source, uint8_t *destination,
                               uint32_t tew, uint32_t alias_tile,
                               uint32_t index, int is_row, uint32_t seed,
                               uint32_t test_case) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t base_tile = alias_tile & ~(tile_step - 1);
    const uintptr_t tss = is_row ? TSS_ROW(alias_tile, index) :
                                   TSS_COL(alias_tile, index);
    uint32_t mismatches = 0;

    prepare_source(source, tew, seed);
    if (!load_tile_state(source, tew) || !configure_tew(tew)) {
        printf("[TC %u] TEW%u TSS alias configuration failed.\n",
               test_case, tew);
        ++num_failed;
        asm volatile("vtdiscard" ::: "memory");
        return;
    }

    if (tew == 16) {
        asm volatile("vtse16 %0, (%1)" :: "r"(tss), "r"(destination)
                     : "memory");
    } else {
        asm volatile("vtse32 %0, (%1)" :: "r"(tss), "r"(destination)
                     : "memory");
    }
    asm volatile("fence rw, rw" ::: "memory");

    for (uint32_t element = 0; element < TileEdge; ++element) {
        const uint32_t row = is_row ? index : element;
        const uint32_t col = is_row ? element : index;
        const uint32_t expected =
            expected_element(base_tile, row, col, tew, seed);
        const uint32_t observed = read_element(destination, element, tew);
        if (observed != expected) {
            if (mismatches == 0) {
                printf("[TC %u] TEW%u TSS mt%u alias failed at %s %u "
                       "element %u: got 0x%08x, expected 0x%08x.\n",
                       test_case, tew, alias_tile,
                       is_row ? "row" : "column", index, element,
                       observed, expected);
            }
            ++mismatches;
        }
    }

    if (mismatches) {
        printf("[TC %u] %u alias mismatches.\n", test_case, mismatches);
        ++num_failed;
    } else {
        printf("[TC %u] TEW%u TSS mt%u aliases mt%u PASSED.\n",
               test_case, tew, alias_tile, base_tile);
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void run_all_tss_aliases_case(uint8_t *source, uint8_t *destination,
                                     uint32_t tew, uint32_t seed,
                                     uint32_t test_case) {
    const uint32_t tile_step = tew >> 3;
    uint32_t mismatches = 0;

    prepare_source(source, tew, seed);
    if (!load_tile_state(source, tew) || !configure_tew(tew)) {
        printf("[TC %u] TEW%u exhaustive TSS alias configuration failed.\n",
               test_case, tew);
        ++num_failed;
        asm volatile("vtdiscard" ::: "memory");
        return;
    }

    for (uint32_t alias_tile = 0; alias_tile < 16; ++alias_tile) {
        const uint32_t base_tile = alias_tile & ~(tile_step - 1);
        for (uint32_t is_row = 0; is_row < 2; ++is_row) {
            const uint32_t index = (alias_tile * 5u + is_row * 7u) & 15u;
            const uintptr_t tss = is_row ? TSS_ROW(alias_tile, index) :
                                           TSS_COL(alias_tile, index);

            if (tew == 16) {
                asm volatile("vtse16 %0, (%1)" :: "r"(tss), "r"(destination)
                             : "memory");
            } else {
                asm volatile("vtse32 %0, (%1)" :: "r"(tss), "r"(destination)
                             : "memory");
            }
            asm volatile("fence rw, rw" ::: "memory");

            for (uint32_t element = 0; element < TileEdge; ++element) {
                const uint32_t row = is_row ? index : element;
                const uint32_t col = is_row ? element : index;
                const uint32_t expected =
                    expected_element(base_tile, row, col, tew, seed);
                const uint32_t observed =
                    read_element(destination, element, tew);
                if (observed != expected) {
                    if (mismatches == 0) {
                        printf("[TC %u] TEW%u mt%u alias failed at %s %u "
                               "element %u: got 0x%08x, expected 0x%08x.\n",
                               test_case, tew, alias_tile,
                               is_row ? "row" : "column", index, element,
                               observed, expected);
                    }
                    ++mismatches;
                }
            }
        }
    }

    if (mismatches) {
        printf("[TC %u] TEW%u exhaustive TSS aliases have %u mismatches.\n",
               test_case, tew, mismatches);
        ++num_failed;
    } else {
        printf("[TC %u] TEW%u all TSS tile aliases PASSED.\n",
               test_case, tew);
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void run_tss_alias_load_case(uint8_t *source, uint8_t *destination,
                                    uint32_t tew, uint32_t alias_tile,
                                    uint32_t row, uint32_t seed,
                                    uint32_t test_case) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t base_tile = alias_tile & ~(tile_step - 1);
    const uint32_t slot = base_tile / tile_step;
    const uint32_t row_bytes = TileEdge * tile_step;
    const uint8_t *row_source =
        source + (slot * TileEdge + row) * row_bytes;
    const uintptr_t alias_tss = TSS_ROW(alias_tile, row);
    const uintptr_t base_tss = TSS_ROW(base_tile, row);
    uint32_t mismatches = 0;

    prepare_source(source, tew, seed);
    if (!configure_tew(tew)) {
        printf("[TC %u] TEW%u TSS load alias configuration failed.\n",
               test_case, tew);
        ++num_failed;
        return;
    }
    asm volatile("vtdiscard" ::: "memory");
    if (tew == 16) {
        asm volatile("vtle16 %0, (%1)" :: "r"(alias_tss), "r"(row_source)
                     : "memory");
        asm volatile("vtse16 %0, (%1)" :: "r"(base_tss), "r"(destination)
                     : "memory");
    } else {
        asm volatile("vtle32 %0, (%1)" :: "r"(alias_tss), "r"(row_source)
                     : "memory");
        asm volatile("vtse32 %0, (%1)" :: "r"(base_tss), "r"(destination)
                     : "memory");
    }
    asm volatile("fence rw, rw" ::: "memory");

    for (uint32_t element = 0; element < TileEdge; ++element) {
        const uint32_t expected = read_element(row_source, element, tew);
        const uint32_t observed = read_element(destination, element, tew);
        if (observed != expected) ++mismatches;
    }
    if (mismatches) {
        printf("[TC %u] TEW%u VTLE mt%u alias has %u mismatches.\n",
               test_case, tew, alias_tile, mismatches);
        ++num_failed;
    } else {
        printf("[TC %u] TEW%u VTLE mt%u aliases mt%u PASSED.\n",
               test_case, tew, alias_tile, base_tile);
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void run_tss_alias_move_case(uint8_t *source, uint8_t *destination,
                                    uint32_t tew, uint32_t alias_tile,
                                    uint32_t row, uint32_t seed,
                                    uint32_t test_case) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t base_tile = alias_tile & ~(tile_step - 1);
    const uint32_t row_bytes = TileEdge * tile_step;
    const uintptr_t alias_tss = TSS_ROW(alias_tile, row);
    const uintptr_t base_tss = TSS_ROW(base_tile, row);
    uint32_t mismatches = 0;

    for (uint32_t byte = 0; byte < row_bytes; ++byte)
        source[byte] = pattern_byte(byte, seed);
    if (!configure_move(tew)) {
        printf("[TC %u] TEW%u TSS move alias configuration failed.\n",
               test_case, tew);
        ++num_failed;
        return;
    }
    asm volatile("vtdiscard" ::: "memory");
    if (tew == 16) {
        asm volatile("vle16.v v8, (%0)" :: "r"(source) : "v8", "memory");
    } else {
        asm volatile("vle32.v v8, (%0)" :: "r"(source) : "v8", "memory");
    }
    asm volatile("vtmv.t.v %0, v8" :: "r"(alias_tss) : "memory");
    asm volatile("vtmv.v.t v8, %0" :: "r"(base_tss) : "v8", "memory");
    if (tew == 16) {
        asm volatile("vse16.v v8, (%0)" :: "r"(destination) : "memory");
    } else {
        asm volatile("vse32.v v8, (%0)" :: "r"(destination) : "memory");
    }
    asm volatile("fence rw, rw" ::: "memory");

    for (uint32_t byte = 0; byte < row_bytes; ++byte) {
        if (destination[byte] != source[byte]) ++mismatches;
    }
    if (mismatches) {
        printf("[TC %u] TEW%u VTMV mt%u alias has %u byte mismatches.\n",
               test_case, tew, alias_tile, mismatches);
        ++num_failed;
    } else {
        printf("[TC %u] TEW%u VTMV mt%u aliases mt%u PASSED.\n",
               test_case, tew, alias_tile, base_tile);
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void run_static_eew_case(uint8_t *source, uint8_t *destination,
                                uint32_t seed, uint32_t test_case) {
    const uint32_t row = 13;
    const uintptr_t alias_tss = TSS_ROW(1, row);
    uint32_t mismatches = 0;

    prepare_source(source, 8, seed);
    if (!load_tile_state(source, 8) || !configure_tew(32)) {
        printf("[TC %u] static tile EEW configuration failed.\n", test_case);
        ++num_failed;
        asm volatile("vtdiscard" ::: "memory");
        return;
    }

    // The instruction EEW selects the TEW=16 view even though mtype currently
    // describes a TEW=32 arithmetic configuration.  mt1 aliases mt0 here.
    asm volatile("vtse16 %0, (%1)" :: "r"(alias_tss), "r"(destination)
                 : "memory");
    asm volatile("fence rw, rw" ::: "memory");

    for (uint32_t col = 0; col < TileEdge; ++col) {
        const uint32_t expected = expected_element(0, row, col, 16, seed);
        const uint32_t observed = read_element(destination, col, 16);
        if (observed != expected) ++mismatches;
    }
    if (mismatches) {
        printf("[TC %u] VTSE16 under TEW32 mtype has %u mismatches.\n",
               test_case, mismatches);
        ++num_failed;
    } else {
        printf("[TC %u] VTSE16 instruction EEW overrides TEW32 mtype PASSED.\n",
               test_case);
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void run_context_roundtrip_case(uint8_t *source, uint8_t *context,
                                       uint8_t *destination, uint32_t seed,
                                       uint32_t first_test_case) {
    prepare_source(source, 8, seed);
    if (!load_tile_state(source, 8) || !store_tile_state(context, 32)) {
        printf("[TC %u-%u] Tile context save failed.\n",
               first_test_case, first_test_case + 2);
        num_failed += 3;
        asm volatile("vtdiscard" ::: "memory");
        return;
    }

    asm volatile("vtdiscard" ::: "memory");
    if (!load_tile_state(context, 32)) {
        printf("[TC %u-%u] Tile context restore failed.\n",
               first_test_case, first_test_case + 2);
        num_failed += 3;
        return;
    }

    const uint32_t read_tews[3] = {8, 16, 32};
    for (uint32_t view = 0; view < 3; ++view) {
        const uint32_t read_tew = read_tews[view];
        const uint32_t test_case = first_test_case + view;
        if (store_tile_state(destination, read_tew)) {
            check_tile_state(destination, 8, read_tew, seed, test_case);
        } else {
            printf("[TC %u] TEW%u context readback failed.\n",
                   test_case, read_tew);
            ++num_failed;
        }
    }
    asm volatile("vtdiscard" ::: "memory");
}

static int move_to_tile_state(const uint8_t *source, uint32_t tew) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t tile_count = 16 / tile_step;
    const uint32_t row_bytes = TileEdge * tile_step;

    if (!configure_move(tew)) return 0;
    for (uint32_t slot = 0; slot < tile_count; ++slot) {
        const uint32_t tile = slot * tile_step;
        for (uint32_t row = 0; row < TileEdge; ++row) {
            const uintptr_t tss = TSS_ROW(tile, row);
            const void *row_source =
                source + (slot * TileEdge + row) * row_bytes;
            if (tew == 8) {
                asm volatile("vle8.v v8, (%0)" :: "r"(row_source)
                             : "v8", "memory");
            } else if (tew == 16) {
                asm volatile("vle16.v v8, (%0)" :: "r"(row_source)
                             : "v8", "memory");
            } else {
                asm volatile("vle32.v v8, (%0)" :: "r"(row_source)
                             : "v8", "memory");
            }
            asm volatile("vtmv.t.v %0, v8" :: "r"(tss) : "memory");
        }
    }
    asm volatile("fence rw, rw" ::: "memory");
    return 1;
}

static int move_from_tile_state(uint8_t *destination, uint32_t tew) {
    const uint32_t tile_step = tew >> 3;
    const uint32_t tile_count = 16 / tile_step;
    const uint32_t row_bytes = TileEdge * tile_step;

    if (!configure_move(tew)) return 0;
    for (uint32_t slot = 0; slot < tile_count; ++slot) {
        const uint32_t tile = slot * tile_step;
        for (uint32_t row = 0; row < TileEdge; ++row) {
            const uintptr_t tss = TSS_ROW(tile, row);
            void *row_destination =
                destination + (slot * TileEdge + row) * row_bytes;
            asm volatile("vtmv.v.t v8, %0" :: "r"(tss) : "v8", "memory");
            if (tew == 8) {
                asm volatile("vse8.v v8, (%0)" :: "r"(row_destination)
                             : "memory");
            } else if (tew == 16) {
                asm volatile("vse16.v v8, (%0)" :: "r"(row_destination)
                             : "memory");
            } else {
                asm volatile("vse32.v v8, (%0)" :: "r"(row_destination)
                             : "memory");
            }
        }
    }
    asm volatile("fence rw, rw" ::: "memory");
    return 1;
}

static void check_tile_state(const uint8_t *destination, uint32_t write_tew,
                             uint32_t read_tew, uint32_t seed,
                             uint32_t test_case) {
    const uint32_t tile_step = read_tew >> 3;
    const uint32_t tile_count = 16 / tile_step;
    uint32_t mismatches = 0;

    for (uint32_t slot = 0; slot < tile_count; ++slot) {
        const uint32_t tile = slot * tile_step;
        for (uint32_t row = 0; row < TileEdge; ++row) {
            for (uint32_t col = 0; col < TileEdge; ++col) {
                const uint32_t index = slot * TileElements + row * TileEdge + col;
                const uint32_t expected =
                    expected_element(tile, row, col, read_tew, seed);
                uint32_t observed;

                if (read_tew == 8) {
                    observed = ((const uint8_t *)destination)[index];
                } else if (read_tew == 16) {
                    observed = ((const uint16_t *)destination)[index];
                } else {
                    observed = ((const uint32_t *)destination)[index];
                }
                if (observed != expected) {
                    if (mismatches == 0) {
                        printf("[TC %u] TEW%u -> TEW%u failed at "
                               "mt%u[%u][%u]: got 0x%08x, expected 0x%08x.\n",
                               test_case, write_tew, read_tew, tile, row, col,
                               observed, expected);
                    }
                    ++mismatches;
                }
            }
        }
    }

    if (mismatches) {
        printf("[TC %u] %u mismatches.\n", test_case, mismatches);
        ++num_failed;
    } else {
        printf("[TC %u] TEW%u -> TEW%u PASSED.\n", test_case, write_tew,
               read_tew);
    }
}

static void run_cross_tew_case(uint8_t *source, uint8_t *destination,
                               uint32_t write_tew, uint32_t first_read_tew,
                               uint32_t second_read_tew, uint32_t seed,
                               uint32_t first_test_case) {
    prepare_source(source, write_tew, seed);
    if (!load_tile_state(source, write_tew)) {
        printf("[TC %u-%u] TEW%u configuration is not supported.\n",
               first_test_case, first_test_case + 1, write_tew);
        num_failed += 2;
        return;
    }

    if (store_tile_state(destination, first_read_tew)) {
        check_tile_state(destination, write_tew, first_read_tew, seed,
                         first_test_case);
    } else {
        printf("[TC %u] TEW%u configuration is not supported.\n",
               first_test_case, first_read_tew);
        ++num_failed;
    }

    if (store_tile_state(destination, second_read_tew)) {
        check_tile_state(destination, write_tew, second_read_tew, seed,
                         first_test_case + 1);
    } else {
        printf("[TC %u] TEW%u configuration is not supported.\n",
               first_test_case + 1, second_read_tew);
        ++num_failed;
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void run_same_tew_case(uint8_t *source, uint8_t *destination,
                              uint32_t tew, uint32_t seed,
                              uint32_t test_case) {
    prepare_source(source, tew, seed);
    if (load_tile_state(source, tew) && store_tile_state(destination, tew)) {
        check_tile_state(destination, tew, tew, seed, test_case);
    } else {
        printf("[TC %u] TEW%u same-view configuration failed.\n",
               test_case, tew);
        ++num_failed;
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void run_cross_tew_move_case(uint8_t *source, uint8_t *destination,
                                    uint32_t write_tew, uint32_t read_tew,
                                    uint32_t seed, uint32_t first_test_case) {
    prepare_source(source, write_tew, seed);
    if (move_to_tile_state(source, write_tew) &&
        store_tile_state(destination, read_tew)) {
        check_tile_state(destination, write_tew, read_tew, seed,
                         first_test_case);
    } else {
        printf("[TC %u] TEW%u -> TEW%u vector-to-tile configuration failed.\n",
               first_test_case, write_tew, read_tew);
        ++num_failed;
    }
    asm volatile("vtdiscard" ::: "memory");

    prepare_source(source, write_tew, seed + 0x31u);
    if (load_tile_state(source, write_tew) &&
        move_from_tile_state(destination, read_tew)) {
        check_tile_state(destination, write_tew, read_tew, seed + 0x31u,
                         first_test_case + 1);
    } else {
        printf("[TC %u] TEW%u -> TEW%u tile-to-vector configuration failed.\n",
               first_test_case + 1, write_tew, read_tew);
        ++num_failed;
    }
    asm volatile("vtdiscard" ::: "memory");
}

static void check_zero_state(const uint8_t *destination, uint32_t zero_tile,
                             uint32_t zero_tew, uint32_t seed,
                             uint32_t test_case) {
    const uint32_t first_zero_offset = zero_tile * TileElements;
    const uint32_t last_zero_offset =
        first_zero_offset + (zero_tew >> 3) * TileElements;
    uint32_t mismatches = 0;

    for (uint32_t tile = 0; tile < 16; ++tile) {
        for (uint32_t row = 0; row < TileEdge; ++row) {
            for (uint32_t col = 0; col < TileEdge; ++col) {
                const uint32_t index = tile * TileElements + row * TileEdge + col;
                const uint32_t offset = punning_offset(tile, row, col, 8);
                const uint32_t expected =
                    (offset >= first_zero_offset && offset < last_zero_offset) ?
                    0 : expected_element(tile, row, col, 8, seed);
                const uint32_t observed = destination[index];

                if (observed != expected) {
                    if (mismatches == 0) {
                        printf("[TC %u] TEW%u vtzero mt%u failed at "
                               "raw mt%u[%u][%u]: got 0x%02x, expected 0x%02x.\n",
                               test_case, zero_tew, zero_tile, tile, row, col,
                               observed, expected);
                    }
                    ++mismatches;
                }
            }
        }
    }

    if (mismatches) {
        printf("[TC %u] %u mismatches.\n", test_case, mismatches);
        ++num_failed;
    } else {
        printf("[TC %u] TEW%u vtzero mt%u PASSED.\n", test_case, zero_tew,
               zero_tile);
    }
}

static void run_cross_tew_zero_case(uint8_t *source, uint8_t *destination,
                                    uint32_t zero_tile, uint32_t zero_tew,
                                    uint32_t seed, uint32_t test_case) {
    prepare_source(source, 8, seed);
    if (!load_tile_state(source, 8) || !configure_widened_tew(zero_tew)) {
        printf("[TC %u] TEW%u vtzero configuration failed.\n", test_case,
               zero_tew);
        ++num_failed;
        asm volatile("vtdiscard" ::: "memory");
        return;
    }

    if (zero_tile == 5) {
        asm volatile("vtzero mt5" ::: "memory");
    } else if (zero_tile == 6) {
        asm volatile("vtzero mt6" ::: "memory");
    } else {
        asm volatile("vtzero mt8" ::: "memory");
    }

    if (store_tile_state(destination, 8)) {
        check_zero_state(destination, zero_tile, zero_tew, seed, test_case);
    } else {
        printf("[TC %u] TEW8 readback configuration failed.\n", test_case);
        ++num_failed;
    }
    asm volatile("vtdiscard" ::: "memory");
}

int main(void) {
    INIT_CHECK();

    uint8_t *source = snrt_l1alloc(TileStateBytes);
    uint8_t *destination = snrt_l1alloc(TileStateBytes);
    uint8_t *context = snrt_l1alloc(TileStateBytes);

    run_cross_tew_case(source, destination, 8, 16, 32, 0x17, 1);
    run_cross_tew_case(source, destination, 16, 8, 32, 0x53, 3);
    run_cross_tew_case(source, destination, 32, 8, 16, 0x91, 5);

    run_cross_tew_move_case(source, destination, 8, 16, 0x29, 7);
    run_cross_tew_move_case(source, destination, 16, 32, 0x67, 9);
    run_cross_tew_move_case(source, destination, 32, 8, 0xa3, 11);

    run_cross_tew_zero_case(source, destination, 5, 8, 0x3d, 13);
    run_cross_tew_zero_case(source, destination, 6, 16, 0x79, 14);
    run_cross_tew_zero_case(source, destination, 8, 32, 0xb5, 15);

    run_tss_alias_case(source, destination, 16, 1, 7, 1, 0x21, 16);
    run_tss_alias_case(source, destination, 16, 3, 10, 0, 0x43, 17);
    run_tss_alias_case(source, destination, 32, 3, 5, 1, 0x65, 18);
    run_tss_alias_case(source, destination, 32, 7, 12, 0, 0x87, 19);
    run_tss_alias_load_case(source, destination, 16, 1, 6, 0x19, 20);
    run_tss_alias_load_case(source, destination, 32, 7, 11, 0x3b, 21);
    run_tss_alias_move_case(source, destination, 16, 3, 4, 0x5d, 22);
    run_tss_alias_move_case(source, destination, 32, 11, 9, 0x7f, 23);
    run_static_eew_case(source, destination, 0xa1, 24);
    run_context_roundtrip_case(source, context, destination, 0xc3, 25);
    run_same_tew_case(source, destination, 8, 0x35, 28);
    run_same_tew_case(source, destination, 16, 0x71, 29);
    run_same_tew_case(source, destination, 32, 0xad, 30);
    run_all_tss_aliases_case(source, destination, 16, 0x4b, 31);
    run_all_tss_aliases_case(source, destination, 32, 0x89, 32);

    EXIT_CHECK();
}
