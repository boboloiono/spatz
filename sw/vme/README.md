# VME cluster smoke tests

Use the VME-enabled Snitch LLVM 15 build with experimental `xvme0p1`, the
Snitch GCC sysroot, Bender, Python with NumPy, and Questa. Set
`LLVM_INSTALL_DIR` and `GCC_INSTALL_DIR` to the toolchain prefixes.
The cluster uses packed FP16 pairs, VLEN 512, eight memory ports, four
FPUs and FPnew `pulp-v0.2.3`. The lockfile pins the matching Spatz VPU.

From the Spatz root, prepare the usual runtime headers and simulator dependencies.
Use a fresh build directory when switching between VME and standard LLVM.

```sh
bender checkout
make sw/toolchain/riscv-opcodes
make sw/toolchain/riscv-opcodes/encoding.h
cd hw/system/spatz_cluster
export BENDER="$(command -v bender)"
export SPATZ_CLUSTER_CFG=spatz_cluster.vme.dram.hjson
make -B src/generated/spatz_cluster_wrapper.sv
make bin/spatz_cluster.vsim
cmake -S sw -B sw/build-vme -DSPATZ_CLUSTER_VME=ON -DBUILD_TESTS=ON \
  -DSPATZ_CLUSTER_CFG="$SPATZ_CLUSTER_CFG" -DLLVM_PATH="$LLVM_INSTALL_DIR" \
  -DGCC_PATH="$GCC_INSTALL_DIR" -DPYTHON=python3 -DELEN=64 -DRUNTIME_PRINT=OFF \
  -DSNRT_TCDM_SIZE=131072 -DSNRT_TCDM_START_ADDR=1048576 \
  -DSNRT_CLUSTER_CORE_NUM=1 -DSNRT_CLUSTER_OFFSET=0 -DSNRT_BASE_HARTID=0
for test in isaTests/test-vme-vtfmm isaTests/test-vme-tile-punning-chain \
  VMEBenchmarks/test-vme-widening-hp-fmatmul-1tile_M16_N16_K64 \
  VMEBenchmarks/test-vme-widening-hp-fmatmul-1tile_M13_N11_K19
do
  cmake --build sw/build-vme --target "${test##*/}" -j4 || exit 1
  bin/spatz_cluster.vsim "$PWD/sw/build-vme/vme/$test" || exit 1
done
```

Check for program success and zero simulator errors. The MatMul programs
also print the measured kernel cycles and compare FP32 output with a golden
reference. The odd K case exercises the final single-element reduction.

## ISA regression

The VME build also includes the upstream RVV tests. Set SNITCH_SIMULATOR
to the absolute path of the cluster simulator when configuring CMake.
Build the tests before running CTest.

```sh
cmake -S sw -B sw/build-vme -DSNITCH_SIMULATOR="$PWD/bin/spatz_cluster.vsim"
cmake --build sw/build-vme -j4
ctest --test-dir sw/build-vme -R '^(vme|riscvTests)-rtl-' --output-on-failure
```

The default cluster uses packed FP16 pairs. For implicit K rows, set
`cluster.vme_implicit_k_rows` to true in the cluster configuration,
regenerate the RTL and use a separate build with `-DVME_IMPLICIT_K_ROWS=ON`.
The cluster Makefile passes this option automatically. This selects
`vtfmm-implicit` and omits the packed-only widening MatMul benchmarks.
