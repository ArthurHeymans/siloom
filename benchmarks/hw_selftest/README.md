# Tang Nano 9K Hardware Release-Gate Self-Test

Synthesizable SystemVerilog self-test (`tangnano9k_selftest.sv`) targeting the **Sipeed Tang Nano 9K** (`GW1NR-LV9QN88PC6/I5`, 27 MHz clock, 115200 8N1 UART on pins 18/17, 2048×8 synchronous BSRAM).

## Build with Siloom

```bash
cargo run --release -p siloom-cli -- gowin \
  --db path/to/GW1N-9C.msgpack.xz \
  --part GW1NR-LV9QN88PC6/I5 \
  --sv benchmarks/hw_selftest/tangnano9k_selftest.sv \
  --cst benchmarks/hw_selftest/tangnano9k_selftest.cst \
  --sdc benchmarks/hw_selftest/tangnano9k_selftest.sdc \
  --board tangnano9k \
  --pnr-json tangnano9k_selftest_pnr.json

gowin_pack -d GW1N-9C -o tangnano9k_selftest.fs tangnano9k_selftest_pnr.json
openFPGALoader -b tangnano9k tangnano9k_selftest.fs
```

## Verify (Pure-Rust Host Runner)

```bash
# Protocol dry-run (CI / no hardware attached; reports hardware_oracle: not_verified)
cargo xtask hw-selftest --dry-run

# Live Tang Nano 9K verification over USB-UART
cargo xtask hw-selftest --port /dev/ttyUSB1 --report selftest_report.json
```
