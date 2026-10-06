# Upstream provenance

- Repository: https://github.com/avolkov-1221/ludlc
- Commit: 5c8c12f2f5cfdf5160422e896631c7b4f1711f75
- Version: 0.99.0
- License selected by GSRL: Apache-2.0

## Local compatibility patch

`src/lib/include/ludlc_serial_enc_impl.h` adds explicit `void *` to byte
pointer casts so the official inline serial codec can be included by the
GSRL C++17 connection wrapper. The encoded bytes and protocol logic are
unchanged.
