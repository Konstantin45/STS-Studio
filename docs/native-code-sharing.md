# Native adapter code sharing

Measured against the complete immutable 0.5.17 application, GCC ARM13.2.1,
unchanged strict-FP flags and original Eigen evaluation. Only `board_control.c`
was recompiled; all other linked objects stayed identical. Recompiling the
baseline first reproduced its BIN SHA exactly.

| Same-image variant | Flash bytes | Free of25,600 | Static RAM |
|---|---:|---:|---:|
| Baseline0.5.17 |25,592|8|2,152|
| Five shared native/release functions |25,352|248|2,152|
| Plus same native square-root core |25,200|400|2,072|

`noipa` keeps a single body for `board_release`, `native_count`, `status_count`,
`signed_word`, and `native_scale`. Their expressions and guards are unchanged.
The native planner's sole square-root operand is
`2*accel*fabsf(remaining)`, with nonnegative `accel`. The pinned newlib `sqrtf`
first calls `__ieee754_sqrtf` and returns that exact result for this domain.
Calling this same core directly removes only the unused negative-domain errno
path and its80-byte runtime state. The source controller is unchanged.

Actual ARM comparison passed4,109 nonnegative/NaN/negative-zero inputs with
bit-identical results. Sanitized board/native tests passed, including LUT
limiting, acquisition clocks, references and physical release.

Baseline BIN SHA:`c8b26249ea3c85730e321314721beda43cd12f35c5c6d11bae7ca5e747a3c75a`.
Measured candidate BIN SHA:`f4b5ed4f9117bea7c4827f0a62e14d51491a78da702f252aebea79cab7a622fd`.
The measurement retains the old embedded build identity and is not a release.
Writer integration requires a fresh full build; these byte savings are not an
assertion about its combined final size. No hardware was accessed.

The internal square-root symbol depends on the pinned newlib/toolchain. The
native sanitizer fixture uses its platform `sqrtf`; the maintained ARM test
checks the actual target implementation. Negative finite arguments are outside
this call site's reachable domain and were not declared equivalent.
