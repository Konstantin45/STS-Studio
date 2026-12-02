# Exact ARM setup addon

Loaded SP4 models append 48 bytes calculated by the selected original ARM code.
Install the explicit addon in the Python environment running Studio/CLI:

```text
python -m pip install -r host/requirements-setup.txt
```

Pass a directory containing `NONFLASHABLE-cpp-core.elf` and `symbols.txt` to
`host.servoproject_setup.calculator(directory)`. It returns the callable accepted
as `setup_calculator` by the SP4 image/save APIs. Load it before device I/O.
The module pins both SHA256 values; mismatched files, missing Unicorn 2.1.4,
invalid model data and execution limits fail closed. It never opens a serial
port, compiles code, imports research/test fixtures or falls back to WSL.

The artifacts come from the `reference/trace` output of
`research/servoproject_runtime/experiments/precomputed_setup/build.py`: original
Eigen unrolling, GCC 13.2.1 and the selected six float math substitutions. The
ELF identity is `1e2cbd3826a537343e7500a758f6e9cf63b0655b5b5d67b9626e05b3a867cc92`;
symbols identity is `e372a205d70fe4f176ea31333a206fd394366160814764d9201b594706311dbc`.
They must be supplied explicitly; this addon does not package or regenerate them.

Each call starts fresh ARM memory and derives the body's exact initial gain
bytes. Plant setup and the board's units conversion execute inside ARM. Each
entry call is limited to 4 million instructions and 2 seconds; any unfinished call
returns an error, never partially computed coefficients.

For actual ARM regression tests, set `STS_SETUP_ARTIFACT` to that directory and
run `python -m unittest host.test_servoproject_setup`. Without the artifact the
suite reports a skip, not an ARM verification.
