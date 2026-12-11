# Contributing

## Development workflow

1. Fork the repository and create a branch from `master`.
2. Install the prerequisites in [README.md](README.md).
3. Keep changes focused and preserve the documented pin assignments and hardware behavior.
4. Run `make all`, `make test`, and `make lint` before submitting a pull request.
5. Describe hardware changes, firmware changes, and verification separately in the pull request.

Add or update host tests for changes to temperature conversion or alarm state logic. Test changes to pin assignments, timing, or peripheral behavior on the physical circuit and record the programmer, clock frequency, and observed result in the pull request.

Generated files in `build/` should not be committed. Include updated Altium design files and preview images together when changing the circuit.
