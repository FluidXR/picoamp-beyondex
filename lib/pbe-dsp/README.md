# pbe-dsp (vendored)

Phantom Bass psychoacoustic bass enhancement DSP library, copied from the
`pbe-dsp/` directory of [Dolphindalt/PhantomBass](https://github.com/Dolphindalt/PhantomBass)
at commit `2b01e11`. MIT, see [LICENSE](LICENSE).

The library removes program material below the speaker cutoff (LR2 crossover)
and synthesizes harmonics from it (full-wave integrator + bandpass) so the bass
pitch is still perceived on drivers that cannot reproduce it. Samples are Q2.30
`int32_t` (`fixed_t`, full scale `1 << 30`), the same format the firmware's
`dsp/eq.h` uses internally, so it is called in place on the firmware's buffers.
See `pbe-dsp.h` for the signal chain and the API.

## Local changes relative to upstream

Both are no-ops for upstream's own builds and could be pushed back.

- `CMakeLists.txt`: a prologue that lets this directory configure on its own
  (`project()`, `BUILD_TESTING` option, `find_package(Unity)` via
  `cmake/FindUnity.cmake`) so the unit tests can run from this repo.
- `fixed-math.h`: `PBE_RAM_FUNC(name)` placement macro, applied to the
  per-sample functions in the `.c` files. The firmware build defines
  `PBE_RAM_SECTION_PREFIX=".time_critical."` so they run from RAM like
  `eq_process` (same mechanism as the Pico SDK's `__not_in_flash_func`).
  Undefined elsewhere, the macro expands to the bare name.

## Running the unit tests on the host

Needs a C11 compiler, CMake, and [Unity](https://github.com/ThrowTheSwitch/Unity)
visible to `pkg-config`. The upstream repo's nix dev shell provides all of them:

```sh
nix develop ~/sources/psychoacoustic-bass-enhancement -c bash -c '
  cmake -S lib/pbe-dsp -B build-pbe-tests -G Ninja -DBUILD_TESTING=ON &&
  cmake --build build-pbe-tests &&
  ctest --test-dir build-pbe-tests --output-on-failure'
```
