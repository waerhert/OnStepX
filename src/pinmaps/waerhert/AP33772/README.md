# AP33772 (vendored)

Unmodified vendored copy of the AP33772 USB-PD sink-controller driver, used by
the WAERHERT board to negotiate USB Power Delivery at boot.

- Source: https://github.com/CentyLab/AP33772-Cpp
- Commit: efefa82c842a772e134d85e57101598a0f55468d
- License: MIT (see `License.txt`)

Attribution (per `AP33772.h`): register map ported from the "AP33772 I2C Command
Tester" by Joseph Liang; C++ class added by VicentN (CentyLab) for the PicoPD
board.

Vendored here — rather than as a git submodule or Arduino library — so the
WAERHERT board's USB-PD init stays self-contained in the OnStepX tree. The
`.cpp`/`.h` are byte-identical to upstream.
