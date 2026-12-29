# FreeHDS on the desktop

Try the scope, meter and generator without connecting or flashing a device. The simulator compiles the FreeHDS UI, key handling, decoders and SCPI parser from [src](../src) into a desktop application. The default instrument is an HDS272S. The front panel uses [fuho’s photo](assets/hds200_body.png).

To try a filter, run `./sim/freehds-sim --bench --xy`. CH1 shows the generator and CH2 shows the output of an RC filter. Change the capacitor and watch the ellipse move. Press **X** to compare the traces in time.

## Build from this branch

Start from the repository root. You need a C11 compiler, GNU Make, pkg-config, SDL **3** and Cairo. Python 3 is only for tests. No ARM toolchain or scope is required.

### macOS

With the Xcode command line tools and Homebrew installed, run

```sh
brew install sdl3 cairo pkg-config
make -C sim -j4
./sim/freehds-sim
```

### Linux

On Ubuntu 26.04, run

```sh
sudo apt install build-essential pkg-config libsdl3-dev libcairo2-dev fonts-dejavu-core python3
make -C sim -j4
./sim/freehds-sim
```

On other Unix systems, use the development packages that provide `pkg-config --cflags --libs sdl3 cairo` and GNU Make (`gmake` on some systems). Window transparency and dragging depend on the desktop.

### Windows x64

Use the **UCRT64** shell from [MSYS2](https://www.msys2.org/). In that shell, install the native Windows libraries and run

```sh
pacman -S --needed make mingw-w64-ucrt-x86_64-{gcc,pkgconf,sdl3,cairo,python}
make -C sim -j4 OS=Windows_NT
./sim/freehds-sim.exe
```

Run it from UCRT64 so Windows can find the DLLs. Keep `assets/` beside the executable on all platforms.

## Controls

Click the buttons, or use these shortcuts. Right-click for the toolbar. Click the model name to change models.

| Key | Action |
| --- | --- |
| **B** / **X** | Show the signal bench / toggle X–Y |
| **Tab** | Cycle through sine and square, UART, I²C, glitch, generator loopback and the bench |
| **M** | Tap for meter, hold for generator |
| **1** to **4**, arrows, **Esc** | Soft keys, adjust, back |
| **Space** | Run or stop, hold for generator output |
| **C**, **H**, **E**, **T** | Channels, timebase, measurements, trigger |
| **A**, **S**, **P** | Auto, system, save screenshot |
| **Ctrl** or **Cmd** with **+**, **−**, **0**, **Q** | Resize, reset size or quit |

Hold the simulated power button for one second to turn off and about 0.4 seconds to restart.

## Tests and SCPI

```sh
make -C sim check
make -C sim check-tcp
```

Use the same `OS=Windows_NT` make argument on Windows. The first command checks circuit math, power cycling, rendering, bench controls, calibration file rejection and UART and I²C decoding. Look in `sim/out/check/` and `sim/out/bench/` for the PNGs. The second runs SDL with a dummy display and checks two TCP connections on an OS-assigned local port.

In the interactive app, one local client can send newline-terminated commands to `127.0.0.1:5025`. Try `*IDN?`. If that port is in use, restart with `--port 0` and read the port from the terminal.

For scripts, `--scpi-stdio` skips the window and TCP listener. Read through `SCPI ready`, then send one command per line. Each response starts with a decimal byte count and a newline, followed by that many bytes. A setter returns a count of zero. See [test_scpi.py](test_scpi.py) for an example that reads multiline decode results.

## Limits

Inputs, calibration, FPGA behavior, meter readings and timing are simulated. The HDS2102S and HDS2202S choices only change the appearance. Use this for UI work and short SCPI exchanges. It cannot verify analog performance, gateware timing, hardware compatibility or a restore procedure. Large streamed transfers are outside the simulator’s 64 KiB reply buffer.
