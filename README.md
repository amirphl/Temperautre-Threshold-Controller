# Temperature Threshold Controller

An ATmega16 circuit that measures ambient temperature with an LM35 sensor, displays the temperature and threshold on a 16x2 LCD, and sounds a buzzer when the temperature remains above the threshold for about six seconds. The keypad selects the threshold; the seven-segment display shows the selected key.

## Hardware and design files

- ATmega16 running at 1 MHz
- LM35 temperature sensor on ADC0
- 16x2 LCD in four-bit mode
- 4x3 keypad and seven-segment display
- Buzzer and status LEDs

The schematic and PCB were created in Altium Designer. Open `PCB_Project2.PrjPCB` to edit them, or view the previews below.

![Schematic](schematic.PNG)

![PCB](pcb.PNG)

## Prerequisites

Firmware builds require `make`, an AVR GCC toolchain with AVR Libc, and `avr-objcopy`. Host tests require a C99 compiler such as GCC or Clang.

Ubuntu/Debian:

```sh
sudo apt-get update
sudo apt-get install make gcc-avr avr-libc binutils-avr build-essential
```

macOS with Homebrew:

```sh
brew tap osx-cross/avr
brew install avr-gcc make
```

CI verifies the build, tests, and lint checks on a fresh Ubuntu environment with the packages above.

## Build and test

```sh
git clone https://github.com/amirphl/Temperautre-Threshold-Controller.git
cd Temperautre-Threshold-Controller
make all
make test
make lint
```

The build creates `build/firmware.elf` and `build/firmware.hex`. `make test` runs host-side smoke tests for ADC temperature conversion, the sustained-temperature delay, and alarm shutdown. `make lint` treats compiler warnings as errors for both firmware and tests. Run `make clean` to remove generated files.

## Usage

Install `avrdude`, connect your AVR programmer, then flash the firmware (replace `usbasp` with your programmer type):

```sh
make flash PROGRAMMER=usbasp
```

Or invoke `avrdude` directly:

```sh
avrdude -p atmega16 -c usbasp -U flash:w:build/firmware.hex:i
```

Power the circuit and use the keypad to choose a threshold. For example, with the default threshold of 25 °C, a measured temperature of 26 °C starts the timer. If it stays above 25 °C for approximately six seconds, the buzzer and status LED activate. Returning to 25 °C or below stops the timer and turns the buzzer off.

Hardware-in-the-loop flashing and physical sensor behavior require the circuit and programmer; the automated checks cover compilation and controller logic.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for the development workflow and pull request checklist.

## License

This project is licensed under the [MIT License](LICENSE).
