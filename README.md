# flight-logic-fw

Flight Logic FW on STM32F413

System Clock: External Oscillator @ 25 MHz

## Programming the MCU

### To Clean the Build

```
make clean
```

### To Build

```
./build.sh
```

### To Flash

```
./build.sh --flash
```

## SPI Flash

Use USART2 with STLINK to communicate with Board

### Download and Plot a Flight

Install the Python dependencies, then run the script with the board's serial port
and the desired CSV filename.

```sh
python -m pip install pyserial matplotlib pandas
python flight_log.py COM14 flight.csv
```

This downloads and verifies the log and writes `flight.csv` and `flight.png`.
The altitude panel overlays pressure-derived and filtered altitude in feet.
Both filenames must be available. Use `--baud 500000` for the lower serial
rate or `--title "My title"` to override the chart title.

### To Erase SPI Flash

```
LOG CLEAR\n
```

Then send

```
LOG STATUS\n
```

Until the MCU returns

```
LOG READY\n
```
