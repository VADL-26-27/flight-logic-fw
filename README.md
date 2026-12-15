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

### Download and plot a flight

From the repository root, install the dependencies once in your Python environment.

```
python -m pip install -r requirements.txt
```

Close any serial monitor using the port. Supply the port and a new name without an extension.

```
python test/flight_log.py COM14 flight1
```

This saves the raw dump as `flight1.bin`, verifies it, and writes `flight1.csv`,
`flight1_imu2.csv` and `flight1.png`. With IMU 2 data it also writes
`flight1_compare.png`. The command leaves the board log intact and refuses to
overwrite existing files. Use a path like `logs/flight1` to choose an output folder.
The serial speed is 1000000 baud.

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
