# xsens_mtw_client

[![Build](https://github.com/horus-arch/xsens_mtw_client/actions/workflows/build.yml/badge.svg)](https://github.com/horus-arch/xsens_mtw_client/actions/workflows/build.yml)
[![Test](https://github.com/horus-arch/xsens_mtw_client/actions/workflows/test.yml/badge.svg)](https://github.com/horus-arch/xsens_mtw_client/actions/workflows/test.yml)
[![Lint](https://github.com/horus-arch/xsens_mtw_client/actions/workflows/lint.yml/badge.svg)](https://github.com/horus-arch/xsens_mtw_client/actions/workflows/lint.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

C++ library for the **Xsens MTw** motion trackers, through their Awinda station.

<p align="center">
  <img src="docs/images/awinda.jpg" width="700" alt="The Awinda station with its MTw sensors">
</p>

## Features

- Acceleration, angular velocity, magnetic field, air pressure and orientation
- Data of each sensor by itself, or of all sensors together
- Orientation, with the filter VQF, a complementary filter, or the one of Xsens
- Gyroscope calibration
- Time of the measurement or of the arrival
- Critical and optional sensors
- Sync support, inputs and outputs
- Low delay on the USB port
- Rate, calibration, battery and radio report
- Sensor scan and power off

## Architecture

You call the client from your thread. Xsens calls a listener on its own thread, which gives each packet its time and puts it into a queue. The thread of this library calculates the values, and calls your callbacks. A **sample** is one sensor at one moment. A **frame** is all sensors at one moment.

The data can come to you, or you ask for it: each callback of the data has its `getLatest`, which copies the newest value and never waits. That is for a loop with its own rate, as a controller. A callback gets every value, `getLatest` only the last one.

```mermaid
flowchart LR
    subgraph caller["Caller thread"]
        direction TB
        connection["<b>Connection</b><br/>connect · disconnect<br/>startStreaming · stopStreaming"]
        sync["<b>Sync</b><br/>sendTrigger"]
        calibration["<b>Calibration</b><br/>calibrate"]
    end

    station(("Awinda<br/>station"))

    subgraph xsens["Xsens thread"]
        listener["Listener<br/>packets · time"]
    end

    subgraph library["Library thread"]
        direction TB
        client["Client<br/>triggers · losses"]
        sensor["Sensor, one for each MTw<br/>rate · offset · orientation"]
        grouper["SampleGrouper<br/>samples of one moment"]
        client --> sensor --> grouper
    end

    subgraph callbacks["Callbacks"]
        direction TB
        error["onError<br/>onWarning"]
        trigger["onTrigger"]
        data["onData"]
        frame["onFrame"]
    end

    connection -->|"settings, start, stop"| station
    sync --> station
    calibration --> sensor
    station -->|"radio and USB"| listener
    listener -->|"queue"| client
    client -->|"silent or lost"| error
    client --> trigger
    sensor --> data
    grouper --> frame
```

## The folder

| Folder | What goes in |
|---|---|
| `include/xsens_mtw_client/` | the headers for whoever uses the library |
| `src/` | the code, in groups: `client`, `connection`, `sensors`, `filters` and `timing` |
| `examples/` | a small program that lists the sensors and prints the data |
| `tests/` | the tests, without and with hardware |
| `docs/` | the pictures, and the settings for the pages of the code |
| `cmake/` | finding the library of Xsens, warnings, sanitizers |
| `third_party/` | the filters VQF and imu_tools |

## Requirements

Ubuntu 24.04.

| What | Version | For |
|---|---|---|
| [MT SDK of Xsens](https://www.xsens.com/support/software-documentation) | 2022.2 | talking to the station and the sensors |
| CMake | 3.16 | building |
| C++ compiler | C++17 | building |
| GTest | any | the tests |
| Doxygen, Graphviz | any | the documentation, optional |

**The MT SDK** is inside the download "MT Software Suite 2022.2" for Linux, on [this page of Xsens](https://www.xsens.com/support/software-documentation). 2022.2 is the [version for the Awinda](https://www.movella.com/hubfs/Downloads/Software/MTSS/Releases/2022.2.0-stable-Awinda/MT%20Software%20Suite%202022.2%20stable%20release%20for%20Awinda.pdf). Only the SDK is needed, not the MT Manager or the other programs:

```bash
sudo ./mtsdk_linux-x64_2022.2.sh
```

It asks for a folder. With its default, `/usr/local/xsens`, CMake finds it by itself. With another one, tell CMake where it is:

```bash
export XSENS_SDK_DIR=/your/folder
```

The license of the SDK does not let us copy it, so nothing of it is in this repository.

**The rights to open the station:** your user must be in the group `dialout`. Then log out and in.

```bash
sudo usermod -aG dialout $USER
```

## Build

```bash
make build
```

This builds the library, the example and the tests. `make` alone shows all commands. `colcon build` works too, and leaves the tests out. All options are explained at the top of [CMakeLists.txt](CMakeLists.txt). Another CMake project uses the library with `find_package(xsens_mtw_client REQUIRED)` and the target `xsens_mtw_client::xsens_mtw_client`.

## Usage

1. Plug in the USB cable of the station, and close every other program of Xsens. The power supply is not needed: it charges the sensors, and keeps the station on while the USB cable is out.
2. Take the sensors out of the station, or move them: that wakes them up. When no program has used them for some time, they sleep again.
3. List them. This gives the numbers that the settings need; they are also printed on the sensors.

```bash
./build/xsens_mtw_monitor
```

4. Print the data of the ones you want, one or more, until Ctrl-C:

```bash
./build/xsens_mtw_monitor 00B4A1C2 00B4A1C3
```

For your own program, start from [examples/xsens_mtw_monitor.cpp](examples/xsens_mtw_monitor.cpp): it lists the sensors, connects, calibrates and prints the data. Every call is explained in [client.hpp](include/xsens_mtw_client/client.hpp), every setting and every value in [types.hpp](include/xsens_mtw_client/types.hpp). What is rarely changed is a constant at the top of the file that uses it: the gains of VQF are in [vqf_filter.cpp](src/filters/vqf_filter.cpp).

> [!IMPORTANT]
> - **Nothing calibrates by itself.** Keep all sensors still for `calibrate`: it measures the offset of each gyroscope in 3 s, and the orientation begins again with heading 0, but not that of the filters of Xsens. VQF also corrects up to 2 °/s by itself, but only for the orientation; the complementary filter corrects nothing.
> - **After some time without data the calibration of a sensor is lost,** as with a new connection: nobody knows how it has turned. The data goes on, `report()` says "not calibrated", and `calibrate` starts it again.
> - **You say what must work,** with `critical`: `all`, `none`, or the names of some sensors. Without them `connect` fails, and losing one later is an error. The rest is only a warning in `report()`.
> - **Each sensor has its own heading** with the filters of this library, unless VQF uses the `magnetometer`. Point all of them the same way for `calibrate`.
> - **The filters of Xsens start with the magnetic heading.** Steel or a magnet nearby makes it wrong.
> - **A sensor that is switched off with `setPower`** comes back only with its button.
> - **A sensor that was out of reach** sends its data again by itself. One that was switched off or charged does not: call `disconnect` and `connect`.
> - **The station does not connect again by itself.** The library says when it is gone: call `connect` again, then calibrate.

### Rates

More sensors, lower rate:

| Sensors | Highest rate |
|---|---|
| 1 to 5 | 120 Hz |
| 6 to 9 | 100 Hz |
| 10 | 80 Hz |
| 11 to 20 | 60 Hz |
| 21 to 32 | 40 Hz |

All sensors that have joined count, so by default only the ones in your settings can join. The air pressure comes less often than the rest: 50 times per second at 100 Hz.

`Sample::time` is when it was measured, estimated from the counter of the station and the arrivals: all samples of one moment have the same. With `time_source` set to `ARRIVAL` it is when it arrived.

### Axes and units

<p align="center">
  <img src="docs/images/sensor_axes.png" width="260" alt="The x, y and z axes of a sensor">
</p>

| Value | Unit | Axes |
|---|---|---|
| Acceleration, with gravity | m/s² | sensor |
| Angular velocity | rad/s | sensor |
| Magnetic field | T | sensor |
| Orientation | quaternion w, x, y, z | from the sensor to a fixed frame, z up |
| Acceleration without gravity | m/s² | fixed frame |
| Air pressure | Pa | |

A missing value is `NaN`. The magnetic field is `NaN` as long as `magnetic_unit` is 0: Xsens does not say its unit.

### Sensor placement

Where to wear each sensor: [Sensor Placement in Xsens Awinda System](https://base.xsens.com/vforcesite/articles/en_US/Knowledge/Sensor-Placement-in-Xsens-Awinda-System).

### When something goes wrong

| What you see | What to do |
|---|---|
| there is no station | look at its USB cable, and close every other program of Xsens |
| it does not connect, and the lights of the station go on blinking | a program ended without closing it: pull out its USB cable and its power supply for a moment, and start again |
| a sensor is missing | move it, that wakes it up: it sleeps when no program has used it for some time. It must be out of the station |
| all sensors are missing after the USB cable was out | without its power supply the station was off too. The sensors go on blinking for some time as if they were connected: wait until they stop, then move them |
| too little data arrives | another `radio_channel`, or the station nearer to the person |

## Tests

| Tests | Needs | What they check |
|---|---|---|
| Unit | nothing | settings and calculations |
| Feature | the station and sensors | each feature, one by one |
| Performance | the station and sensors | rate, jitter, and the latency of each layer |

The unit tests:

```bash
make test
```

For the other two, lay the sensors flat and still on a table. They use all sensors that are switched on, or only the ones whose numbers you give. The last two feature tests ask you to connect a sync cable, and to pull out the USB cable while the power supply is in. Without them: `--gtest_filter=-Interactive*`.

```bash
./build/feature_test
```

```bash
./build/performance_test --rate 100 --seconds 60
```

The performance test prints its results, and saves them with all values in `performance_results/`. A failed limit is not always a fault of the software: the distance to the station, other radio traffic or a busy computer can cause it too.

## Documentation

- **The device:** [MTw Awinda User Manual](https://www.xsens.com/hubfs/Downloads/Manuals/MTw_Awinda_User_Manual.pdf). The manual of its library is in the folder `doc` of the SDK.
- **The code:** this writes `build/docs/html/index.html`

```bash
make docs
```

## Contributing

- Install the tools once, and the checks at each commit once in your clone:

```bash
sudo apt install make clang-format clang-tidy cppcheck pre-commit doxygen graphviz
```

```bash
pre-commit install
```

- `make format` corrects the format. `make check` runs everything quick: do it before a push.
- Only the unit tests run on GitHub. Before a pull request, run the feature and performance tests with a station and sensors.
- A new feature needs a test.

## Acknowledgements

- Daniel Laidig, for [VQF](https://github.com/dlaidig/vqf), the orientation filter used in this library ([license](third_party/vqf/LICENSE)). The method is described in D. Laidig and T. Seel, [VQF: Highly accurate IMU orientation estimation with bias estimation and magnetic disturbance rejection](https://doi.org/10.1016/j.inffus.2022.10.014), Information Fusion, 2023.
- Roberto G. Valenti, for the complementary filter of [imu_tools](https://github.com/CCNYRoboticsLab/imu_tools), also used in this library ([license](third_party/imu_tools/LICENSE)). The method is described in R. G. Valenti, I. Dryanovski and J. Xiao, [Keeping a Good Attitude: A Quaternion-Based Orientation Filter for IMUs and MARGs](https://doi.org/10.3390/s150819302), Sensors, 2015.
- Kevin Sommler, for [xsens_mtw_driver_ros2](https://github.com/ksomml/xsens_mtw_driver_ros2), a ROS 2 driver for the same sensors.

## License

MIT, see [LICENSE](LICENSE).
