# Adapters and serial settings

OpenXL330 needs a **half-duplex Dynamixel TTL adapter**. Use the U2D2’s three-pin TTL connection or a compatible BusLinker-type adapter. Check that the adapter and its driver support the rate you intend to use. Supply servo power separately as described in [wiring](wiring.md). [U2D2 supported baud rates](https://emanual.robotis.com/docs/en/parts/interface/u2d2/#baudrate)

| System | Example port name |
| --- | --- |
| Linux | `/dev/ttyUSB0` or `/dev/ttyACM0` |
| macOS | `/dev/cu.usbserial-*` or `/dev/cu.usbmodem*` |
| Windows | `COM3` |

Hardware status: Linux and Windows are expected to work, not yet hardware-tested; reports welcome.

Run `openxl330 ports` and use the actual name it prints. Close Dynamixel Wizard and any other controller using the adapter first. On Linux, check your account’s permission to open the device. On Windows, check the adapter driver and COM assignment if no port appears.

`Bus` drains stale input and checks whether the adapter echoes a request. A full-duplex serial adapter or an adapter that returns its own transmit bytes may raise `AdapterEchoes`. Swap to a compatible adapter and reopen. Unexpected input can also latch `BusUncertain`. Check wiring and ID uniqueness before resetting or reopening the connection. [Troubleshooting](troubleshooting.md)

## Baud

The installed firmware boots at 1 Mbaud unless a start-up rate was saved. For motion and telemetry, 1, 2 and 3 Mbaud are available as runtime rates; release 18 also runs at 4 Mbaud and at the slow stock rates 9,600, 57,600 and 115,200 baud. Check that your adapter supports the rate you choose: a rate the adapter refuses is skipped by `scan --all-bauds`. Set the host to the bus’s current rate with `--baud` or `Bus(port, baud=...)`. To change the fleet’s rate, use `openxl330 set-baud --to` or `Bus.set_baud()`. The package checks the destination for duplicate IDs and reports which selected IDs confirmed the change. A unit without confirmed communication may still be at either rate. Scan before resuming control.

First installation uses the actual **stock** baud for discovery. The retained loader uses 57,600 baud. [Firmware installation](install.md)

## FTDI latency

The USB-to-serial driver can add more delay than the wire transmission itself. Measure end-to-end performance on your adapter, under the same bus load and host scheduling as your application.

On macOS, an FTDI adapter such as the U2D2 waits for the chip's 16 ms latency timer on every exchange, and the system driver offers no way to lower it. Reading six servos then takes about 16 ms, so a loop that writes and reads every cycle tops out near 50 Hz. Opening the FTDI chip directly through libusb (for example with pyftdi) does not get around this without root: the system driver stays attached to the same USB endpoint, and reply bytes go missing.

A USB-CDC adapter, such as the BusLinker, has no such timer. On a six-servo arm at 1 Mbaud, a Fast Sync Read took 3.8 ms and a write plus a read 8.2 ms. Writes at 100 Hz with a read every second cycle ran with no errors. Use a CDC adapter for loops of 100 Hz or more on macOS.

On Linux, the library warns if it can read the driver’s FTDI latency timer and its value is above 1 ms. The warning prints the command for the exact device. For example, with `ttyUSB0` and the timer file present, an administrator can lower it until the device is unplugged.

```sh
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
```

On Windows, the FTDI driver's latency timer defaults to 16 ms. Set it to 1 ms in Device Manager: open the adapter's COM port under Ports (COM & LPT), then Properties → Port Settings → Advanced → Latency Timer (msec). The setting is kept for that adapter. The library does not read or warn about it on Windows.

The opening warning can detect certain FTDI devices on macOS. It does not change driver settings. When using a command lease, allow margin for the longest exchange and host scheduling delay you observe.
