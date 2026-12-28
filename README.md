# libj2534_sm2

Linux J2534 v04.04 PassThru driver for the Scanmatik SM2 PRO (`USB 20a2:0001`), in plain C.

Scanmatik only ships Windows and Android drivers. This one talks to the device straight through usbdevfs, no libusb and no kernel module.

> ⚠️ This talks to vehicle control modules. No warranty, you are responsible for what you do with it.

Not made by or affiliated with Scanmatik. The protocol was worked out from their driver for interoperability, there's no vendor code or binaries in here.

## What works

Bench-tested against a T8 on HS-CAN and an OG 9-5 DICE on K-line:

- `CAN` on 6/14, `CAN_PS` on 6/14, 3/11, 12/13, 13/12, `SW_CAN_PS` on pin 1
- `ISO9141` and `ISO14230` on 7 (K) and 15 (L), the `_PS` forms on any K pin (1-3, 6-15) with or without an L pin
- `FAST_INIT`. `FIVE_BAUD_INIT` is in but not bench-tested yet
- PASS and BLOCK filters. On CAN they run in the SM2's firmware on the CAN id (64 per channel), on K-line and J1850 in the driver
- `READ_VBATT`, `GET_CONFIG` / `SET_CONFIG` (`DATA_RATE`, `LOOPBACK`, `J1962_PINS`, `P1_MAX`, `P3_MIN`, `P4_MIN`, `TIDLE`, `TINIL`, `TWUP`, `W0`-`W5`, `PARITY`, `DATA_BITS`, `FIVE_BAUD_MOD`, `SW_CAN_HS_DATA_RATE`), `CLEAR_TX_BUFFER`, `CLEAR_RX_BUFFER`, `CLEAR_MSG_FILTERS`

`J1850VPW` (GM Class 2) on pin 2, bench-tested against two other VPW nodes: 10.4k, and 4x with `DATA_RATE` 41600 at connect or switched on an open channel. Messages up to 4128 bytes for 4x block transfers (nothing over 11 bytes tried yet). `LOOPBACK` comes from the SM2's own echo of what it sent. Received frames come without the CRC (`ExtraDataIndex` = `DataSize`), same as the vendor DLL.

Not yet: ISO15765, periodic messages, `J1850PWM`, `SW_CAN_HV_TX`, programming voltage. `SW_CAN_HS` / `SW_CAN_NS` only change the speed for now.

## Hardware limits

The SM2 PRO has two CAN controllers. SW-CAN (pin 1) and HS-CAN (6/14) share one, MS-CAN and 12/13 have the other. So SW-CAN and HS-CAN can't be open at the same time, the second connect gets `ERR_CHANNEL_IN_USE`. That's the hardware, the firmware refuses it and the Windows driver does the same.

There's one K-line UART, so one K-line channel at a time and on one K pin. If your modules sit on both 7 and 8 (OG 9-5) bridge the pins, same as with a KKL cable.

J1850 has its own controller, so a `J1850VPW` channel can be open next to CAN and K-line. Only pin 2 can't be shared: K-line on pin 2 and J1850 exclude each other.

## Firmware

It speaks the protocol of main firmware `0x1070`, what Scanmatik software 2.21.32 puts on the device. Other firmware is refused at `PassThruOpen` with a message saying what it found. Newer Scanmatik software (2.22.x) changed the command set and wants a different firmware.

## Build and install

```sh
make
make install    # ~/.passthru/libj2534_sm2.so + ~/.passthru/sm2.json
```

Access to the USB node needs a udev rule:

```sh
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="20a2", ATTR{idProduct}=="0001", GROUP="uucp", MODE="0660", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/72-scanmatik.rules
sudo udevadm control --reload
sudo udevadm trigger
```

`PassThruOpen` takes the first SM2 it finds in `/sys/bus/usb/devices`, or `pName` / `$SM2_DEVICE` if it's a `/dev/bus/usb/BBB/DDD` path.

## License

Apache-2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
