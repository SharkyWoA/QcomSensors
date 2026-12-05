# QcomSensors

> [!CAUTION]
> **分发声明：请勿将本项目及其发布文件发布或转载至酷安，严禁使用任何中国的网盘进行分发。**

Qualcomm SSC FastRPC sensor hub (QSH ALS ambient light sensor, IMU, Hall lid sensor) driver (`QcomSensors.inf`, v2.2.3.0) for Windows 11 ARM64 on Xiaomi Pad 6S Pro (`sheng`).

## Contents

- **Sensor Hub & HID Reporting** (`src/QcomSensors.c`, `src/sns_adsp_hw.c`, `src/sns_als_engine.h`, `src/qsh_als_proto.h`, `src/qsh_pb.h`):
  - QSH protobuf ALS engine, deduplicated Hall cover/lid callbacks, and GSIV 240 ISR stray-IRQ defense with D0/resume GIC-600 `1/1/0` self-heal
- **ADSP / FastRPC Transport** (`src/qcom_adsp/*`, `src/qcom_fastrpc_proto.h`, `src/qcom_fastrpc_listener.h`, `src/qcom_tftp_qrtr.h`):
  - SMEM, GLINK, SMP2P, QRTR, RPMh, and FastRPC listener transport
- **Host Unit Tests**: `tests/test_fastrpc_host.c`, `tests/test_fastrpc_listener_host.c`, `tests/test_qsh_als_host.c`

Part of [`SharkyWoA/SharkyWoA-sheng`](https://github.com/SharkyWoA/SharkyWoA-sheng).

## License

This project is free software: you can redistribute it and/or modify it under the terms of the **GNU Affero General Public License** as published by the Free Software Foundation, either **version 3** of the License, or (at your option) any later version (`AGPL-3.0-or-later`).

This program is distributed in the hope that it will be useful, but **WITHOUT ANY WARRANTY**; without even the implied warranty of **MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE**. See the [LICENSE](LICENSE) file for the full GNU Affero General Public License v3.0 text.
