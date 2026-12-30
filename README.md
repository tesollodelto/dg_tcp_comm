# Delto TCP Communication Library

[![CI](https://github.com/tesollodelto/dg_tcp_comm/actions/workflows/ci.yml/badge.svg)](https://github.com/tesollodelto/dg_tcp_comm/actions/workflows/ci.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue?logo=ros)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue?logo=ros)
![ROS 2 Lyrical](https://img.shields.io/badge/ROS_2-Lyrical-orange?logo=ros)

A unified TCP communication library for DELTO grippers (DG-3F, DG-4F, DG-5F, DG-5F-S).

## Supported Models

| Model ID | Model Name | Motors | Bytes/Motor | GPIO | Sensor |
|----------|------------|--------|-------------|------|--------|
| 0x3F01 | DG-3F B | 12 | 5 | Yes | -- |
| 0x3F02 | DG-3F M | 12 | 8 | Yes | F/T, TACTILE_M |
| 0x4F02 | DG-4F | 18 | 8 | Yes | F/T, TACTILE_M |
| 0x5F12 | DG-5F Left | 20 | 8 | Yes | F/T, TACTILE_M |
| 0x5F22 | DG-5F Right | 20 | 8 | Yes | F/T, TACTILE_M |
| 0x5F14 | DG-5F-S Left | 20 | 8 | -- | F/T, TACTILE_S |
| 0x5F24 | DG-5F-S Right | 20 | 8 | -- | F/T, TACTILE_S |
| 0x5F34 | DG-5F-S15 Left | 15 | 8 | -- | TACTILE_S |
| 0x5F44 | DG-5F-S15 Right | 15 | 8 | -- | TACTILE_S |

## Sensor Types

The sensor type is auto-detected from firmware via `GET_VERSION`:

| Type | Value | Description | Data per finger |
|------|-------|-------------|-----------------|
| `NONE` | 0x00 | No sensor | -- |
| `FT_6AXIS` | 0x01 | 6-axis force/torque | 12 bytes |
| `FT_3AXIS` | 0x02 | 3-axis force/torque | 12 bytes |
| `TACTILE_M` | 0x03 | Tactile matrix 3x5 | 15 bytes (uint8) |
| `FT_4AXIS` / `FT_6AXIS_S` | 0x04 | 4-axis force/torque; on firmware 4 the 6-axis sensor of the S models | 12 bytes |
| `TACTILE_S` | 0x05 | Tactile matrix 3x6 | 36 bytes (uint16) |
| `TACTILE_M_HIGH` | 0x06 | Tactile matrix 8x12, 12 bit | 192 bytes (uint16) |
| `TACTILE_M_3D` | 0x07 | Total force and 52 cells, x/y/z each | 159 bytes |
| `TACTILE_M_TYPE2` | 0x08 | 19 cells, signed | 38 bytes (int16) |

All fingers must carry the same sensor type.

## Firmware 4

- Positions keep their units: 0.1° per count, 0.01° on the S models. DGSDK 3.0.0
  reads them the same way.
- The version reply is longer (136 bytes): it also lists the modules, first the
  motors, then the fingertips, with application version, bootloader version and
  type. `Connect()` prints them and `GetModules()` returns them. Some grippers
  leave the list blank.
- With the 6-axis sensors, the contact points of all fingers (6 bytes each) follow
  the sensor values of all fingers. DGSDK 3.0.0 reads the same. The length of the
  reply tells whether they are there.
- If the length fits neither, the fingertip data is skipped with a warning. Motor
  data, GPIO and the error code are still valid, because GPIO and the error code
  are read from the end of the reply.
- Contact points (`fingertip_position`) are 3 x int16 in µm. They stay 0 until
  `SetContactMode(true)`, which must be repeated after every `Connect()`.

## Usage

### Basic Example

```cpp
#include "delto_tcp_comm/delto_developer_TCP.hpp"

// Connect to DG-5F (with GPIO and F/T sensor enabled)
DeltoTCP::Communication comm("169.254.186.72", 502, 0x5F12, true, true);
comm.Connect();

// Read data
auto data = comm.GetData();
for (size_t i = 0; i < data.joint.size(); i++) {
    std::cout << "Joint " << i << ": " << data.joint[i] << " rad" << std::endl;
}

// Send duty command
std::vector<int> duty(20, 0);
comm.SendDuty(duty);

// GPIO control
comm.SetGPIO(true, false, false);

// Set F/T sensor offset (zero calibration)
comm.SetFTSensorOffset();

// Contact points of the 6-axis fingertips (firmware >= 4)
comm.SetContactMode(true);

comm.Disconnect();
```

### Adding as Dependency

`package.xml`:
```xml
<depend>delto_tcp_comm</depend>
```

`CMakeLists.txt`:
```cmake
find_package(delto_tcp_comm REQUIRED)

target_link_libraries(your_target
  delto_tcp_comm::delto_tcp_comm
)
```

## Protocol

### Motor Data (8 bytes/motor - New Models)
| Offset | Size | Description |
|--------|------|-------------|
| 0 | 1 | Motor ID |
| 1-2 | 2 | Position (0.1°; 0.01° on S models) |
| 3-4 | 2 | Current (mA) |
| 5-6 | 2 | Temperature (0.1°C) |
| 7 | 1 | Velocity (1 RPM) |

### Motor Data (5 bytes/motor - Legacy DG3F-B)
| Offset | Size | Description |
|--------|------|-------------|
| 0 | 1 | Motor ID |
| 1-2 | 2 | Position (0.1°) |
| 3-4 | 2 | Current (mA) |

### F/T Sensor Data (12 bytes/finger)
- 6 axes x 2 bytes per finger
- Force (Fx, Fy, Fz): 0.1 N units
- Torque (Tx, Ty, Tz): 1 mNm units

### Tactile M Data (15 bytes/finger)
- 3x5 grid, 1 byte per cell (uint8)

### Tactile S Data (36 bytes/finger)
- 3x6 grid, 2 bytes per cell (uint16)

### Tactile M High Data (192 bytes/finger)
- 8x12 grid, 2 bytes per cell (uint16, 12 bit)

### Tactile M 3D Data (159 bytes/finger)
- Total force x, y, z in 0.1 N, then x, y, z of 52 cells in 0.02 N
- 1 byte each; x and y signed, z unsigned

### Tactile M Type 2 Data (38 bytes/finger)
- 19 cells, 2 bytes per cell (int16)

### Error Code (2 bytes, firmware ≥ 3)
- 0 = OK, 400 + N = module N. Returned as `error_code`.

### GPIO Data (4 bytes)
- Output 1-3, Input 1
- Level: 0 = 0V, 1 = 24V

## Build

```bash
cd ~/your_ws
colcon build --packages-select delto_tcp_comm
```
