# LS Mecapion L7NH Servo Drive Velocity Control Example

This example demonstrates how to control an LS Mecapion L7NH servo drive in velocity control mode using the SOEM (Simple Open EtherCAT Master) library.

## Overview

This example is configured to:
- Connect to LS Mecapion L7NH EtherCAT servo drives
- Set the drives to velocity control mode (CiA 402 mode 0x02)
- Apply a target velocity of 100 RPM
- Monitor drive status and actual velocity values

## Prerequisites

- LS Mecapion L7NH servo drive with EtherCAT interface
- ESI file: `LS_Mecapion_EtherCAT_Drive_V0.98e_20250711.xml`
- Properly configured hardware connections
- SOEM library properly built and installed

## Hardware Setup

1. Connect your PC's Ethernet port to the first L7NH servo drive
2. Daisy-chain additional drives if needed
3. Make sure all drives are properly powered

## Configuration Notes

The code is set up to control the servo drive using the standard CiA 402 state machine:
1. First transitions to "Shutdown" state (0x06)
2. Then to "Switched On" state (0x07) 
3. Sets operation mode to velocity control (0x02)
4. Enables operation (0x0F)
5. Sets target velocity to 100 RPM

Note: The actual velocity units and conversion to RPM might vary depending on your specific L7NH drive configuration. The default unit in CiA 402 for velocity is typically in 0.1 RPM increments, so 100 RPM would be sent as 1000 units, but this depends on the specific drive implementation.

## Building

Make sure SOEM is built first. If using CMake in the SOEM root directory:

```bash
mkdir build
cd build
cmake ..
make
```

This should build `simple_ng`, `simple_ng_mod`, and the new `simple_ng_vel` executables.

## Usage

```bash
sudo ./simple_ng_vel eth0
```

Replace `eth0` with your actual network interface name that connects to the servo drives.

## Expected Output

The program will:
1. Initialize EtherCAT communication
2. Configure each detected L7NH servo drive for velocity control
3. Run for 100 iterations (approx. 5 seconds) with 100 RPM target velocity
4. Display status information including status word, actual velocity, and operation mode
5. Safely stop the servo drives

## Notes

- The actual velocity units might vary depending on your specific L7NH drive configuration
- The PDO mapping might need adjustment based on your ESI file specification
- For real-time velocity control, process data objects (PDOs) should be used rather than SDOs for performance
- Always ensure the mechanical system is safe before applying velocity control
- Target velocity value of 100 represents 100 RPM, adjust as needed based on your drive's specification

## Troubleshooting

1. **No slaves found**: Check physical connections and network interface name
2. **State transition errors**: Check if the drive has any faults or alarms
3. **Communication timeouts**: Check cable quality and network configuration
4. **Unexpected velocity**: Verify the velocity units and scaling in your specific drive configuration

## Safety Warning

Always ensure the mechanical system is safe before running this example. Applying velocity commands to a servo motor can cause unexpected movement. Ensure proper safety protocols are followed.