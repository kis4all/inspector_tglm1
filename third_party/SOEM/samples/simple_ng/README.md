# LS Mecapion L7NH Servo Drive Torque Control Example

This example demonstrates how to control an LS Mecapion L7NH servo drive in torque control mode using the SOEM (Simple Open EtherCAT Master) library.

## Overview

This modified version of the simple_ng example is configured to:
- Connect to LS Mecapion L7NH EtherCAT servo drives
- Set the drives to torque control mode (CiA 402 mode 0x04)
- Apply 20% of maximum torque continuously
- Monitor drive status and actual torque values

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
3. Sets operation mode to torque control (0x04)
4. Enables operation (0x0F)
5. Sets target torque to 20% (assumed to be 200 units where 1000 = 100% torque)

## Building

Make sure SOEM is built first. If using CMake in the SOEM root directory:

```bash
mkdir build
cd build
cmake ..
make
```

This should build both the original `simple_ng` and the new `simple_ng_mod` executables.

## Usage

```bash
sudo ./simple_ng_mod eth0
```

Replace `eth0` with your actual network interface name that connects to the servo drives.

## Expected Output

The program will:
1. Initialize EtherCAT communication
2. Configure each detected L7NH servo drive for torque control
3. Run for 100 iterations (approx. 5 seconds) with 20% torque applied
4. Display status information including status word, actual torque, and operation mode
5. Safely stop the servo drives

## Notes

- The actual torque units might vary depending on your specific L7NH drive configuration
- The PDO mapping might need adjustment based on your ESI file specification
- For real-time torque control, process data objects (PDOs) should be used rather than SDOs for performance
- Always ensure the mechanical system is safe before applying torque
- Torque value of 200 represents 20% if the maximum torque is 1000 units, adjust as needed based on your drive's specification

## Troubleshooting

1. **No slaves found**: Check physical connections and network interface name
2. **State transition errors**: Check if the drive has any faults or alarms
3. **Communication timeouts**: Check cable quality and network configuration
4. **Unexpected torque**: Verify the torque units and scaling in your specific drive configuration

## Safety Warning

Always ensure the mechanical system is safe before running this example. Applying torque to a servo motor can cause unexpected movement. Ensure proper safety protocols are followed.