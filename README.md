# EMG-controlled prosthetic hand prototype

A BEng graduation project exploring how forearm muscle activity can control a tendon-driven robotic hand and wrist. The Arduino Uno R3 firmware takes a conditioned electromyography (EMG) envelope or synthetic samples, detects pulses, and maps them to grip and wrist commands.

## Contents

| Path | What it contains |
| --- | --- |
| [Firmware](firmware/EMG_Prosthetic_Hand/EMG_Prosthetic_Hand.ino) | Arduino sketch with simulated inputs, manual commands, and provisional one- and two-channel gesture recognition |
| [Firmware guide](firmware/README.md) | Serial commands, sample sequences, wiring, calibration, and test status |
| [Synthetic EMG generator](simulation/EMG_Signals_test1.m) | MATLAB script that generates and plots two synthetic electrode signals at 4 kHz |
| [Filter coefficients](simulation/EMG_notch.m) | Separate 2 kHz MATLAB example for a 50 Hz notch and 5 Hz envelope smoother |

## Run the USB-only demo

1. In Arduino IDE, install the **Arduino AVR Boards** package and the [Arduino Servo library](https://github.com/arduino-libraries/Servo). Open `firmware/EMG_Prosthetic_Hand/EMG_Prosthetic_Hand.ino` and choose **Arduino Uno**. Click **Verify** to compile.
2. For the serial demo, upload to a USB-connected Uno with the servos and EMG sensor disconnected. Open Serial Monitor at **115200 baud**, with the line ending set to **Newline**. The sketch starts disarmed in `SIM` and leaves servo outputs detached.
3. Send `GRIP PRECISION`, wait about one second, then send `STATUS`. Send `RELEASE` to simulate opening the same fingers. Use `HELP` for available commands or follow the synthetic EMG examples in the firmware guide.

To explore the signal processing in MATLAB, run each script separately. The synthetic generator creates the workspace variables `EMG_Electrode1` and `EMG_Electrode2`. The filter example calculates coefficients for its own 2 kHz sample rate. The Arduino firmware samples the conditioned envelope at 100 Hz.

## Development status

The sketch compiles for the Uno, and both scripts run in MATLAB. Earlier host tests exercised simulated motion, gesture recognition, and fault handling. Hardware calibration fields are unset. Physical actuation, electrode-connected operation, recognition accuracy, and grip performance remain unverified. Timed servo commands estimate travel. This prototype is for bench development.

## License

Project source and documentation are available under the [MIT License](LICENSE). Third-party dependencies are installed separately under their own terms.
