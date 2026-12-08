# Embedded-OS-Final-Project

### This repository contains all necessary files for functionality of the Flight Data Recorder Final Project in Wokwi, including diagram.json, libraries.txt, sketch.ino, and wokwi-project.txt.
### Additionally, the PowerPoint, Demo Video, and Final Report (in both PDF and .docx format) are included and named accordingly. The Google Slides version of the presentation is recommended at:
https://docs.google.com/presentation/d/1t2Bkr2-HLs8g5GHk0udio2ipcOGWYUCjgZ-P8zFlBtM/edit?pli=1&slide=id.h21c9b5c0ecd80062_0_0#slide=id.h21c9b5c0ecd80062_0_0
### An explanation for what happens in the video can be found in the YouTube description or below:
https://www.youtube.com/watch?v=0ypB3RadyrE


## Demo video explanation:

### 0:00 Program startup and initial debug information
The serial monitor displays a lot of information to help make sure everything started up correctly.

### 0:07 Warning limits on NTC temperature sensors and accelerometer
Adjusting the sensor values in simulation past their warning threshold cause the lit LED to change from green to yellow. The value of each sensor is also displayed every 2 seconds in the serial monitor.

### 0:27 Critical limits on sensors
At a certain point, the sensor readings go from concerning to dangerous and even deadly. Once the sensor readings reach critical, the lit LED changes to red, the buzzer goes off, the entire data-collection part of the system freezes, and the data is written to the SD card. Since Wokwi cannot display SD card contents directly, these are then outputted to the serial monitor.
(After about 2 seconds I muted the buzzer via editing for the rest of the video, since it is painful to listen to and it was enough time to prove it worked.)

### 0:36 Barometer limits
The barometer measures height, and we can't flag too low as critical since the aircraft needs to take off and land. We measure too high as a warning, since aircraft have maximum heights, and also flag descent rates. A sharp descent causes a critical flag.

### 0:52 Missing or broken sensors
We can't directly test a broken sensor inside Wokwi, but we can simulate a sensor losing connection. By typing a specific keybind in the serial monitor ('i' for imu, 'b' for barometer, '1' or '2' for the temperature sensors, and 'r' to reset to all working) the sensors can be simulated as missing. The program detects this, outputs it in the serial monitor, and shows the user by blinking the yellow light.

### 1:08 Panic button and manual unlatch for debugging
The panic button triggers an interrupt to cause the same critical latch as the sensors. The time taken for it to write is also highlighted, though in a real-world scenario it would take longer due to many more samples. For the simulation purposes, the serial monitor command 'u' resets the latch that freezes the program. Note that because the writer task runs with higher priority than loop, which is what checks for serial monitor commands, the unlatch only goes through after the SD card has been fully outputted.

1:16 The demo program
The command 'd' runs a demo program that cycles through 22 different scenarios over the course of about 85 seconds (in this video it is sped up significantly). This covers each sensor sending a warning, going critical, and what happens when sensors fail. Some edge cases are also shown, such as how a critical reading will overwrite the yellow blinking of a failing sensor. The command to stop the demo is 'x'.
