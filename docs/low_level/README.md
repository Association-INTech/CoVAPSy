_Documentation of the car's state in 2026/2027_  
# Low level
The low level part of the project is the code that runs on the Arduino nano. It manages the communication with the motors, the speed control, the reading of the battery voltages and the buzzer.  It is possible, on the Awake Hat circuit board, to change jumpers to give control of the motors and the generation of 3v3 power to the Raspberry Pi.  
The low level is different from the rest of the project because the code is compiled and runs directly on the microcontroller. Rather than writing python files in the file system and running them with uv, we use Arduino IDE or an equivalent tool to compile and upload the code to the Arduino's flash memory. The low level code files that are located in the Raspberry Pi's file system are never executed and changing it is useless. To change the code running on the Arduino, you need to recompile and reflash the code via the Arduino's usb port.  

The Arduino receives a target speed and a target direction from the Raspberry Pi and gives commands to the motors to match those targets.  

### Setup with Arduino IDE
The simplest way to program the Arduino is to use Arduino IDE. All you has to do is copy-paste the code in a new sketch, connect the Arduino in your computer, and use the button in the user interface to upload the code.  
(Someone who actually uses it should write a more complete guide, I think there are things to do to load the right libraries)  

### Setup with Platformio
Sadly, not all computers are able to run Arduino IDE. An alternative is using [Platformio](https://platformio.org/install). I personally use the CLI version, installed via `apt`. 
To activate it, in my installation, you need to activate the virtual environment:  
```
cd ~/.platformio/penv
source bin/activate
```
Then, you need to create a project. Create a new directory and place the following files in it:  
```
Projet
├─ platformio.ini
└─ src/
   └─ ...
```
The `src/` directory contains the code that you want to upload to the Arduino. You need to copy all your code files to it when you want to compile. It may be useful to create a bash file to do it automatically for you.  
Once you have added every file to `src/`, you can compile them. To do that, you need to tell platformio how to compile. That's what the `platformio.ini` file is for.  
The board we use is a Arduino Nano Atmega 328p. The file must look like this:  
```
[env:board]
platform = atmelavr
board = nanoatmega328
framework = arduino
targets = upload

upload_speed = 115200 # Important pour notre carte ! Ça marche pas sinon
monitor_speed = 115200

lib_deps =
	arduino-libraries/Servo
	greygnome/EnableInterrupt
```
Of course, you need to list every library you use. At the time of writing of this document, the only libraries needed are `Servo` and `EnableInterrupt`.  
If you need a library that you forgot to include, platformio will kindly tell you during compilation. For example, if I forget to indicate that I use `arduino-librairies/Servo`:  
```
***************************************************************
* Looking for Servo.h dependency? Check our library registry!
*
* CLI  > platformio lib search "header:Servo.h"
* Web  > https://registry.platformio.org/search?q=header:Servo.h
*
***************************************************************
```
You only have to run the command `platformio lib search "header:Servo.h"`, and add to the `lib_deps` list the first result:
```
arduino-libraries/Servo
Library • 1.3.0 • Published on Thu Nov  6 12:05:42 2025
Allows Arduino boards to control a variety of servo motors. This library can control a great number of servos.
It makes careful use of timers: the library can control 12 servos using only 1 timer.
On the Arduino Due you can control up to 60 servos.
```
The command to compile the project is:  
```
pio run -e board
```
All of this is a bit long to do the first time, but at least it's a viable alternative to Arduino IDE.  

### Voltage measure
The Arduino measures the voltage of both batteries to transmit them to the Raspberry Pi, that then displays them on the mezzanine's screen. To do this, the potentials of the `+` side of both batteries pass through the Interface / Hat connection and arrive on analog pins of the Arduino (`A2` for the LiPo, `A3` for the NiMh).  
These voltages would be too high for the Arduino to handle and would damage the pins if we didn't protect them. We use voltage dividers for this.  
![Voltage divider schema](media/pont_div.png)  
We can deduce the following formula:  
![Voltage divider formula](media/formule.png)  
Inside the code, we use it:  
```
  voltage_LiPo = analogRead(sensorPin_Lipo) * (5.0 / 1023.0);
  voltage_NiMh = analogRead(sensorPin_NiMh) * (5.0 / 1023.0);
  voltage_LiPo = voltage_LiPo * ((r1_LiPo + r2_LiPo) / r1_LiPo);
  voltage_NiMh = voltage_NiMh * ((r1_NiMh + r2_NiMh) / r1_NiMh);
```
The formula `(5.0 / 1023.0)` corresponds to a cross multiplication to get the measured voltage. An analog pin discretizes the received voltage (5V maximum) into 1024 steps of 4.88mV, because `5V / 1024 = 4.88mV`. After the read, the program receives a number between 0 and 1023 so the real measured voltage can be obtained by multiplying the number by the width of the voltage steps.  
The resistors used on the cars, at the time of writing, have the following values:  
* R1 = 560 Ω
* R2 = 1 kΩ  

The measured voltages are then transmitted to the Raspberry Pi via I²C communication.  
It can be useful to note that on car number 1, we have R2 = 1.5 kΩ, until we redo its electronics on the same format as car number 2.  

### Communication avec les moteurs
The motors are driven by calls to the Arduino Servo library. It have not studied the driver yet (it's a Tamiya ESC, technical documentation is hard to find), but the basic controls of the motors are rather simple. The Arduino sends [pwm](https://en.wikipedia.org/wiki/Pulse-width_modulation) signals to the driver of the propulsion motor and directly to the direction motor. For the direction, the pwm value gives the angle that the motor needs to have. For the propulsion, the pwm value gives the speed that we want the motor to have. Of coures, it's not a speed in meters per second, and we need the optical forked sensor to measure the actual speed we gave to the motor, then we use a regulator to match the reveived order.  
For both motors, the pwm value 1500 is the middle value. A pwm 1500 to the direction servo corresponds to wheels going straight forward, and it means stopping when sent to the propulsion motor.  
Reversing is a bit complex. We need to start by stopping the car's propulsion, then reversing very hard, then going back to a stop, and then we can go in reverse. Reversing is done with pwm signals below 1500.  
The car's maximum speed is capped in the low level software by the variables `motor_min_pwm` and `motor_max_pwm`, that represent the limit of the pwm values we can send to the motors. To make the car go faster, we can change the value of `motor_max_pwm`.
The variables `dir_min_pwm` are `dir_max_pwm` are the equivalent for the direction servo. Beware, though, because these values are specific to every motor, and need to be changed for every different car.

### Asservissement
You have to read [wikipedia](https://fr.wikipedia.org/wiki/R%C3%A9gulateur_PID), right now it's too much mathematics for me. Speed and direction orders are received via I²C, and the car's speed is measured using interrupts triggered by the optical forked sensor and a little bit of maths (see the code), then we harmonize it by computing the mean of the last three measures.  

### Communication I²C
To send information between the Arduino and the Raspberry Pi, we use the [I²C protocol](https://fr.wikipedia.org/wiki/I2C). The SDA and SCL lines are shared by the Arduino, the Raspberry Pi, the mezzanine screen, the accelerometer, the ToF and the two extra ports on the interface.  
The pins we use are:  
* A4/D18 For the Arduino's SDA
* A5/D19 For the Arduino's SCL  
* GPIO 2 For the Raspberry Pi's SDA
* GPIO 3 For the Raspberry Pi's SCL

The Arduino only communicates with the Raspberry Pi through I²C at the time of writing, though it is possible to imagine, for example, that the accelerometer could be managed by the Arduino via its I²C interface.  
The Raspberry Pi can either send data, or request data. Both of these events are managed by callbacks the the `Wire` library allows us to set. In the code, this corresponds to the functions named `receiveEvent` (The Arduino receives data) and `requestEvent` (The Raspberry Pi asks for data).  
* In `receiveEvent`, the structure we receive is sent using the following line in the Raspberry Pi's python code:
  ```
  data = struct.pack(
    "<ff",
    float(self.serveur.target_speed),
    float(self.serveur.direction),
  )
  ```
  The Arduino receives 9 bytes:
  + A command byte (ignored)
  + 4 bytes for speed
  + 4 bytes for direction
* In `requestEvent`, the structure we send is `{voltage_LiPo, voltage_NiMh, vitesse}`.

The absence of I²C communication during 150 milliseconds triggers a default idle behaviour in the `loop` function that straightens the wheels and stops the propulsion. Until the car receives a new command, the direction and speed are not updated anymore (the car does not move), and the battery voltages are not computed either, because the function that does that is called in the main loop, using the same mechanism that calls the functions to update the car's speed and direction.  

Not every chip uses the same voltage level as the others. Well, they could all use 3v3, but the ToF is powered with 5V at the time of writing. This introduces the need to have a level shifter, that transforms 3v3 signals into 5V signals. This is due to the fact that the HIGH logic level in I²C is any voltage between [0,7 * Vdd and Vdd](https://fr.wikipedia.org/wiki/I2C#Niveaux_%C3%A9lectriques), and Vdd isn't the same for the ToF and the rest of the I²C circuit. Without a level shifter, maybe the ToF might miss some oscillations of the signal and hang up the communication bus. The level shifter we use is a [PCA9517-112](https://www.nxp.com/docs/en/data-sheet/PCA9517.pdf).

### Organisation du code
_Every path is given using `CoVAPSy/src/low_level/src/` as the working directory_  
The constants of the code (pin numbers, motor constants, component values...) are stored in the file `config.ino`. The rest of the code is in the file `Asserv.ino`.  
The directory `CoVAPSy/src/low_level/src/TestCode/` contains a bunch of codes that can be flashed on the Arduino and that implement a single simple task. They are used to replace the main code and easily test a single behaviour when needed.  
To choose which car to compile for, you can define with a `#define` directive either `VOITURE1` for the oldest car or `VOITURE2` for the Awake car, and the code will automatically choose which constants to use for the pins, the direction motor constants and such.
The constant `SOUND_ON` allows to define wether the Arduino does a little bip when it turns on.  

### Electronique
![Arduino Nano pinout](media/arduino_pinout.png)  
![Raspberry Pi pinout](media/rpi_pinout.png)  
The files that describe the [PCB](https://fr.wikipedia.org/wiki/Circuit_imprim%C3%A9) of car number 2 are stored on [this cadlab repository](https://cadlab.io/project/30307/dev/files) (make sure you're on the dev branch). It was made by Adam for the Awake challenge, after CoVAPSY in 2026.  
The Awake electronics carry two switches. The first is at the back of the car, on the mezzanine. It cuts the 5V power to the Hat card. The second is on the underside of the chassis on the right of the car (on the right while looking at the car from the back), besides the chopper (the propulsion motor's driver) and cuts its power, thus disabling propulsion. **The LiDAR has no off switch and continually works while it's powered. You have to unplug the LiPo whenever you don't use the car to stop it draining the battery**. Else, the battery life is very short and it can be problematic on the day of the competition. If the battery reaches 0V, it gets even worse, because resurecting it is complicated.  
The ToF is a [VL53L1X-SATEL](https://www.st.com/resource/en/data_brief/vl53l1x-satel.pdf).  
The accelerometer is a [BNO055](https://www.mouser.fr/datasheet/3/1046/1/bst_bno055_ds000.pdf).  
The screen is the standard Arduino OLED screen. I do not have the component reference, but pretty much every Arduino screen tutorial target this screen. You just have to pay attention to the order of the pins to be able to plug it in. You have to have a screen with `Vcc, GND, SCL, SDA`.
When soldering electronic components, you should try, as much as possible, to make them replaceable by not soldering directly the component on the PCB. It's better to solder connection ports first, then using them to connect the components. For example, the accelerometer is not directly placed on the mezzanine, but there is a slot to place its pins. This allows for easier debugging and better maintenability.  

### Hardware
The STL files of the 3D models are stored in `CoVAPSy/docs/Hardware/3D_model`. This directory only contains the models that were created by Autotech membres. Other 3D models, such as the mezzanine or the bumpers, can be found directly in the [official CoVAPSy repository](https://github.com/ajuton-ens/CourseVoituresAutonomesSaclay/tree/main/Hardware/pieces_mecaniques_stp_dxf).  

### Mise en route de la voiture
* For the Awake electronics:  
  + Plug in both batteries (LiPo, NiMh)
  + Switch on both switches, the one on the side of the motor and the one on the back of the mezzanine
  + ssh on the car
  + Go to the high level source directory (`cdco`)
  + Launch the server (`uvrun`)
  + Go to the website or use the screen to select the AI or the remote control program (The url is http://ip:8001/, with the ip displayed on the screen at the back of the car. This ip is 192.168.1.20 for the first car and 192.168.1.21 for the second on INTECH_Premier)
  + To control the car remotely, you first need to connect the controller to the Raspberry Pi via bluetooth. To enter connection mode on the controller, you need to hold down the Home button (in the middle of the controller) and the connection button (small button on the upper part of the controller, on the left of the central pad) until the LEDs of the central pad blink in purple. The MAC address of the PS4 controller is `C4:5D:FD:05:06:07`. We can then run `bluetoothctl` on the Raspberry Pi, then `connect C4:5D:FD:05:06:07`.  
  Every time I do it, I have to run bluetoothctl a first time, then try to connect, then it does nothing, then I do `exit`, then try again and then it works.
* For the old electronics:
  + The steps are the same as for the Awake electronics, plus you need to close the switch at the back of the black box that's on the back of the car, below the screen (By "on the back of the box", I mean between the box and the mount point of the camera). The server is supposed to start by itself, without the need for a ssh. It may take a minute or two to start. Note that you will still need to ssh if you want to connect a controller.

### Troubleshooting
* If the direction does not work, maybe the Arduino code is compiled for the wrong car. The pin for the direction is not the same on the two cars' electronics. A message is sent on the serial output when the Arduino starts to indicate which car the code is compiled for.  
* If the propulsion does not work, maybe the cable has unplugged from the interface. It's not very well attached.
* If the I²C communication doesn't work, maybe the level shifter is broken. On the Awake electronics, it's positioned below the Hat PCB. I recommand programming the Arduino to send a periodic high / low signal on its I²C ports, then use the oscilloscope to follow the signal until you can see where it disappears.
* If the Arduino and Raspberry Pi refuse to turn on because the hat does not receive 5V, or if there is no current where there should be some, it can be useful to take a voltmeter and, starting from the battery, follow the path of the voltage we need, until we find where it disappears. The cause can be a solder point that broke and does not maintain the connection correctly anymore.
