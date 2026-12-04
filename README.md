# practable-niryo-webserver
A python webserver that acts as a bridge between Practable.io services and a Niryo Ned 2 Robotic Manipulator

<br>

# Setup Guide
This program is intented to be loaded onto a Raspberry Pi 4 alongside the typical Practable.io raspberry Pi image. See https://github.com/practable for more information.

## Dependencies
This software requires a python virtual environment with the following libraries
- numpy
- pyniryo
- websockets

As well as several builtin libraries
<br><br>
Network configuration via the linux terminal is required. This guide uses 'ifconfig' to do this, though other commands may be used if preferred.

Additionally, the Niryo Ned 2 Robotic Manipulator must be updated to at least V5.8.1. The most recent confirmed working version is V6.1.0.

## Hardware
Required hardware is as follows:
- A raspberry Pi 4 and power cable
- A USB to ethernet cable adapter
- 2 Ethernet cables
- An open ethernet connection
- A USB webcam
- A Niryo Ned 2 Robotic Manipulator

A way to run commands on the Pi is also needed as the program currently must be ran manually after startup.
So far this has only been done via connecting a USB keyboard and monitor, though SSH and other methods should work fine.

## Device Setup and Startup
Please follow these steps ***in the order listed***. Two ethernet connections are required and must be configured differently. Connecting them in a different order to below may cause them to be misconfigured. Following this order also makes finding and solving problems much easier.

1. Plug in and power on the Niryo Ned 2 Arm. Ensure it works and is sufficiently updated. To check the firmware version use Niryo Studio.
2. Plug in and power on the Raspberry Pi. Interface with it (connect keyboard and monitor or use another method) and login.
3. Plug in the USB webcam. Go to the arm experiment booking page (available from the Practable team or me on request) and book the arm. Use the debug interface when prompted and ensure the webcam stream is functional. You may need to refresh the page and/or wait a few minutes for it to start streaming.
4. Connect the ***built in*** ethernet port to your open ethernet connection. Verify it works with ```ping google.com``` or similar.
5. Install all dependencies listed above and use git to pull this repo, performing any necessary git setup.
6. Plug the USB - Ethernet adapter into an open USB slot and use ***this*** ethernet port to connect to the Ned 2 Arm.
7. Verify the ports are setup correctly with ```ip a```. You should see eth0 as UP with a valid IP adress. eth1 should currently be DOWN with no connection.
8. Use ```sudo ifconfig eth1 169.254.200.1 netmask 255.255.0.0``` to configure the ***Ned 2 facing*** ethernet port for link-local. This lets it talk to the arm.
9. Test the Pi-Arm connection by opening a python terminal using the virtual environment and running the following commands:
```
import pyniryo
r = pyniryo.NiryoRobot("169.254.200.200")
```
No errors should apear if the connection is successful.

Run the following to disconnect.<br>
```robot.close_connection()```

Then close the python terminal.

10. Use the python virtual environment to run 'pyWebServer.py'. The arm should calibrate iself then be ready to use.
11. The client machine can now send commands to the arm as specified in 'json standards.txt' via the testing interface, or can use the custom interface by copy-pasting the contents of 'interface-manipulation-javascript.js' into the web browser console.

<br><br>
Your setup should look like the following diagram:

<img src="resources/pi-diagram.png" width=500>

## What to do if using Wifi instead of ethernet
### For the Pi <-> internet connection:
In step 4, verify your wifi connection works.<br>
In step 6, use the built in ethernet port for the Pi <-> arm connection.<br>
In step 8, use 'eth0' instead of 'eth1'.<br>

### For the Pi <-> arm connection:
Skip steps 6, 7, and 8. Instead, connect to the arm's wifi network.<br>
Ensure the connection is successful with ```ping 10.10.10.10```<br>
Open pyWebServer.py and change the value of ROBOT_IP to "10.10.10.10". A commented out line of code is already there to make this easier.<br>
Use this same IP in step 9.


## Common Problems
### 4 - No internet connection on the Pi
There is a problem with your ethernet. The cause of this varies case by case and will have to be figured out yourself.

### 9 - Running ```r = pyniryo.NiryoRobot("169.254.200.200")``` causes a connection time out
Something is wrong with your Pi <-> arm connection.<br>

Make sure the ethernet cable is plugged in at both ends and functional. Test it on a second machine. If you can, swap it out with a known working cable.<br>

Use ```ip a``` to display connection information. 

### 9 - Running ```r = pyniryo.NiryoRobot("169.254.200.200")``` gives no output at all
The cause of this is unknown, but is usually solved by disconnecting the ethernet cable from the arm then turning it off and on again.


### 10 - pyWebServer does nothing after calibration
Cause unkown. This seems to happen only the first time pyWebServer is ran.<br>
Restart pyWebServer

### 11 - Commands initially work, but stop
Cause unknown. Try the following in this order:<br>
1. Restart pyWebServer.py.
2. Turn the arm off and on.
3. Turn the Pi and arm off and on.

<br>

# Known Issues
If the arm thread dies during a command the watcher thread is not notified. There is an command abort check, but it is not sufficient. This should never happen during normal running, but it should still be fixed as it would require a complete restart of the program.

The collision avoidance system does not explicitly reject poses/joint positions that would cause the arm to collide with itself. The geometry of the arm makes this rare, and the arm itself will reject move commands that cause these collisions, but detecting them would be necessary to provide propper feedback to users

Certain, rare conditions can cause the arm to silently fail an instruction: reporting success but not actually executing the command. So far, the only known instance of this is attempting to move the arm to a position that would have it collide with itself.

Currently there is no clean shutdown procedure/function. This means that the last few log entries may be lost. This is a priority fix.

# Incomplete Features
## Practable Messages only have one send attempt
This issue was overlooked until late in developement. This is a priority fix.

## Full log file formating
Generated log files currently have a sparse header and entirely lack a footer. The plans for this are contained in 'resources/logFileFormat.txt'

# Future Features
## Hosted User Interface
Currently there is not hosted user interface, the only substitute being either the debug interface or copy-pasting the included javascript into the browser console.

## Config File Integration
Currently there is no config file used for this software. It has been unclear in developement what one would be used to set, so one has not been setup.

## Export/Import Robotic Manipulator objects to/from file
Currently Colliders can be exported/imported to/from json in a file. The same would be helpful with entire Robotic Manipulator objects. Possibly the config file could point to a file contianing this?

## __str__ and/or __repr__ Methods for Robotic Manipulator Objects
Currently these methods are not implemented for the Robotic Manipulator class.