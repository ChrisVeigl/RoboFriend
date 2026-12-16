# Robofriend

Robofriend - a semi-autonomous, remotely controllable robot companion.

Robofriend - initially created by Tom Heike 2002 - was exhibited at several Roboexotica events, serving drinks at the Vienniese Cocktail Robot Festival.
In 2014, two Robofriends were donated by Tom to us, and were further developed by Dr. Wummi and Karima Khlousy-Neirukh and other students at UAS Technikum Wien, in order to make Robofriend a playful companion robot which can be evaluated together with kids with special needs in selected schools in Vienna.
For this purpose, several game applications were developed which involve robot movements and expressions.


## Features
* live video transmission (low latency, < 300ms) 
* remote control via webbrowser or game apps
* proximity sensors for collision avoidance & activity detection
* facial expressions, sound/voice playback, illuminated ears
* RFID reader - utilized for game interaction
* unique design (with CRT-head) by Tom Heike
* **new:** local voice assistant with personality, memory and skills (English / German)
* **new:** indoor navigation to named places on a floor-plan map, also by voice ("go to the kitchen")
 
## System Architecture / Components

The Robofriend uses a Teensy++ 2.0 microcontroller to handle motor control, led lights, servos, proximity sensors and battery status... 
The Teensy is connected to the RaspberryPi via USB (/dev/ttyACM*). The RaspberryPi communicates with the Teensy via a simple protocol (ASCII-commands).
The RaspberryPi handles most of the robot's functions such as: RFID reader, CRT monitor, video camera, LED ears, speech output, ... 

The newer parts are separate modules that connect to this base system:

| Module | Runs on | Folder | What it does |
|---|---|---|---|
| Voice assistant ("the hub") | PC with an NVIDIA GPU | [src/VoiceAssistant/AIHub](src/VoiceAssistant/AIHub/Readme.md) | Speech recognition, local language model, speech output, memory, skills, and the window with the Robot tab |
| Push-to-talk devices | ESP32-S3-BOX, ESP-VoCat | [src/VoiceAssistant/S3BoxPTT](src/VoiceAssistant/S3BoxPTT/Readme.md) | Wireless microphone and speaker for the voice assistant, with eyes that show the mood |
| PathFollower | ESP32 (Lolin32) with wheel encoders, gyro and a ToF distance sensor | [src/VoiceAssistant/PathFollower](src/VoiceAssistant/PathFollower/README.md) | Navigates the robot through the rooms |
| Floor plan and map tools | PC | [src/VoiceAssistant/PathFollower/floorplan](src/VoiceAssistant/PathFollower/floorplan/README.md) | Turns the architect's plan into the robot's map; editor for locations and paths |

The PathFollower is plugged into the RaspberryPi via USB. It sends its wheel speeds to the Pi, which passes them on to the Teensy, and it talks to the voice assistant over WiFi.

## Voice Assistant and Indoor Navigation (new)

A short outline of the new functions. The linked README files have the details.

**Voice assistant** ([AIHub/Readme.md](src/VoiceAssistant/AIHub/Readme.md))
* fully local and bilingual (English / German): faster-whisper for speech recognition, a local language model via Ollama, Piper for speech output. Nothing leaves the computer.
* a robot personality with moods (grumpy, neutral, happy) that change with the way the robot is treated
* memory for persons, places, objects and notes, with photos; webcam image analysis on request
* skills: REST calls, for example to the lab's smart home (openHAB) or the included smart home simulator
* wireless push-to-talk devices ([S3BoxPTT/Readme.md](src/VoiceAssistant/S3BoxPTT/Readme.md)); WiFi, hub address and token for all ESP32 devices are set in one file ([common/README.md](src/VoiceAssistant/common/README.md))

**Indoor navigation** ([PathFollower/README.md](src/VoiceAssistant/PathFollower/README.md))
* the robot drives to named locations over the paths of a floor-plan map, starting from wherever it stands near a path; a route taught by driving it once still works without a map
* it waits when something blocks the way and stops before stairs and edges; it can be steered by hand and finds back to its path
* **connected through the RaspberryPi:** the drive commands go over USB serial to the Pi, which routes them to the Teensy, prints the module's log, finds the right serial port by itself and stops the motors if the module falls silent ([Pi/README.md](src/Pi/README.md), section "PathFollower module (ESP32) on USB")
* **hub link:** the robot reports its position, state, route and free memory to the voice assistant and takes commands, settings and the map from there (section "Hub link")

**Floor plan, map and navigation editor** ([floorplan/README.md](src/VoiceAssistant/PathFollower/floorplan/README.md))
* `generate_map.py` turns the architect's drawing into a metric map with the drivable area and the rooms
* `nav_editor.py` is the editor for the homebase, the named locations and the paths between them; it exports the map for the robot
* **correcting the plan with the robot's sensor:** `scan_overlay.py` lays what the distance sensor has seen over the drawing and lists where plan and reality disagree (section "Correcting the plan with the robot's sensor")

**Robot tab of the voice assistant** ([AIHub/Readme.md](src/VoiceAssistant/AIHub/Readme.md), section 4.5 "The PathFollower robot")
* live map: the robot on the floor plan with its route and the way it came
* send it to a location with a click, drive it with the keys, emergency stop
* upload the map, change the robot's settings, calibration and service functions
* **driving by voice:** "go to the kitchen", "come back home", "stop", "where are you?"; the robot says by itself when it has arrived or when something blocks the way
* **sensor recording:** records the distance sensor during a drive and shows the points on the map, as a basis for correcting the plan and for a position correction while driving
* a simulated robot (`robot_sim.py`) for trying all of this without hardware

Status: the new firmware builds and the modules pass their tests on a PC, partly against the simulated robot. The PathFollower firmware and the changed RaspberryPi scripts have not been run on the real robot yet.

## User Interface and Control Options

The RaspberryPi starts a webserver which provides a webpage with live video feed and control interface.
It can be reached via http://<ip-adress-of-raspberry>:8765

The webpage uses an API to control the robots functions - this API is described in the theses of Karima Khlousy Neirukh (folder /documentation).
Furthermore, dedicated games have been developed by Karima which utilize the RFID-reader so that kids can use physical objects to interact with the robo and play litte games (identify animal sounds, emotions etc.) 
These game applications are also written in python and are usually launched on a seperated tablet computer. The tablet connect to the python main script via a UDP connection (port 9000) and uses the same commands as the web GUI. It is planned to use a REST API for both (webpage and tablet GUI).

## Requirements

Following packages should be installed:
* mjpg-streamer: apt-get install -y gstreamer1.0-x gstreamer1.0-omx gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-alsa gstreamer1.0-libav
* espeak: apt-get install espeak
* python 2.7: apt-get install -y python python-pygame python-tk python-serial python-picamera python-pip
* python packages: pyttsx

## StartUp

Startup scripts are provided in folder /src/Pi/scripts

## Future Plans

Speech interaction and indoor navigation, two of the earlier plans, now exist as the modules described above. Next steps:
* test and tune the indoor navigation on the real robot
* correct the robot's position while it drives, using walls and doors seen by the distance sensor (the sensor recordings are the basis for this)
* indoor localisation using IR / BLE-beacons (in order to find charging station)
* microphone array on the robot (beamforming, DOA, hotword detection)
* image analysis of live camera feed (face detection, facial landmark classification)
