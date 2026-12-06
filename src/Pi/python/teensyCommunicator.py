import serial
import threading
from time import sleep

import serialPorts

# globals
send_lock = threading.Lock()
ser = None
driveDuration = 50

#init
print "initializing teensyCommunicator..."
try:
    teensyPort = serialPorts.findTeensy()
    ser = serial.Serial(teensyPort, 9600, timeout=1)
    serialPorts.claim("teensy", teensyPort)
    print('***Serial for Teensy opened (' + teensyPort + ')***')
except:
    print('***Serial for Teensy could not be opened***')

def close():
    global ser
    ser.close()

def move(left, right, duration):
    stopMovement()
    sendSerial("D " + str(left) + " " + str(right) + " " + str(duration))

def moveRightStep():
    global driveDuration
    stopMovement()
    sendSerial("D 128 -128 " + str(driveDuration))

def moveRightLoop():
    stopMovement()
    sendSerial("D 128 -128 0")

def moveLeftStep():
    global driveDuration
    stopMovement()
    sendSerial("D -128 128 " + str(driveDuration))

def moveLeftLoop():
    stopMovement()
    sendSerial("D -128 128 0")

def moveForwardStep():
    global driveDuration
    stopMovement()
    sendSerial("D 255 255 " + str(driveDuration))

def moveForwardLoop():
    stopMovement()
    sendSerial("D 255 255 0")

def moveBackStep():
    global driveDuration
    stopMovement()
    sendSerial("D -255 -255 " + str(driveDuration))

def moveBackLoop():
    stopMovement()
    sendSerial("D -255 -255 0")

def moveBackLeftLoop():
    stopMovement()
    sendSerial("D -128 0 0")

def moveBackRightLoop():
    stopMovement()
    sendSerial("D 0 -128 0")

def moveForwardRightLoop():
    stopMovement()
    sendSerial("D 128 0 0")

def moveForwardLeftLoop():
    stopMovement()
    sendSerial("D 0 128 0")

def stopMovement():
    import statusModule
    statusModule.setNonIdle()
    sendSerial("D")

def shakeHeadForNo():
    sendSerial("D 50 -50 10")
    sleep(0.5)
    sendSerial("D -50 50 10")

def getRawStatus():
    return sendSerial("R", True)

# quiet: no console output (used for the drive commands of the PathFollower module, up to 25 per second)
def sendSerial(commandString, readResponse=False, quiet=False):
    global send_lock, ser
    response = None
    send_lock.acquire()
    if not quiet:
        print("sending serial command: " + str(commandString))
    try:
        ser.write(str(commandString) + "\r")
        if readResponse:
            response = str(ser.readline())
    except:
        if not quiet:
            print('***Serial write error ***')

    send_lock.release()

    return response

def stop():
    global ser
    print "stopping teensyCommunicator..."
    ser.close()
