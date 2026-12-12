import os
import threading
import time
import random

# globals
runFlag = False
RandomThread = None
refreshIntervalMs = 300
CAMERA_MIN = 10
CAMERA_MAX = 150
cameraPos = 140
earColorR = 0
earColorG = 10
earColorB = 10
randMaxInc = 1
randFactorR = 1
randFactorG = 1
randFactorB = 1

def sendToIOWarrior(earColorR, earColorG, earColorB, cameraPos = None):
    cmd = 'sudo ./iowarrior/iow ' + str(int(round(earColorR))) + ' ' + str(int(round(earColorG))) + ' ' + str(int(round(earColorB)))
    if cameraPos:
        cmd = cmd + ' ' + str(cameraPos)
    print "starting cmd: " + cmd
    os.system(cmd)

def changeCameraPos(diff):
    # a step past the end goes to the end (it used to be ignored, so "look up" did nothing near the top)
    global earColorR, earColorG, earColorB, cameraPos
    newPos = max(CAMERA_MIN, min(CAMERA_MAX, cameraPos + diff))
    if newPos != cameraPos:
        cameraPos = newPos
        sendToIOWarrior(earColorR, earColorG, earColorB, cameraPos)

def setEarColor(r, g, b):
    global earColorR, earColorG, earColorB
    stopRandomEarColor()
    earColorR = r
    earColorG = g
    earColorB = b
    sendToIOWarrior(r, g, b)

def setEarColor255(r, g, b):
    # 0..255 per colour (the LEDs take 0..15)
    setEarColor(r * 15 / 255.0, g * 15 / 255.0, b * 15 / 255.0)

def setEarColorSeries(seriesRGB, repeatNum=1, waitTimeMs=500):
    global earColorR, earColorG, earColorB
    for x in range(repeatNum):
        for rgb in seriesRGB:
            setEarColor255(rgb[0], rgb[1], rgb[2])
            time.sleep(waitTimeMs / 1000.0)

def startRandomEarColor():
    global runFlag, RandomThread

    if not runFlag:
        runFlag = True
        RandomThread = threading.Thread(target=randomThreadMethod)
        RandomThread.daemon = True
        RandomThread.start()

def stopRandomEarColor():
    global runFlag
    runFlag = False

def randomThreadMethod():
    global runFlag, refreshIntervalMs, earColorR, earColorG, earColorB, randFactorR, randFactorG, randFactorB
    while runFlag:
        earColorR, randFactorR = getNewRandomColor(earColorR, randFactorR)
        earColorG, randFactorG  = getNewRandomColor(earColorG, randFactorG)
        earColorB, randFactorB  = getNewRandomColor(earColorB, randFactorB)
        sendToIOWarrior(earColorR, earColorG, earColorB)
        time.sleep(refreshIntervalMs / 1000.0)

def getNewRandomColor(oldColor, factor):
    newColor = oldColor + random.uniform(0, 1) * factor
    if newColor > 15:
        newColor = 15
        factor *= -1
    elif newColor < 0:
        newColor = 0
        factor *= -1
    return newColor, factor

def stop():
    global runFlag
    print "stopping ioWarriorModule..."
    stopRandomEarColor()

#init
print "initializing ioWarriorModule..."
sendToIOWarrior(earColorR, earColorG, earColorB, cameraPos)