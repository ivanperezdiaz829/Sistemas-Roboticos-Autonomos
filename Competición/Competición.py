from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor, ForceSensor
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop, Icon
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch

hub = PrimeHub()
colorSensor = ColorSensor(Port.D)
ultrasonicSensor = UltrasonicSensor(Port.F)
motorLeft = Motor(Port.A)
motorRight = Motor(Port.B)

initialReflection = colorSensor.reflection()

hub.speaker.beep(880, 300)
hub.light.on(Color.CYAN)

motorLeft.run(-100)
motorRight.run(100)

while True:
    measurement = colorSensor.reflection()
    hub.display.number(min(measurement, 99))
    if initialReflection * 3 < measurement:
        motorLeft.stop()
        motorRight.stop()
        break

