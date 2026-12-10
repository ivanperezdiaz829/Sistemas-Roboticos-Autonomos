
from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Color
from pybricks.tools import wait
import math

hub = PrimeHub()

motorLeft = Motor(Port.A)
motorRight = Motor(Port.B)
motor_patada = Motor(Port.C)
sensor_color = ColorSensor(Port.D)
sensor_ultrasonido = UltrasonicSensor(Port.E)

motor_velocity = 200
velocidad_giro = 100

# Diámetro de las ruedas
wheel_diameter = 5.6

# Distancia entre ruedas
wheel_distance = 11.3

# Vueltas necesarias para giro de 180º
turn_turns = (0.5 * wheel_distance) / wheel_diameter

# Distancia entre los postes
distancia_postes = 25

# Umbral para detectar blanco
umbral_blanco = 80

# Distancia para detectar los postes
distancia_porteria = 200

fase = 0
distancia_primer_poste = 0


def avanzar():
    motorLeft.run(motor_velocity)
    motorRight.run(-motor_velocity)

def parar():
    motorLeft.stop()
    motorRight.stop()

def girar_izquierda():
    motorLeft.run(-velocidad_giro)
    motorRight.run(-velocidad_giro)

def girar_derecha():
    motorLeft.run(velocidad_giro)
    motorRight.run(velocidad_giro)

def girar_a_angulo(angulo):
    while abs(hub.imu.heading() - angulo) > 0.5:
        if hub.imu.heading() < angulo:
            girar_izquierda()
        elif hub.imu.heading() > angulo:
            girar_derecha()
        else:
            break
    parar()

def avanzar_distancia(distancia):
    vueltas = distancia / (math.pi * wheel_diameter)
    grados = vueltas * 360
    motorLeft.run_angle(motor_velocity, grados, wait=False)
    motorRight.run_angle(motor_velocity, -grados, wait=True)

def media_vuelta():
    motorLeft.run_angle(motor_velocity, -360 * turn_turns, wait=False)
    motorRight.run_angle(motor_velocity, -360 * turn_turns, wait=True)

def cambiar_fase(color):
    global fase
    hub.speaker.beep()
    hub.light.on(color)
    fase += 1
    hub.display.number(fase)
    wait(300)

def tocar_victoria():
    hub.speaker.beep(523, 180)
    wait(60)
    hub.speaker.beep(523, 180)
    wait(60)
    hub.speaker.beep(784, 1600)
    wait(60)
    hub.speaker.beep(277, 250)
    hub.speaker.beep(233, 400)


while True:
    global fase
    global distancia_primer_poste

    cambiar_fase(Color.GREEN)

    while fase <= 5:

        # FASE 0: PREPARACIÓN
        if fase == 0:
            # Coloca el motor de patada en posición inicial
            motor_patada.run_target(100, -33, wait=True)
            cambiar_fase(Color.GREEN)

        # FASE 1: BUSCAR LA LÍNEA BLANCA
        if fase == 1:
            # Avanza hasta detectar blanco
            avanzar()

            while sensor_color.reflection() < umbral_blanco:
                wait(10)

            parar()
            cambiar_fase(Color.BLUE)

        # FASE 2: SEGUIR LA LÍNEA Y BUSCAR POSTE
        elif fase == 2:
            while True:
                reflexion = sensor_color.reflection()

                # Si detecta blanco, sigue avanzando
                if reflexion >= umbral_blanco:
                    avanzar()

                # Si deja de detectar blanco,
                # corrige girando hacia la derecha
                else:
                    motorRight.run(motor_velocity)

                # Comprueba la distancia al poste
                distancia = sensor_ultrasonido.distance()
                if distancia <= distancia_porteria:
                    parar()
                    break

                wait(10)

            cambiar_fase(Color.YELLOW)

        # FASE 3: LOCALIZAR LOS DOS POSTES
        elif fase == 3:
            # Guarda orientación y distancia al 1º poste
            angulo_primer_poste = hub.imu.heading()
            distancia_primer_poste = sensor_ultrasonido.distance()

            encontrado = False
            while not encontrado:
                # Gira hacia la izquierda hasta 90 grados
                angulo_limite = angulo_primer_poste + 90
                vio_vacio = False
                girar_izquierda()

                while hub.imu.heading() < angulo_limite:
                    distancia = sensor_ultrasonido.distance()

                    # Detecta el vacío entre los postes
                    if distancia >= 2000:
                        vio_vacio = True

                    # Después del vacío, detecta el segundo poste
                    elif vio_vacio and distancia <= distancia_porteria:
                        angulo_segundo_poste = hub.imu.heading()
                        encontrado = True
                        break

                    wait(10)

                parar()

                # Si no encuentra el segundo poste:
                # vuelve a la orientación original
                girar_a_angulo(angulo_primer_poste)

                # Avanza un poco para cambiar el punto de búsqueda
                avanzar_distancia(5)

                # Actualiza la referencia
                angulo_primer_poste = hub.imu.heading()

                distancia_primer_poste = sensor_ultrasonido.distance()

            # Calcula el ángulo del centro de la portería
            angulo_centro = (angulo_primer_poste + angulo_segundo_poste) / 2

            # Gira hasta mirar al centro
            girar_a_angulo(angulo_centro)

            cambiar_fase(Color.ORANGE)

        # FASE 4: GIRAR Y GOLPEAR LA PELOTA
        elif fase == 4:
            media_vuelta()

            # Golpea la pelota
            motor_patada.run_angle(600, 100)
            motor_patada.run_target(100, -33, wait=True)

            # Espera el gol
            wait(2000)
            cambiar_fase(Color.PURPLE)

        # FASE 5: ENTRAR EN LA PORTERÍA
        elif fase == 5:
            media_vuelta()

            # Distancia desde el robot hasta el centro de la portería
            distancia_lateral = distancia_postes / 2

            hipotenusa = math.sqrt(distancia_primer_poste ** 2 + distancia_lateral ** 2)

            # Avanza la distancia calculada
            avanzar_distancia(hipotenusa)

            tocar_victoria()
            cambiar_fase(Color.RED)


    # Programa terminado
