"""Parámetros generales de la estación terrena.

Todo lo que normalmente hay que ajustar en campo está aquí.
"""

# ---------------------------------------------------------------- Serial / LoRa
BAUD_RATES = [9600, 19200, 38400, 57600, 115200]
DEFAULT_BAUD = 115200

LORA_ROVER_ADDR = 1            # destino de AT+SEND (dirección del LoRa del rover)
LORA_GROUND_ADDR = 2           # dirección de este LoRa (el rover transmite a la 2)
LORA_PARAMETER = "8,7,1,12"    # AT+PARAMETER usado por el rover (main.c)
LORA_MAX_PAYLOAD = 240         # límite del RYLR998

TELEMETRY_PERIOD_S = 3.0       # BridgeTask: osDelay(3000)
LINK_TIMEOUT_S = 8.0           # sin paquetes durante esto -> "Sin señal"
MODULE_REPLY_TIMEOUT_S = 3.0   # espera del +OK / +ERR del módulo después de un AT+SEND
# El RYLR998 es half-duplex: mientras el rover transmite su telemetría (~0.5 s) no escucha.
# Por eso los comandos se envían justo después de recibir un paquete del rover.
# El RYLR998 es half-duplex: si la estación transmite mientras el rover transmite su
# telemetría, el rover no escucha el comando. El +RCV llega al TERMINAR el paquete del
# rover (179 B a SF8/BW125 ≈ 0,55 s en el aire), así que se evita sólo esa franja.
ROVER_AIRTIME_S = 0.6          # duración aproximada del paquete de telemetría
TX_GUARD_S = 0.35              # margen para que nuestro paquete (≤ 0,2 s) termine antes
TX_MAX_WAIT_S = 1.5            # nunca retener un comando más que esto esperando la franja

# ---------------------------------------------------------------- Firmware ATISQUE (freertos.c)
# Vigencia de la referencia de orientación después de CAL END. En Moreno12/freertos.c la
# comprobación de seguridad usa 600000 ms (10 min) pero la orden a los motores (línea ~1854)
# sigue en 60000 ms: el rover se detiene a los 60 s. Si se corrigen ambas, poner 600.
REF_VALID_S = 60.0
CAL_MIN_S, CAL_MAX_S = 5.0, 120.0
CAL_MIN_DIST_M, CAL_MAX_DIST_M = 0.5, 50.0
CAL_REC_DIST_M = (15.0, 20.0)  # recorrido recomendado para un rumbo preciso
CAL_MAX_TURN_DEG = 45.0
CAL_STILL_S = 8.0              # quieto antes de START y de END (6 muestras GPS de ~1 s)
STILL_RADIUS_M = 3.0           # se considera "quieto" si no se aleja más que esto
TARGET_ARRIVAL_M = 1.0         # radio de llegada (freertos.c, seguridad 5: <= 1.0 m)
TARGET_MAX_M = 2000.0          # distancia máxima de la diana (2 km)
FW_TARGET_MAX_M = 500.0        # límite del firmware (freertos.c, seguridad 6: > 500.0 m)
TARGET_DEFAULT_M = 30.0

# ---------------------------------------------------------------- GY-91 (MPU9250 + BMP280)
# El magnetómetro AK8963 dentro del MPU9250 tiene ejes distintos al acelerómetro:
#   mag_x = acc_y, mag_y = acc_x, mag_z = -acc_z
# Si el firmware del rover YA alinea el magnetómetro con el acelerómetro, poner False.
MAG_ALIGN_MPU9250 = True

# Calibración (hard-iron / soft-iron simple). Valores en µT, en ejes crudos del magnetómetro.
MAG_OFFSET = (0.0, 0.0, 0.0)
MAG_SCALE = (1.0, 1.0, 1.0)

# Sesgo del giroscopio en °/s (medirlo con el rover quieto unos segundos).
GYRO_BIAS = (0.0, 0.0, 0.0)

# Filtro de orientación Madgwick.
MADGWICK_BETA = 0.1          # en operación normal
MADGWICK_BETA_INIT = 2.5     # los primeros segundos, para converger rápido
MADGWICK_INIT_SECONDS = 2.0

# Presión de referencia a nivel del mar (hPa) para la altitud barométrica.
SEA_LEVEL_HPA = 1013.25

# ---------------------------------------------------------------- GPS / trayectoria
TRACK_MIN_STEP_M = 0.5       # no se agrega un punto al recorrido si se movió menos que esto
SPEED_WINDOW_S = 7.0         # ventana para estimar la velocidad (cubre 2 paquetes de 3 s)

# ---------------------------------------------------------------- Interfaz
GUI_FPS = 30
PLOT_SECONDS = 20
PLOT_SECONDS_SLOW = 180     # ventana de las gráficas cuando la telemetría llega cada 3 s
RECORD_DIR = "grabaciones"

# ---------------------------------------------------------------- Simulador
# El simulador imita el firmware ATISQUE: telemetría cada 3 s, CAL START/END, TARGET y navegación.
SIM_TELEMETRY_PERIOD_S = 3.0          # igual que el rover real; bajarlo para un 3D más fluido
SIM_ORIGIN = (2.451050, -76.591330)   # punto de partida del rover simulado (lat, lon)
SIM_ALTITUDE_M = 1723.0
SIM_RADIO_COLLISIONS = True           # pierde los comandos que llegan mientras el rover transmite
# Campos que el firmware real todavía NO envía (C, RA, TG, ID, DD, OR, SG, MA).
# True = el simulador los agrega para probar cómo se verán cuando el firmware los incluya.
SIM_EXTENDED_FIELDS = False
