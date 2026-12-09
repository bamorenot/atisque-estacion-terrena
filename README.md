# ATISQUE · Estación terrena

La estación terrena es una interfaz gráfica en Python para el rover ATISQUE. Solo se conecta el **LoRa de tierra
(REYAX RYLR998) por un adaptador TTL-USB**: por ese mismo puerto la interfaz **recibe la telemetría** y **envía los
comandos** al rover.

## Funciones

- **Misión** (columna derecha):
  - **DETENER ROVER**: el firmware no tiene un comando STOP, así que la interfaz envía `ATQ|TARGET|STOP` dos veces.
    Es un TARGET inválido: el rover borra la diana y detiene los motores en un segundo o menos.
  - **Calibración**: botones `CAL START` y `CAL END`. Antes de enviarlos, la interfaz revisa el fix GPS, los
    satélites, el HDOP y que el rover lleve al menos 8 s quieto. Durante la calibración muestra un cronómetro
    (5–120 s) y la distancia recorrida (se recomiendan 15–20 m). Después muestra la cuenta regresiva de la referencia
    de rumbo (60 s).
  - **Diana**: el operador la define a N metros y con un rumbo desde la posición del rover, escribiendo latitud y
    longitud, o haciendo clic en el mapa (**⌖ Elegir en el mapa**). La interfaz muestra la distancia, el rumbo, el
    rango en que el rover navega (1–500 m) y el comando exacto que se enviará.
  - **Comandos enviados**: hora, ID y estado de cada comando (`Enviado` significa que el módulo respondió `+OK`).
    El registro se guarda en `grabaciones/comandos_AAAAMMDD_HHMMSS.csv`, con el tiempo que cada comando esperó en
    cola y el tiempo de respuesta del módulo.
- **Mapa**: trayectoria GPS, diana ★ con su radio de llegada (1 m), límite de 500 m del firmware, línea
  rover→diana y tramo de calibración.
- **Consola LoRa** (pestaña junto a las gráficas): reemplaza al monitor serie de Arduino. Muestra lo que entra (`←`)
  y lo que sale (`→`). Permite enviar cualquier mensaje `ATQ|...` (la interfaz calcula el largo de `AT+SEND`) o
  comandos AT al módulo. También incluye **PING**, **Consultar módulo** y **Configurar módulo**
  (`AT+ADDRESS=2`, `AT+PARAMETER=8,7,1,12`).
- **Rover 3D**, acelerómetro y giroscopio, BMP280, GPS (velocidad `SPD` en km/h, hora UTC) y estado del enlace
  (periodo, RSSI, SNR).
- **Grabación** de la telemetría en CSV y **reproducción** de grabaciones. Un **simulador** imita el firmware ATISQUE
  para probar la interfaz sin hardware.

## Cómo se envían los comandos

Los comandos que el firmware entiende (`GPS_Manager.c` y `freertos.c`) se envían con `AT+SEND=1,<bytes>,<mensaje>`
y terminan en CR+LF:

```
ATQ|CAL|START|ID=n
ATQ|CAL|END|ID=n
ATQ|TARGET|LAT=2.451280|LON=-76.591368|ID=n
```

- `n` va de 1 a 65535. La interfaz lo incrementa automáticamente; el firmware no exige que sea único.
- El RYLR998 es half-duplex: mientras el rover transmite su telemetría (unos 0,6 s cada 3 s) no escucha. La interfaz
  calcula en qué momento del ciclo está el rover y solo evita esa franja. El resto del tiempo envía al instante, y
  nunca retiene un comando más de 1,5 s. Envía un comando a la vez y espera el `+OK` o `+ERR` del módulo.
- Si el operador pulsa varias veces el mismo comando mientras sigue en cola, el nuevo reemplaza al anterior (estado
  `Reemplazado`), para que la cola no se alargue.
- **El rover no confirma nada por LoRa.** `+OK` solo indica que el módulo de tierra transmitió. La confirmación se ve
  en el LED LD3 del rover: START → encendido fijo · END correcto → 3 parpadeos · error → 5 · TARGET aceptado → 1 ·
  TARGET inválido → 2. Un **CAL END** repetido da el error 4, por lo que no conviene reenviarlo si ya llegó.
- Lo que la interfaz muestra en **gris** (calibración, referencia, seguridad) es una **estimación** de la estación,
  hecha con los tiempos de envío y el GPS. Si el firmware agrega a la trama los campos `C, RA, TG, ID, DD, OR, SG, MA`
  (ver más abajo), la interfaz usa los valores reales y marca los comandos como **Confirmado**.

## Procedimiento de prueba

1. El operador enciende el rover y lo deja quieto unos 5 s, mientras se calibra el giroscopio.
2. Conecta el LoRa de tierra en la interfaz (115200 baudios) y espera a que haya fix y todos los chequeos estén en
   verde.
3. Pulsa **CAL START**, lleva el rover en línea recta 15–20 m con el frente hacia donde camina (sin girarlo más de
   45°), lo deja quieto unos 8 s y pulsa **CAL END** antes de que pasen 120 s.
4. Define la diana (por defecto 30 m con rumbo 0 = norte) y pulsa **Enviar TARGET** dentro de los 60 s que dura la
   referencia.
5. **DETENER ROVER** detiene el rover en cualquier momento.

## Instalación

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

## Uso

```powershell
.\.venv\Scripts\python.exe main.py          # modo normal
.\.venv\Scripts\python.exe main.py --sim    # arranca directamente con el simulador
```

## Formato de la trama

### Formato real del rover (el que se usa)

El LoRa REYAX entrega `+RCV=dir,largo,datos,rssi,snr`. Los datos son pares `CLAVE=valor` separados por `|`:

```
+RCV=1,178,CS|ST=1|AX=-0.02|AY=0.01|AZ=1.08|GX=-0.63|GY=2.78|GZ=-0.30|T=24.74|P=825.44|ALT=1696.07|GF=1|GT=234216.00|LAT=2.446177|LON=-76.598519|SAT=10|HDOP=1.75|GALT=1764.4|SPD=0.313|CRS=0,-28,12
```

`AX..AZ` g · `GX..GZ` °/s · `T` °C · `P` hPa · `ALT` m · `GF` fix GPS · `GT` hora UTC · `LAT LON` grados ·
`SAT` satélites · `HDOP` · `GALT` m · `SPD` km/h · `CRS` rumbo (VTG). `ST` es el estado de misión del **CanSat**
(0 IDLE, 1 ARMED, 2 FALLING, 3 TRIGGERED, 4 FINISHED), no del rover. Los paquetes truncados cuentan como error.

Con un paquete cada 3 s no es posible integrar el giroscopio: el roll y el pitch salen del acelerómetro, y el rumbo
sale del recorrido GPS (o del campo `OR`, si el firmware lo envía).

**Nota:** LAT y LON salen de la *última* sentencia NMEA que llegó al rover en ese instante (`Bridge_Manager.c`). Si
esa sentencia era GSV o GSA, se repite la posición anterior. Por eso la interfaz muestra la antigüedad de la posición
al calcular la diana.

### Campos opcionales que la interfaz ya entiende

El firmware puede agregarlos al `snprintf` de `Bridge_Update()`; todas las variables ya existen en `freertos.c`.

| Clave | Variable | Uso |
|---|---|---|
| `C` | `dbg_cal_estado` | estado real de la calibración (0–8) |
| `RA` | s desde `dbg_ref_orientacion_tick_ms` (−1 si no hay) | cuenta regresiva real |
| `TG` | `dbg_target_estado` | diana aceptada o rechazada |
| `ID` | último ID de comando aceptado | marca los comandos como **Confirmado** |
| `DD` | `dbg_diana_distancia_m` | distancia a la diana según el rover |
| `OR` | `dbg_orientacion_rover_deg` | rumbo del rover (modelo 3D y mapa) |
| `SG` | `dbg_seguridad_motor_estado` | motivo por el que avanza o no (0–7) |
| `MA` | `dbg_motor_accion` | acción SARSA (0–3, 255) |

Para probarlos con el simulador basta con poner `SIM_EXTENDED_FIELDS = True` en `config.py`.

### Formato alternativo (el del simulador antiguo)

Una línea de texto por paquete:

```
$R,t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,temp,pres,lat,lon*CK
$R,123456,0.012,-0.020,0.998,0.51,-0.12,0.03,23.1,-4.2,40.8,24.50,752.31,4.638200,-74.084000*49
```

| Campo | Unidad |
|---|---|
| `t_ms` | ms desde el arranque (`millis()`) |
| `ax ay az` | g |
| `gx gy gz` | °/s |
| `mx my mz` | µT |
| `temp` | °C |
| `pres` | hPa |
| `lat lon` | grados decimales (`0,0` = sin fix) |
| `*CK` | opcional: XOR en hexadecimal de lo que hay entre `$` y `*` |

- La interfaz ignora las líneas que no contienen `$R,` (por ejemplo, mensajes de depuración).
- También acepta módulos con comandos AT tipo REYAX (`+RCV=dir,largo,trama,rssi,snr`); en ese caso muestra el RSSI.
- `firmware/ejemplo_trama/ejemplo_trama.ino` contiene un ejemplo de firmware.
- Si el formato cambia, solo hace falta modificar `rover_gui/protocol.py`.

## Ajustes (`rover_gui/config.py`)

- `MAG_ALIGN_MPU9250`: el magnetómetro del MPU9250 tiene los ejes cruzados respecto al acelerómetro. Si el firmware
  ya los alinea, el valor debe ser `False`.
- `MAG_OFFSET`, `MAG_SCALE`, `GYRO_BIAS`: calibración. Sin calibrar el magnetómetro, el rumbo puede tener errores
  grandes.
- `MADGWICK_BETA`: los valores más altos corrigen más rápido, pero con más ruido.
- `SIM_ORIGIN`: punto de partida del simulador. `SIM_TELEMETRY_PERIOD_S`: 3 s, como el rover real.
- `LORA_ROVER_ADDR`, `LORA_GROUND_ADDR`, `LORA_PARAMETER`: direcciones y parámetros RF.
- `REF_VALID_S`, `CAL_*`, `TARGET_*`, `FW_TARGET_MAX_M`: límites del firmware. Si el equipo los cambia en
  `freertos.c`, también deben cambiarse aquí.
- `ROVER_AIRTIME_S`, `TX_GUARD_S`, `TX_MAX_WAIT_S`: franja que la interfaz evita para no transmitir a la vez que el
  rover.

La convención de ejes del GY-91 en el rover es **x hacia adelante, y a la izquierda, z hacia arriba**. Si el sensor
se monta de otra forma, el modelo 3D se mueve con los ejes cambiados.

## Estructura

```
main.py                    punto de entrada
rover_gui/
  config.py                parámetros
  protocol.py              formato de la trama y parser
  sources.py               serial (lectura y envío), simulador ATISQUE, reproducción y grabador CSV
  commands.py              comandos al rover, cola half-duplex, seguimiento de calibración y diana
  mission_panel.py         panel de misión y consola LoRa
  ahrs.py                  filtro Madgwick
  state.py                 orientación, trayectoria GPS y estadísticas
  rover_model.py           modelo 3D del rover generado por código
  widgets.py               vista 3D, trayectoria, gráficas y tarjetas
  main_window.py           ventana principal
firmware/ejemplo_trama/    ejemplo de envío desde el rover
grabaciones/               telemetría y registros de comandos (solo se versiona el ejemplo del simulador)
```
