// Ejemplo de cómo debe enviar el rover la trama de telemetría por el LoRa.
// La lectura real de sensores depende de las librerías que use el equipo (MPU9250, BMP280, TinyGPS++).
// Aquí sólo importa el FORMATO de la línea:
//
//   $R,t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,temp,pres,lat,lon*CK\n
//
//   ax..az [g]  gx..gz [°/s]  mx..mz [µT]  temp [°C]  pres [hPa]  lat,lon [grados] (0,0 = sin fix)
//   CK = XOR en hexadecimal de los caracteres entre '$' y '*' (opcional pero recomendado)

#include <Arduino.h>

// Si el LoRa (p. ej. E32/E220 transparente) va en Serial1 / Serial2, se cambia aquí.
#define LORA Serial

struct Telemetria {
  float ax, ay, az, gx, gy, gz, mx, my, mz, temp, pres;
  double lat, lon;
};

String f(double v, int dec) {          // dtostrf funciona también en AVR (Uno/Nano/Mega)
  char buf[20];
  dtostrf(v, 0, dec, buf);
  return String(buf);
}

void enviarTrama(const Telemetria& t) {
  String p = "R,";
  p += String(millis()) + ",";
  p += f(t.ax, 3) + "," + f(t.ay, 3) + "," + f(t.az, 3) + ",";
  p += f(t.gx, 2) + "," + f(t.gy, 2) + "," + f(t.gz, 2) + ",";
  p += f(t.mx, 1) + "," + f(t.my, 1) + "," + f(t.mz, 1) + ",";
  p += f(t.temp, 2) + "," + f(t.pres, 2) + ",";
  p += f(t.lat, 6) + "," + f(t.lon, 6);

  uint8_t ck = 0;
  for (unsigned int i = 0; i < p.length(); i++) ck ^= p[i];
  char cks[3];
  sprintf(cks, "%02X", ck);

  LORA.print('$');
  LORA.print(p);
  LORA.print('*');
  LORA.println(cks);                    // println agrega "\r\n": la interfaz lo acepta
}

void setup() {
  LORA.begin(115200);                   // mismo baudrate que se elija en la interfaz
}

void loop() {
  Telemetria t;
  // TODO: reemplazar por las lecturas reales del GY-91 y del GPS
  t.ax = 0.0; t.ay = 0.0; t.az = 1.0;
  t.gx = 0.0; t.gy = 0.0; t.gz = 0.0;
  t.mx = 20.0; t.my = 0.0; t.mz = -30.0;
  t.temp = 24.5; t.pres = 752.3;
  t.lat = 0.0; t.lon = 0.0;             // 0,0 mientras el GPS no tenga fix

  enviarTrama(t);
  delay(200);                           // ~5 Hz; ajustar según el ancho de banda del LoRa
}
