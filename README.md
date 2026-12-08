# Controlador Suavizado de Brazo Robótico 6-DOF (Arduino Uno)

![Plataforma](https://img.shields.io/badge/Plataforma-Arduino%20Uno-00979D?style=flat-square&logo=arduino&logoColor=white)
![Lenguaje](https://img.shields.io/badge/Lenguaje-C%2B%2B-00599C?style=flat-square&logo=c%2B%2B&logoColor=white)
![Grados de Libertad](https://img.shields.io/badge/DOF-6%20Servos-orange?style=flat-square)
![Serial](https://img.shields.io/badge/Baud%20Rate-115200-success?style=flat-square)

Firmware en C++ para **Arduino Uno** diseñado para controlar hasta **6 servomotores** (brazo robótico de 6 grados de libertad o sistema multi-servo) mediante comunicación serial de alta velocidad. Implementa interpolación lineal no bloqueante para lograr desplazamientos fluidos, reducir vibraciones mecánicas y evitar picos de corriente en los arranques.

---

## Características Principales

* **Movimiento suavizado no bloqueante:** Control basado en `millis()` sin uso de `delay()`, actualizando las posiciones cada **15 ms** con incrementos máximos de **2.0°** por ciclo (~133.3°/s).
* **Protocolo serial delimitado:** Recepción de tramas estructuradas `<a1,a2,a3,a4,a5,a6>` que evitan lecturas parciales o desincronización de datos.
* **Confirmación y telemetría:** Respuestas inmediatas mediante `ACK`, consulta de posición actual en tiempo real (`STATUS`) y retorno a postura neutral (`HOME`).
* **Protección integrada:** Restricción automática de ángulos entre `0°` y `180°` mediante `constrain()` y control de desbordamiento de búfer serial (`48` bytes).

---

## Hardware y Conexiones

### Requisitos
* 1x **Arduino Uno** (o placa compatible con 6 salidas PWM).
* 6x **Servomotores** (ej. SG90, MG90S, MG996R).
* 1x **Fuente de alimentación externa dedicada** de `5V – 6V` (recomendado mínimo `3A – 5A` según el torque de los servos).

### Tabla de Pines (PWM)

| Índice | Articulación Sugerida | Pin Arduino (PWM) | Ángulo Inicial (Arranque) | Ángulo Comando `HOME` |
| :--- | :--- | :---: | :---: | :---: |
| **Servo 0** | Base (Rotación) | `D3` | `90°` | `90°` |
| **Servo 1** | Hombro | `D5` | `110°` | `90°` |
| **Servo 2** | Codo | `D6` | `60°` | `90°` |
| **Servo 3** | Muñeca (Pitch) | `D9` | `90°` | `90°` |
| **Servo 4** | Muñeca (Roll) | `D10` | `90°` | `90°` |
| **Servo 5** | Efector final / Pinza | `D11` | `90°` | `90°` |

> **Nota de alimentación:** Nunca alimentes los 6 servomotores directamente desde el pin `5V` del Arduino Uno. Conecta el positivo de la fuente externa al cable `VCC` de los servos y une la tierra (`GND`) de la fuente externa con el `GND` del Arduino.

---

## Protocolo de Comunicación Serial

* **Velocidad:** `115200 baudios`
* **Configuración:** `8N1` (8 bits de datos, sin paridad, 1 bit de parada)

### Comandos Disponibles

| Comando / Trama | Descripción | Ejemplo de Envío | Respuesta Esperada |
| :--- | :--- | :--- | :--- |
| `<a1,a2,a3,a4,a5,a6>` | Establece los 6 ángulos objetivo (`0` a `180`). | `<90,120,45,90,90,30>` | `ACK: <90,120,45,90,90,30>` |
| `HOME` + `\n` | Mueve suavemente todos los servos a `90°`. | `HOME` | `ACK: <90,90,90,90,90,90>` |
| `STATUS` + `\n` | Devuelve la posición interpolada actual de cada servo. | `STATUS` | `POS: <90,115,52,90,90,60>` |

### Mensajes de Sistema y Error

* `READY: Arduino Uno 6-DOF listo a 115200 baudios.` — Emitido al completar la inicialización en `setup()`.
* `ERR: Se esperaban 6 angulos.` — La trama recibida entre `< >` no contiene exactamente 6 valores separados por comas.
* `ERR: Buffer serial lleno.` — Se superó el límite de `47` caracteres útiles antes de cerrar la trama o enviar salto de línea.

---

## Código Fuente (`firmware_6dof.ino`)

```cpp
#include <Servo.h>

const uint8_t NUM_SERVOS = 6;
const uint8_t SERVO_PINS[NUM_SERVOS] = {3, 5, 6, 9, 10, 11};
const int INITIAL_ANGLES[NUM_SERVOS] = {90, 110, 60, 90, 90, 90};

const unsigned long UPDATE_INTERVAL_MS = 15;
const float MAX_STEP_DEG = 2.0;

Servo servos[NUM_SERVOS];
float currentAngles[NUM_SERVOS];
int targetAngles[NUM_SERVOS];

const uint8_t BUFFER_SIZE = 48;
char rxBuffer[BUFFER_SIZE];
uint8_t rxIndex = 0;
bool receivingFrame = false;
unsigned long lastServoUpdate = 0;

void setup() {
  Serial.begin(115200);

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    currentAngles[i] = (float)INITIAL_ANGLES[i];
    targetAngles[i] = INITIAL_ANGLES[i];
    servos[i].attach(SERVO_PINS[i]);
    servos[i].write(INITIAL_ANGLES[i]);
  }

  Serial.println(F("READY: Arduino Uno 6-DOF listo a 115200 baudios."));
}

void loop() {
  readSerialData();
  updateServosSmooth();
}

void readSerialData() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '<') {
      receivingFrame = true;
      rxIndex = 0;
      continue;
    }

    if (c == '>' && receivingFrame) {
      rxBuffer[rxIndex] = '\0';
      receivingFrame = false;
      parseAngleFrame(rxBuffer);
      rxIndex = 0;
      continue;
    }

    if ((c == '\n' || c == '\r') && !receivingFrame) {
      if (rxIndex > 0) {
        rxBuffer[rxIndex] = '\0';
        handleManualCommand(rxBuffer);
        rxIndex = 0;
      }
      continue;
    }

    if (rxIndex < BUFFER_SIZE - 1) {
      rxBuffer[rxIndex++] = c;
    } else {
      receivingFrame = false;
      rxIndex = 0;
      Serial.println(F("ERR: Buffer serial lleno."));
    }
  }
}

void parseAngleFrame(char* frame) {
  int parsed[NUM_SERVOS];
  uint8_t count = 0;

  char* token = strtok(frame, ",");
  while (token != NULL && count < NUM_SERVOS) {
    parsed[count++] = atoi(token);
    token = strtok(NULL, ",");
  }

  if (count != NUM_SERVOS) {
    Serial.println(F("ERR: Se esperaban 6 angulos."));
    return;
  }

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    targetAngles[i] = constrain(parsed[i], 0, 180);
  }

  Serial.print(F("ACK: <"));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    Serial.print(targetAngles[i]);
    if (i < NUM_SERVOS - 1) Serial.print(',');
  }
  Serial.println('>');
}

void handleManualCommand(const char* cmd) {
  if (strcmp(cmd, "HOME") == 0) {
    for (uint8_t i = 0; i < NUM_SERVOS; i++) targetAngles[i] = 90;
    Serial.println(F("ACK: <90,90,90,90,90,90>"));
  } else if (strcmp(cmd, "STATUS") == 0) {
    Serial.print(F("POS: <"));
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      Serial.print((int)round(currentAngles[i]));
      if (i < NUM_SERVOS - 1) Serial.print(',');
    }
    Serial.println('>');
  }
}

void updateServosSmooth() {
  unsigned long now = millis();
  if (now - lastServoUpdate < UPDATE_INTERVAL_MS) return;
  lastServoUpdate = now;

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    float diff = (float)targetAngles[i] - currentAngles[i];
    if (abs(diff) > 0.1) {
      if (abs(diff) <= MAX_STEP_DEG) {
        currentAngles[i] = (float)targetAngles[i];
      } else {
        currentAngles[i] += (diff > 0) ? MAX_STEP_DEG : -MAX_STEP_DEG;
      }
      servos[i].write((int)round(currentAngles[i]));
    }
  }
}
```

---

## Instalación y Uso

1. Clona este repositorio o descarga el archivo `.ino`:
   ```bash
   git clone [https://github.com/tu-usuario/tu-repositorio.git](https://github.com/tu-usuario/tu-repositorio.git)
   ```
2. Abre el archivo en **Arduino IDE** (la librería `Servo.h` viene preinstalada por defecto).
3. Selecciona la placa **Arduino Uno** y el puerto `COM` / `/dev/ttyUSB*` correspondiente.
4. Compila y sube el código a la placa.
5. Abre el **Monitor Serial** configurado a **`115200` baudios** con terminación de línea **`Nueva línea (NL)`** y envía `<90,90,90,90,90,90>` o `STATUS` para verificar el funcionamiento.

---

## Personalización de Parámetros

Puedes ajustar el comportamiento cinemático modificando las constantes al inicio del código:

* `SERVO_PINS`: Cambia los pines PWM si utilizas otro orden de cableado o una placa distinta (como Arduino Mega o Nano).
* `INITIAL_ANGLES`: Define la postura de reposo segura a la que se moverán los servos inmediatamente al encender el sistema.
* `UPDATE_INTERVAL_MS` y `MAX_STEP_DEG`: Controlan la velocidad angular máxima (`MAX_STEP_DEG / UPDATE_INTERVAL_MS`). Reducir `MAX_STEP_DEG` a `1.0` genera movimientos más lentos y precisos; aumentarlo incrementa la rapidez de respuesta.