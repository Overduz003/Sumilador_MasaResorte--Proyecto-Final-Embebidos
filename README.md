# Simulación de Masa-Resorte-Amortiguador mediante Control de Admitancia e Impedancia

> Proyecto final · ESP32 + FreeRTOS · Servomotor Hiwonder HTD-35H · Motor DC JGA25-370

**Equipo**

| Integrante | Matrícula |
|---|---|
| Omar Verduzco | A07019516 |
| Rodrigo Armando Reveles | A01641220 |
| Gregorio Alejandro Orozco Torres | A01641967 |

---

## Resumen (TL;DR)

Hicimos que un actuador **se comporte como si fuera un sistema masa-resorte-amortiguador virtual**, sin usar sensores caros de fuerza o torque. En lugar de eso, **estimamos el torque a partir de la corriente del motor** (sensor INA219) y lo usamos dentro de dos estrategias de control:

- **Control de impedancia**: el sistema *responde con fuerza* cuando alguien lo mueve.
- **Control de admitancia**: el sistema *responde con movimiento* cuando alguien lo empuja.

Se implementó en dos plataformas, ambas controladas por un **ESP32 con FreeRTOS**:

| Plataforma | Control implementado |
|---|---|
| **Servomotor inteligente** Hiwonder HTD-35H | **Admitancia** |
| **Motor DC** con encoder | **Impedancia y admitancia** |

Se validó en tiempo real cambiando los parámetros desde teclado/monitor serial para obtener respuestas **oscilatoria, sub-amortiguada, críticamente amortiguada y amortiguada**.

---

## Índice

1. [Problema](#1-problema)
2. [Propuesta de solución](#2-propuesta-de-solución)
3. [Conceptos clave](#3-conceptos-clave)
4. [Arquitectura del sistema](#4-arquitectura-del-sistema)
5. [Componentes de hardware](#5-componentes-de-hardware)
6. [Comunicación y sensores](#6-comunicación-y-sensores)
7. [Software en tiempo real (FreeRTOS)](#7-software-en-tiempo-real-freertos)
8. [Control de impedancia y admitancia](#8-control-de-impedancia-y-admitancia)
9. [Filtros EMA](#9-filtros-ema)
10. [Resultados y demostraciones](#10-resultados-y-demostraciones)
11. [Trabajo futuro](#11-trabajo-futuro)

---

## 1. Problema

Los sistemas robóticos rígidos **no ofrecen una interacción física segura y adaptable** con las personas. Para lograrlo hay que emular dinámicas mecánicas (masa **M**, amortiguamiento **B** y rigidez **K**), pero hacerlo **sin sensores de fuerza/torque costosos** implica un reto de **estimación y control en tiempo real**.

## 2. Propuesta de solución

Los sistemas comerciales usan sensores de torque o fuerza de alto costo. Nuestra propuesta:

- Implementa **control de admitancia** en un **servomotor inteligente Hiwonder HTD-35H**.
- Implementa **control de impedancia y de admitancia** en un **motor DC**, **estimando el torque con la corriente** medida (INA219 por I²C).
- Ejecuta ambos controladores bajo **FreeRTOS**, con una **interfaz HMI** (terminal) y **validación en tiempo real**.
- Está diseñada para **escalar a múltiples grados de libertad**.

## 3. Conceptos clave

| Concepto | En palabras simples |
|---|---|
| **Masa-resorte-amortiguador (M, K, B)** | Modelo físico de referencia: **M** es la inercia, **K** qué tanto "regresa" a su posición (resorte) y **B** qué tanto frena el movimiento (amortiguador). |
| **Control de impedancia** | Mide el movimiento y **genera una fuerza/torque** acorde al modelo M-B-K virtual. |
| **Control de admitancia** | Mide la fuerza/torque externo y **genera un movimiento** acorde al modelo M-B-K virtual. |
| **Estimación por corriente** | El torque del motor es proporcional a su corriente: **Tr = K_t · I**. Así se evita un sensor de torque. |
| **Respuesta oscilatoria / sub-amortiguada / críticamente amortiguada / amortiguada** | Distintas "sensaciones" del sistema según el valor de **B**: desde rebotar mucho hasta volver lento y sin rebote. |

## 4. Arquitectura del sistema

El proyecto tiene **dos prototipos** que se complementan.

### Sistema principal: arquitectura distribuida (servo)

- La **HMI** y el **control de admitancia** corren directamente en un **ESP32 (FreeRTOS)**.
- Se comunica por **UART** con un **convertidor de nivel lógico (3.3 V ↔ 5 V)** hacia el servomotor **Hiwonder HTD-35H**: el ESP32 trabaja a 3.3 V y el servo a 5 V, por lo que el nivelador es necesario para comunicarse con él.

<img width="792" height="528" alt="Esquema servo + ESP32" src="https://github.com/user-attachments/assets/03a729e6-291e-4281-9b03-280a51612271" />

### Sistema complementario: motor DC

- Controlador embebido en **ESP32** con **motor DC**, **puente H IBT-2** (BTS7960) y **sensor de corriente INA219 (I²C)**.
- Permite **interacción física manual** y el **ajuste del amortiguamiento (B)** en vivo mediante el monitor serial (`Serial_Task`).
- Implementa control de **impedancia** y de **admitancia**.

<img width="798" height="445" alt="Esquema motor DC + ESP32" src="https://github.com/user-attachments/assets/a4a3f602-adc3-43f2-8851-a34b73861bf9" />

## 5. Componentes de hardware

| Componente | Función |
|---|---|
| **Servomotor HTD-35H** (Hiwonder) | Actuador inteligente del sistema principal |
| **ESP32** | Microcontrolador principal (FreeRTOS, control, HMI) |
| **Nivelador de voltaje 3.3 V ↔ 5 V** | Permite la comunicación UART entre el ESP32 y el servo |
| **BTS7960 / IBT-2** | Puente H para manejar el motor DC |
| **Motor DC JGA25-370** | Actuador del sistema complementario (con encoder en cuadratura) |
| **INA219** | Sensor de corriente por I²C (base de la estimación de torque) |
| **Potenciómetro (10 kΩ)** | Control de frecuencia (modo oscilación) |
| **Teclado matricial 4×4** | Captura de parámetros (K, B, M, F) |
| **Pantalla LCD 16×2** | Muestra los parámetros en uso |

## 6. Comunicación y sensores

- **UART half-duplex (protocolo Hiwonder):** tramas binarias con cabecera `0x55 0x55`, ID, longitud, comando y *checksum* invertido. Se usan: lectura rápida de **posición** (CMD 28), **voltaje** (CMD 27), control directo de **PWM en modo motor** (CMD 29) y **liberación de torque** (CMD 31).
- **Bus I²C Fast-Mode (400 kHz) con INA219:** lee la caída de voltaje en la resistencia *shunt* interna para calcular la **corriente real (I)** y estimar el **torque físico** aplicado (**Tr = K_t · I**).
- **Interrupciones y ADC:** decodificación de **encoder en cuadratura x4** mediante **interrupciones por hardware** (`IRAM_ATTR`) en el ESP32 y muestreo **ADC de 12 bits** con atenuación `ADC_11db`.

## 7. Software en tiempo real (FreeRTOS)

**¿Por qué FreeRTOS?** Se necesita **determinismo temporal** para muestrear el potenciómetro **sin jitter** mientras se atiende la interfaz de usuario (LCD/teclado) y la transmisión serial (monitor serial).

**Distribución dual-core (SMP):**

| Tarea | Core | Prioridad | Periodo |
|---|---|---|---|
| `ADC_Task` | 1 | 3 (alta) | 20 ms exactos (`vTaskDelayUntil`) |
| `Serial_Task` | 1 | 2 (media) | Transmisión UART cada 50 ms |
| `LCD_Task` | 0 | 1 (baja) | Refresco cada 180 ms, sin parpadeo |

**Sincronización:** una **cola de longitud 1** (`colaADC`) con `xQueueOverwrite` y `xQueuePeek` garantiza acceso **thread-safe** siempre al **dato más reciente** y **sin bloqueos**.

## 8. Control de impedancia y admitancia

**Ecuación dinámica virtual** (modelo masa-resorte-amortiguador):

```
τ_ext = M_d · ë + B_d · ė + K_d · e
```

donde `e` es el error de posición, y `M_d`, `B_d`, `K_d` son la masa, el amortiguamiento y la rigidez **deseados** (virtuales).

- En **impedancia**, el sistema usa esta ecuación para calcular el **torque** a aplicar a partir del movimiento medido.
- En **admitancia**, la misma ecuación se usa al revés: a partir del **torque externo** se calcula el **movimiento** que el sistema debe realizar.

### Servo (solo admitancia)

- **Control de admitancia:** convierte la **masa ingresada en gramos a inercia rotacional**, **compensa la gravedad** y la **fuerza contraelectromotriz**.

### Motor DC (impedancia y admitancia)

- **Control de impedancia directo:** **lazo interno PI de torque** que traduce el torque deseado en **PWM a 200 Hz**, permitiendo **ajustar B en vivo vía Serial**.
- **Control de admitancia:** el torque externo se estima con la corriente del INA219.

### Modo oscilación y compliancia (potenciómetro)

Variación continua de **frecuencia (0.2 – 2.5 Hz)**, **compensación inercial de corriente en vacío** y **liberación automática de torque** al detectar fuerza externa.

## 9. Filtros EMA

**Necesidad:** el encoder tiene **cuantización discreta** que introduce **ruido de alta frecuencia**, el cual se **amplifica al derivar numéricamente** la velocidad y la aceleración.

- **Estabilidad del lazo de impedancia:** suavizan las derivadas discretas (velocidad y aceleración) para que el ruido no genere **vibraciones en el torque virtual**; también filtran la corriente del INA219.
- **Ejecución ligera a 200 Hz (ESP32):** filtros exponenciales de primer orden con bajo costo computacional:

| Variable | Coeficiente |
|---|---|
| Velocidad (`a_vel`) | 0.18 |
| Aceleración (`a_acc`) | 0.12 |
| Corriente (`a_cur`) | 0.30 |

## 10. Resultados y demostraciones

### Demostración 1: control de admitancia (servo)

Los parámetros se capturan con el **teclado matricial** y se confirman en el monitor serial (`K, B, M, F`):

| Respuesta | K | B | M | F |
|---|---|---|---|---|
| **Amortiguada** | 0.6 | 0.2 | 80 | 1.0 |
| **Sub-amortiguada** | 0.6 | 0.0 | 80 | 1.0 |

Al quitar el amortiguamiento (B = 0) el sistema pasa de una respuesta amortiguada a una sub-amortiguada.

### Demostración 2: control de admitancia e impedancia (motor DC)

- **Admitancia:** se observaron las respuestas **sub-amortiguada**, **críticamente amortiguada** y **amortiguada**.
- **Impedancia:** se **cambió el factor de amortiguamiento desde el monitor serial** y se observaron las respuestas **oscilatoria**, **sub-amortiguada** y **amortiguada**.



**Admitancia**
https://github.com/user-attachments/assets/5d05cc90-8fd0-4f3a-b492-ae810985d001

**Impedancia**

https://github.com/user-attachments/assets/a9994903-fdf9-4301-8ff0-aa9b557dd532


## 11. Trabajo futuro

La arquitectura está diseñada para **escalar a múltiples grados de libertad**.

