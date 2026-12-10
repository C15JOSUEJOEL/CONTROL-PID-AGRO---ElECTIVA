# Cacaneitor – Simulación PID X/Y en ESP32-S3 (ESP-IDF)

Simulación didáctica del **Cacaneitor**, una plataforma de dos ejes que mantiene una pelota en equilibrio con un **control PID por eje**. El programa corre en un **ESP32-S3** con **ESP-IDF**. La pelota, el panel táctil y la plataforma son simulados, así que puedes probar y ajustar el PID **sin conectar servos ni panel**.

> Proyecto de la Electiva de Mecatrónica – Grupo AGRO, ITLA, 2026.

---

## ¿Qué hace?

Cada 10 ms (100 Hz) el programa repite el lazo de control:

```
 Panel táctil  ──►  ESP32-S3  ──►  PID X + PID Y  ──►  Inclinación  ──►  Pelota
 (simulado)        (lee y=pos)    (calcula u)          (simulada)        (física)
      ▲                                                                     │
      └──────────────────────── retroalimentación ─────────────────────────┘
```

1. **Sensor:** lee la posición de la pelota con ruido de ±0,5 mm, como un panel resistivo real.
2. **Algoritmo:** un PID para X y otro para Y calculan el ángulo de la plataforma.
3. **Planta:** la pelota acelera según la inclinación: `a = (5/7)·g·sin(θ)`, que corresponde a una esfera maciza rodando.
4. Se repite hasta completar un ensayo de 6 s. Al final se muestran las **métricas** de cada eje.

Los ensayos se repiten sin parar, cada uno desde una posición inicial aleatoria.

## PID discreto implementado

```
e_k = r_k − y_k
I_k = I_{k−1} + e_k·Δt
D_k = (e_k − e_{k−1}) / Δt        (con filtro paso bajo)
u_k = Kp·e_k + Ki·I_k + Kd·D_k
```

Incluye:
- **Saturación:** la inclinación se limita a ±12°, que es el límite físico de la plataforma.
- **Anti-windup:** la integral solo se acumula cuando la salida no está saturada.
- **Filtro en la derivada:** reduce el efecto del ruido del sensor.
- **Parada de seguridad:** si la pelota sale del panel, el ensayo se detiene y se muestra un aviso.

## Estructura del proyecto

```
cacaneitor_idf/
├── CMakeLists.txt        # Proyecto ESP-IDF
├── README.md
├── .gitignore
└── main/
    ├── CMakeLists.txt    # Componente principal
    └── main.c            # Simulación + PID
```

## Requisitos

- Placa **ESP32-S3**, aunque también funciona en otros ESP32 cambiando el target.
- **ESP-IDF v5.x o v6.x**, instalado con el instalador de Espressif (EIM) o desde **Espressif-IDE**.
- Cable USB y el driver del puerto serie.

## Compilar y cargar

### Opción A: línea de comandos

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p COM3 flash monitor     # en Linux/Mac: -p /dev/ttyUSB0
```

Para salir del monitor usa `Ctrl + ]`.

### Opción B: Espressif-IDE

1. **File → Import → Espressif → Existing IDF Project** y selecciona esta carpeta.
2. En la barra de arriba, crea un **ESP Target** con `esp32s3` y el puerto COM de tu placa.
3. Pulsa **Build** (martillo) y luego **Launch** (Play verde).
4. Abre **Open a Terminal → ESP-IDF Serial Monitor**.

> **Importante:** pon el proyecto en una ruta **sin espacios ni tildes**, por ejemplo `C:\esp\cacaneitor_idf`.

## Salida de ejemplo

```
I (312) CACANEITOR: === Ensayo 1 | inicio x=79.0 mm y=-5.6 mm | Kp=0.90 Ki=0.05 Kd=0.45 ===
  t[s]    x[mm]    y[mm]  angX[deg] angY[deg]
  0.00    78.82    -5.50    -12.00      4.20
  0.25    50.81    -1.75      0.30     -0.60
  0.50    22.73     0.50      1.36     -0.08
  0.75     4.20     1.26      1.34      0.32
  1.00    -5.06     1.24      0.79      0.06
  ...
I (6420) CACANEITOR: Eje X: establec. 1.79 s | sobreimpulso 8.0 mm | cruces 1 | error final 0.89 mm
I (6421) CACANEITOR: Eje Y: establec. 0.04 s | sobreimpulso 1.3 mm | cruces 4 | error final 0.07 mm
```

### Métricas

| Métrica | Significado |
|---|---|
| **Establecimiento** | Tiempo hasta que la pelota queda dentro de ±5 mm del centro |
| **Sobreimpulso** | Cuánto se pasa del centro antes de volver |
| **Cruces** | Veces que cruza el centro (oscilación) |
| **Error final** | Distancia al centro al terminar el ensayo |

## Parámetros configurables

Están al inicio de `main/main.c`:

| Constante | Valor | Descripción |
|---|---|---|
| `KP`, `KI`, `KD` | 0.90 / 0.05 / 0.45 | Ganancias del PID |
| `DT_MS` | 10 | Periodo del lazo en ms |
| `ANG_MAX` | 12° | Inclinación máxima de la plataforma |
| `PANEL_HALF` | 0.10 m | Medio ancho del panel |
| `RUIDO` | 0.5 mm | Ruido del panel táctil |
| `TOLERANCIA` | 5 mm | Banda para el tiempo de establecimiento |
| `MODO_CSV` | 0 | Ponlo en `1` para imprimir todas las muestras en CSV y graficarlas |

### Experimentos sugeridos

Cambia **un solo parámetro a la vez** y compara las métricas:

- `KD = 0`: la pelota oscila mucho más, porque sin la derivada no hay amortiguamiento.
- `KP` alto (por ejemplo 2.0): la respuesta es más rápida pero con más sobreimpulso.
- `KI` alto (por ejemplo 0.5): aparece sobrecorrección.
- `RUIDO` mayor (por ejemplo 0.003): se ve cómo el ruido afecta al término D.

## Limitaciones

- **Es una simulación.** No lee el panel TSC2046 ni mueve los servos MG996R.
- Las ganancias, límites y dimensiones son **valores de ejemplo**, no medidos en el prototipo.
- El modelo ignora la fricción, el retardo de los servos y el acoplamiento entre ejes.
- En el equipo real falta convertir el ángulo de cada eje en la posición de los 4 servos, lo que depende de la geometría de los brazos.

## Próximos pasos

- [ ] Leer el panel táctil real (TSC2046 por SPI).
- [ ] Controlar los 4 servos MG996R con el periférico LEDC o MCPWM.
- [ ] Calibrar el centro y el signo de cada eje.
- [ ] Ajustar `Kp`, `Ki` y `Kd` en el prototipo.
- [ ] Mostrar el estado en la pantalla OLED I²C.

## ⚠️ Seguridad

Si pasas a hardware real: **desconecta la alimentación antes de colocar o retirar la pelota**, y nunca frenes la plataforma ni los brazos con la mano.

---

Grupo AGRO – ITLA, Electiva de Mecatrónica, 2026
