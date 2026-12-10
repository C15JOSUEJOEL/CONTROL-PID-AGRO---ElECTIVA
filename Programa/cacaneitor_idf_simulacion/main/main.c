/*
 * Cacaneitor - Simulacion PID X/Y para ESP-IDF (ESP32-S3)
 *
 * Corre en la placa una simulacion de la pelota sobre la plataforma.
 * NO mueve servos ni lee el panel: la planta y el sensor son simulados.
 * Sirve para probar el PID discreto del manual (seccion 04) antes de
 * tocar el hardware real.
 *
 *   e_k = r_k - y_k
 *   I_k = I_{k-1} + e_k*dt
 *   D_k = (e_k - e_{k-1}) / dt
 *   u_k = Kp*e_k + Ki*I_k + Kd*D_k   (con saturacion y anti-windup)
 *
 * Compilar y cargar:
 *   idf.py set-target esp32s3
 *   idf.py build flash monitor
 *
 * Valores de ejemplo: ganancias, limites y fisica son supuestos,
 * no datos medidos del prototipo.
 */

#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_random.h"
#include "esp_log.h"

static const char *TAG = "CACANEITOR";

/* ---------- Parametros de la simulacion ---------- */
#define G           9.81f               /* gravedad [m/s^2]                 */
#define DT_MS       10                  /* periodo del lazo [ms] (100 Hz)   */
#define DT          (DT_MS / 1000.0f)   /* periodo del lazo [s]             */
#define T_ENSAYO    6.0f                /* duracion de cada ensayo [s]      */
#define ANG_MAX     (12.0f * (float)M_PI / 180.0f) /* inclinacion max [rad] */
#define PANEL_HALF  0.10f               /* medio ancho del panel [m]        */
#define RUIDO       0.0005f             /* ruido del panel [m] (+-0.5 mm)   */
#define TOLERANCIA  0.005f              /* banda de establecimiento [m]     */
#define IMPRIMIR_CADA 25                /* imprimir cada N muestras         */
#define MODO_CSV    0                   /* 1 = imprimir CSV en cada muestra */

/* Ganancias de ejemplo (ajustar segun la seccion 07 del manual) */
#define KP 0.90f
#define KI 0.05f
#define KD 0.45f

/* ---------- Controlador PID discreto ---------- */
typedef struct {
    float kp, ki, kd;
    float integral;
    float e_prev;
    float d_filtrada;
    float out_min, out_max;
} pid_t_ctrl;

static void pid_init(pid_t_ctrl *p, float kp, float ki, float kd,
                     float min, float max)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->integral = 0; p->e_prev = 0; p->d_filtrada = 0;
    p->out_min = min; p->out_max = max;
}

static float pid_update(pid_t_ctrl *p, float ref, float medida, float dt)
{
    float e = ref - medida;

    /* Derivada con filtro paso bajo (el D es sensible al ruido) */
    float d = (e - p->e_prev) / dt;
    p->d_filtrada = 0.7f * p->d_filtrada + 0.3f * d;
    p->e_prev = e;

    float i_nueva = p->integral + e * dt;
    float u = p->kp * e + p->ki * i_nueva + p->kd * p->d_filtrada;

    /* Saturacion + anti-windup: la integral solo avanza si no satura */
    if (u > p->out_max)      u = p->out_max;
    else if (u < p->out_min) u = p->out_min;
    else                     p->integral = i_nueva;

    return u;
}

/* ---------- Planta simulada ---------- */
typedef struct { float pos, vel; } eje_t;

/* Pelota maciza rodando: a = (5/7) * g * sin(theta) */
static void planta_paso(eje_t *b, float angulo, float dt)
{
    float a = (5.0f / 7.0f) * G * sinf(angulo);
    b->vel += a * dt;
    b->pos += b->vel * dt;
}

/* Panel tactil simulado: posicion + ruido aleatorio */
static float leer_panel(float pos)
{
    float r = (esp_random() / 4294967295.0f) * 2.0f - 1.0f;
    return pos + r * RUIDO;
}

/* Posicion inicial aleatoria dentro de +-80 mm */
static float pos_aleatoria(void)
{
    return ((esp_random() / 4294967295.0f) * 2.0f - 1.0f) * 0.08f;
}

/* ---------- Un ensayo completo ---------- */
static void ejecutar_ensayo(int n, float x0, float y0)
{
    pid_t_ctrl pid_x, pid_y;
    pid_init(&pid_x, KP, KI, KD, -ANG_MAX, ANG_MAX);
    pid_init(&pid_y, KP, KI, KD, -ANG_MAX, ANG_MAX);

    eje_t bx = { x0, 0 }, by = { y0, 0 };
    const float rx = 0.0f, ry = 0.0f;   /* objetivo: centro del panel */

    float sobre_x = 0, sobre_y = 0;
    int cruces_x = 0, cruces_y = 0, fuera_x = 0, fuera_y = 0;
    float ex_prev = rx - bx.pos, ey_prev = ry - by.pos;
    int pasos = (int)(T_ENSAYO / DT);

    ESP_LOGI(TAG, "=== Ensayo %d | inicio x=%.1f mm y=%.1f mm | Kp=%.2f Ki=%.2f Kd=%.2f ===",
             n, x0 * 1000, y0 * 1000, KP, KI, KD);
    if (MODO_CSV) printf("t,x_mm,y_mm,angX_deg,angY_deg\n");
    else          printf("  t[s]    x[mm]    y[mm]  angX[deg] angY[deg]\n");

    TickType_t ultimo = xTaskGetTickCount();

    for (int k = 0; k <= pasos; k++) {
        float t = k * DT;

        /* 1. SENSOR */
        float mx = leer_panel(bx.pos);
        float my = leer_panel(by.pos);

        /* 2. ALGORITMO: un PID por eje -> angulo de la plataforma */
        float ang_x = pid_update(&pid_x, rx, mx, DT);
        float ang_y = pid_update(&pid_y, ry, my, DT);

        /* 3. ACTUADORES + PLANTA (simulados) */
        planta_paso(&bx, ang_x, DT);
        planta_paso(&by, ang_y, DT);

        /* Seguridad: pelota fuera del panel -> detener ensayo */
        if (fabsf(bx.pos) > PANEL_HALF || fabsf(by.pos) > PANEL_HALF) {
            ESP_LOGW(TAG, "La pelota salio del panel en t=%.2f s. Revisar ganancias.", t);
            return;
        }

        /* Metricas (seccion 08) */
        float ex = rx - bx.pos, ey = ry - by.pos;
        if (ex * ex_prev < 0) cruces_x++;
        if (ey * ey_prev < 0) cruces_y++;
        ex_prev = ex; ey_prev = ey;
        if (bx.pos * x0 < 0 && fabsf(bx.pos) > sobre_x) sobre_x = fabsf(bx.pos);
        if (by.pos * y0 < 0 && fabsf(by.pos) > sobre_y) sobre_y = fabsf(by.pos);
        if (fabsf(ex) > TOLERANCIA) fuera_x = k;
        if (fabsf(ey) > TOLERANCIA) fuera_y = k;

        if (MODO_CSV)
            printf("%.2f,%.2f,%.2f,%.2f,%.2f\n", t, bx.pos * 1000, by.pos * 1000,
                   ang_x * 180 / M_PI, ang_y * 180 / M_PI);
        else if (k % IMPRIMIR_CADA == 0)
            printf("%6.2f  %7.2f  %7.2f   %7.2f   %7.2f\n", t,
                   bx.pos * 1000, by.pos * 1000,
                   ang_x * 180 / M_PI, ang_y * 180 / M_PI);

        /* Mantener el periodo exacto de 10 ms, como en el lazo real */
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(DT_MS));
    }

    ESP_LOGI(TAG, "Eje X: establec. %.2f s | sobreimpulso %.1f mm | cruces %d | error final %.2f mm",
             (fuera_x + 1) * DT, sobre_x * 1000, cruces_x, (rx - bx.pos) * 1000);
    ESP_LOGI(TAG, "Eje Y: establec. %.2f s | sobreimpulso %.1f mm | cruces %d | error final %.2f mm",
             (fuera_y + 1) * DT, sobre_y * 1000, cruces_y, (ry - by.pos) * 1000);
}

/* ---------- Tarea principal ---------- */
static void tarea_simulacion(void *arg)
{
    (void)arg;
    int n = 1;
    while (1) {
        ejecutar_ensayo(n++, pos_aleatoria(), pos_aleatoria());
        ESP_LOGI(TAG, "Siguiente ensayo en 3 s...\n");
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Simulacion Cacaneitor PID X/Y - ESP32-S3");
    xTaskCreate(tarea_simulacion, "sim_pid", 4096, NULL, 5, NULL);
}
