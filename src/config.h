#pragma once

/**
 * @file config.h
 * @brief Configuración centralizada del proyecto ESP32 Ambilight.
 *
 * Todas las constantes ajustables del sistema viven aquí.
 * Al tenerlas en un solo lugar podés calibrar el comportamiento
 * sin tener que buscar números sueltos en el resto del código.
 */

// ================================================================
//  HARDWARE — TIRA LED
// ================================================================

/** GPIO al que está conectado el pin DATA de la tira LED. */
#define LED_PIN             2

/**
 * Cantidad de LEDs por lado. Ajustá según tu instalación real.
 * El orden físico asumido es: TOP izq→der → RIGHT arr→abj
 *                           → BOTTOM der→izq → LEFT abj→arr
 */
#define LED_COUNT_TOP       72
#define LED_COUNT_BOTTOM    72
#define LED_COUNT_LEFT      40
#define LED_COUNT_RIGHT     40

/** Total de LEDs (calculado automáticamente). No modificar. */
#define LED_COUNT           (LED_COUNT_TOP + LED_COUNT_BOTTOM + LED_COUNT_LEFT + LED_COUNT_RIGHT)

/** Protocolo de la tira (WS2812B es el más común, tipo NeoPixel). */
#define LED_TYPE            WS2812B

/**
 * Orden de los canales de color dentro del chip de la tira.
 * WS2812B normalmente es GBR, pero puede variar entre fabricantes.
 * Si los colores se ven raros (ej: rojo sale verde), cambiar a RGB o BGR.
 */
#define CRGB_ORDER          GBR

/** Brillo global de los LEDs (0–255). 50 ≈ 20% para ahorro energético. */
#define BRIGHTNESS          50


// ================================================================
//  PROCESAMIENTO DE COLOR
// ================================================================

/**
 * Luminancia mínima (0–255) debajo de la cual el LED se fuerza a negro.
 * Evita que píxeles oscuros del fondo produzcan LEDs tenuemente encendidos.
 * Aumentar si hay "ruido" de luz en escenas oscuras.
 */
#define BLACK_THRESHOLD     40

/**
 * Factor de suavizado temporal entre frames (0–255).
 * Controla qué tan rápido reaccionan los LEDs a los cambios de color.
 *   0   = los LEDs nunca cambian (congelados en el primer color)
 *   255 = cambio instantáneo sin suavizado
 *   28  ≈ transición suave de ~10 frames
 * Se usa con la función blend() de FastLED.
 */
#define SMOOTHING_FACTOR    28

/**
 * Corrección de tinte para el sensor OV5640.
 * El sensor tiende a producir imágenes algo amarillentas (poco azul y verde).
 * Multiplicar G y B por un factor > 1.0 compensa esto.
 * Ajustar visualmente comparando el color de los LEDs con el TV.
 */
#define COLOR_CORRECTION_G  1.1f
#define COLOR_CORRECTION_B  1.1f


// ================================================================
//  IMAGEN DE LA CÁMARA
// ================================================================

/** Resolución QQVGA: 160×120 px. Es la más pequeña disponible del OV5640.
 *  A mayor resolución → más precisión pero más CPU y memoria. */
#define IMAGE_WIDTH         160
#define IMAGE_HEIGHT        120

/**
 * Radio del bloque de muestreo por cada LED.
 * Se promedia un cuadrado de (2*R+1)² píxeles centrado en el punto del LUT.
 * R=0 → 1px exacto. R=1 → promedio de 9px (más estable, menos ruido).
 */
#define SAMPLE_RADIUS       1


// ================================================================
//  DETECCIÓN DE BARRAS NEGRAS (letterboxing / pillarboxing)
// ================================================================

/**
 * Mediana de luminancia (0–255) para clasificar una fila como "negra".
 * Se usan umbrales distintos top/bottom porque el borde superior tiende
 * a ser más brillante (subtítulos, logos) y necesita un umbral mayor.
 *
 * Calibrar según tu TV y material:
 *   - Muy bajo  → no detecta las barras (LEDs encendidos dentro de la barra)
 *   - Muy alto  → falsos positivos (clasifica contenido oscuro como barra)
 */
#define BLACK_BAR_MEDIAN_THRESHOLD_TOP     70
#define BLACK_BAR_MEDIAN_THRESHOLD_BOTTOM  40

/**
 * Altura máxima en píxeles a escanear desde cada borde del TV.
 * Las barras negras de movies 2.39:1 en un panel 16:9 ocupan ~12% ≈ 14px en 120px.
 * Poner 30px da margen sin perder rendimiento.
 */
#define MAX_BAR_SCAN_HEIGHT_PX             30

/**
 * Factor de suavizado del inset detectado (EMA — media móvil exponencial).
 * Para cada frame: nuevo_inset = detección * F + inset_anterior * (1-F)
 *   0.0  → nunca actualiza (ignora cambios)
 *   1.0  → reacción instantánea (puede parpadear en transiciones)
 *   0.25 → reacción en ~4 frames, equilibrio entre velocidad y estabilidad
 */
#define BLACK_BAR_SMOOTHING_FACTOR         0.25f

/**
 * Paso en X para el escaneo de filas (sampling horizontal).
 * En lugar de analizar cada píxel de la fila, saltamos de 4 en 4.
 * Reduce el costo de CPU ~4x con mínima pérdida de precisión.
 * Aumentar si el loop es lento; reducir a 1 para máxima precisión.
 */
#define BLACK_BAR_SCAN_STEP                4

/**
 * Tamaño del buffer de luminancias para calcular la mediana.
 * Es la cantidad de píxeles que caben en una fila con el step dado.
 * No modificar directamente — se deriva de las constantes anteriores.
 */
#define BLACK_BAR_LUM_BUF_SIZE             (IMAGE_WIDTH / BLACK_BAR_SCAN_STEP)


// ================================================================
//  TIPOS COMPARTIDOS ENTRE ARCHIVOS
// ================================================================

/**
 * @brief Par de coordenadas flotantes en el espacio de la imagen.
 * Se usa para los puntos de calibración del LUT y el trazado de curvas Bézier.
 * Definido aquí (en lugar de en main.cpp) para que app_httpd.cpp pueda usarlo
 * sin redeclaración y sin conflictos al linkear.
 */
struct Point { float x; float y; };
