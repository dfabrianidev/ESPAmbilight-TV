#pragma once

// ================================================================
//  CONFIGURACIÓN CENTRALIZADA — ESP32 Ambilight
// ================================================================

// --- LEDs ---
#define LED_PIN             2
#define LED_COUNT_TOP       72
#define LED_COUNT_BOTTOM    72
#define LED_COUNT_LEFT      40
#define LED_COUNT_RIGHT     40
#define LED_COUNT           (LED_COUNT_TOP + LED_COUNT_BOTTOM + LED_COUNT_LEFT + LED_COUNT_RIGHT)
#define LED_TYPE            WS2812B
#define CRGB_ORDER          GBR
#define BRIGHTNESS          50

// --- Procesamiento de color ---
#define BLACK_THRESHOLD     40      // Luminancia mínima para no forzar negro
#define SMOOTHING_FACTOR    28      // 0=muy suave, 255=instantáneo
// Corrección de tinte: multiplica G y B para corregir el amarillento de la cámara
#define COLOR_CORRECTION_G  1.1f
#define COLOR_CORRECTION_B  1.1f

// --- Imagen de la cámara ---
#define IMAGE_WIDTH         160
#define IMAGE_HEIGHT        120   // QQVGA
#define SAMPLE_RADIUS       1     // Radio del bloque de muestreo (bloque de (2*R+1)² px)

// --- Detección de barras negras ---
// Umbral de mediana de luminancia para considerar una fila como "negra"
#define BLACK_BAR_MEDIAN_THRESHOLD_TOP     70
#define BLACK_BAR_MEDIAN_THRESHOLD_BOTTOM  40
// Altura máxima en px a escanear desde cada borde buscando la barra
#define MAX_BAR_SCAN_HEIGHT_PX             30
// Factor de suavizado del inset detectado (0.0=nunca cambia, 1.0=instantáneo)
#define BLACK_BAR_SMOOTHING_FACTOR         0.25f
// Step en X para el escaneo de filas (1=todos los px, 4=cada 4 px → más rápido)
#define BLACK_BAR_SCAN_STEP                4
// Buffer por fila: IMAGE_WIDTH / BLACK_BAR_SCAN_STEP
#define BLACK_BAR_LUM_BUF_SIZE             (IMAGE_WIDTH / BLACK_BAR_SCAN_STEP)

// ================================================================
//  TIPOS COMPARTIDOS
// ================================================================
struct Point { float x; float y; };
