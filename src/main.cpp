#include <Arduino.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h" // La nueva librería de servidor profesional
#include <FastLED.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "camera_pins.h" // Incluimos nuestro archivo de pines
#include "img_converters.h" // Para convertir imágenes
#include "secrets.h"

#include <algorithm> // Necesario para std::sort (cálculo de la mediana)
#include <vector>    // Necesario para el array dinámico de la mediana


// Prototipo de la función que está en app_httpd.cpp
void startCameraServer();

// === CONFIGURACIÓN DE CREDENCIALES ===
const char* ssid = WIFI_SSID;
const char* password = WIFI_PASSWORD;


// === CONFIGURACIÓN DE VARIABLES GLOBALES ===
#define LED_PIN 2


#define LED_COUNT_TOP 72 // Number of LEDs in the strip 
#define LED_COUNT_BOTTOM 72
#define LED_COUNT_LEFT 40
#define LED_COUNT_RIGHT 40
#define LED_COUNT (LED_COUNT_TOP + LED_COUNT_BOTTOM + LED_COUNT_LEFT + LED_COUNT_RIGHT)

#define LED_TYPE WS2812B
#define BRIGHTNESS 50
#define BLACK_THRESHOLD 40 // Threshold to consider a color as "black"
#define SMOOTHING_FACTOR 28 // Un valor entre 255 (rápido) y 0 (muy suave)
#define CRGB_ORDER GBR

// --- CONFIGURACIÓN PARA DETECCIÓN DE BANDAS NEGRAS ---
// --- Umbrales Asimétricos (¡AJUSTA ESTOS VALORES!) ---
#define BLACK_BAR_MEDIAN_THRESHOLD_TOP 70 
#define BLACK_BAR_MEDIAN_THRESHOLD_BOTTOM 40
#define MAX_BAR_SCAN_HEIGHT_PX 30 
#define BLACK_BAR_SMOOTHING_FACTOR 0.1f      // Factor de suavizado para los insets detectados (0.0 a 1.0)

// Variables globales para guardar el resultado de la detección de bandas negras
float detectedTopInset = 0.0f;     // Inset superior detectado como porcentaje (0.0 a 1.0)
float detectedBottomInset = 0.0f;  // Inset inferior detectado como porcentaje (0.0 a 1.0)

// CONFIGURACIÓN DE IMAGEN Y ANÁLISIS
#define IMAGE_WIDTH 160
#define IMAGE_HEIGHT 120  // QQVGA
#define SAMPLE_RADIUS 1  // Radio para el promedio de bloque (2 -> bloque de 5x5 píxeles). Esto para obtener un muestreo de color más suave.

struct Point {
  float x;
  float y;
};

// configuracion de coordenadas de las esquinas del televisor en la imagen distorcionada.
Point tvCorners[4] = {
  {9.0f, 45.0f},            // top-left
  {154.0f, 38.0f}, // top-right
  {110.0f, 63.0f}, // bottom-right
  {50.0f, 64.0f} // bottom-left
};

Point tvMidPoints[4] = {
  {80.0f, -30.0f},            // top-middle
  {138.0f, 53.0f}, // right-middle
  {80.0f, 63.0f}, // bottom-middle
  {20.0f, 55.0f} // left-middle
};

int tv_min_y = 0;
int tv_max_y = IMAGE_HEIGHT - 1;

// LUT final: para cada LED guardamos coordenada (x,y) en la imagen donde muestrear
struct MapEntry { uint16_t x; uint16_t y; };
MapEntry lut[LED_COUNT];

// Buffers globales
static uint8_t * rgb_buf = nullptr; // buffer RGB reutilizable
CRGB leds[LED_COUNT]; // Define the array of LEDs

// Herramientas para el sistema de dos núcleos (FreeRTOS)
TaskHandle_t cameraTaskHandle = NULL;
SemaphoreHandle_t bufferMutex = NULL;

// Variables para el cálculo de FPS
unsigned long lastFpsTime = 0;
int frameCount = 0;
bool ota_is_running = false; // Variable para controlar el estado de OTA


/**
 * @brief Calcula un punto en una curva Bézier cuadrática.
 * @param p0 El punto de inicio de la curva.
 * @param p1 El punto de control (el que define la curvatura).
 * @param p2 El punto final de la curva.
 * @param t  La posición a lo largo de la curva (de 0.0 a 1.0).
 * @return   El punto (x,y) calculado en la curva.
 */
Point getBezierPoint(Point p0, Point p1, Point p2, float t) {
    float u = 1.0f - t;
    float tt = t * t;
    float uu = u * u;

    float x = uu * p0.x + 2 * u * t * p1.x + tt * p2.x;
    float y = uu * p0.y + 2 * u * t * p1.y + tt * p2.y;
    
    return {x, y};
}


/**
 * @brief Calcula la coordenada para un LED y la guarda en el LUT.
 * * Realiza la transformación de perspectiva, redondea el resultado y lo sujeta
 * (clamping) a los límites de la imagen para garantizar que sea una coordenada válida.
 * * @param led_index El índice del LED en el array 'leds' y 'lut'.
 * @param u La coordenada horizontal ideal (0.0 a 1.0).
 * @param v La coordenada vertical ideal (0.0 a 1.0).
 */
void calculateAndSetLutEntry(int led_index, Point transformed_point) {

    // 2. Redondea las coordenadas al entero más cercano
    int px = round(transformed_point.x);
    int py = round(transformed_point.y);

    // 3. "Clamping": Asegura que las coordenadas estén dentro de los límites de la imagen
    lut[led_index].x = (uint16_t)max(0, min((int)IMAGE_WIDTH - 1, px));
    lut[led_index].y = (uint16_t)max(0, min((int)IMAGE_HEIGHT - 1, py));
}
// Esta función principal orquesta el cálculo y la generación del LUT completo.
void generateLUT() {
    Serial.println("Generando LUT...");

    int led_index = 0;

      // 1. Bucle para los LEDs de la ZONA SUPERIOR(de izquierda a derecha)
     // Calcula la posición ideal (u,v) para el i-ésimo LED de la tira superior.
        // 'v' siempre será 0.0 para el borde superior.
        // 'u' irá de 1.0 (derecha) a 0.0 (izquierda).
    for (int i = 0; i < LED_COUNT_TOP; i++) {
        float u = (LED_COUNT_TOP == 1) ? 0.5f : (float)i / (LED_COUNT_TOP - 1);
        float v = 0.0f; // Borde superior
        Point transformed_point = getBezierPoint(tvCorners[0], tvMidPoints[0], tvCorners[1], u);
        calculateAndSetLutEntry(led_index++, transformed_point);
    }
       // 4. Bucle para los LEDs de la ZONA DERECHA (de arriba hacia abajo)
    for (int i = 0; i < LED_COUNT_RIGHT; i++) {
        float u = 1.0f; // Borde derecho
        float v = (LED_COUNT_RIGHT == 1) ? 0.5f : (float)i / (LED_COUNT_RIGHT - 1);
        Point transformed_point = getBezierPoint(tvCorners[1], tvMidPoints[1], tvCorners[2], v);
        calculateAndSetLutEntry(led_index++, transformed_point);
    }

                // 2. Bucle para los LEDs de la ZONA INFERIOR (de derecha a izquierda)
    for (int i = 0; i < LED_COUNT_BOTTOM; i++) {
        float u = 1.0f  - ((LED_COUNT_BOTTOM == 1) ? 0.5f : (float)i / (LED_COUNT_BOTTOM - 1));
        float v = 1.0f; // Borde inferior
        Point transformed_point = getBezierPoint(tvCorners[3], tvMidPoints[2], tvCorners[2], u);
        calculateAndSetLutEntry(led_index++, transformed_point);
    }

                // 3. Bucle para los LEDs de la ZONA IZQUIERDA (de abajo hacia arriba)
    for (int i = 0; i < LED_COUNT_LEFT; i++) {
        float u = 0.0f; // Borde izquierdo
        float v = (LED_COUNT_LEFT == 1) ? 0.5f : (float)i / (LED_COUNT_LEFT - 1);
        Point transformed_point = getBezierPoint(tvCorners[3], tvMidPoints[3], tvCorners[0], v);
        calculateAndSetLutEntry(led_index++, transformed_point);
    }

    Serial.println("LUT generada correctamente.");
}

// ------------------ MUESTREO por BLOQUE ------------------
CRGB sampleBlockAverage(int cx, int cy) {
  long rsum=0, gsum=0, bsum=0; int count=0;
  for (int dy=-SAMPLE_RADIUS; dy<=SAMPLE_RADIUS; ++dy) {
    int y = cy + dy;
    if (y < 0 || y >= IMAGE_HEIGHT) continue;
    for (int dx=-SAMPLE_RADIUS; dx<=SAMPLE_RADIUS; ++dx) {
      int x = cx + dx;
      if (x < 0 || x >= IMAGE_WIDTH) continue;
      int idx = (y * IMAGE_WIDTH + x) * 3;
      rsum += rgb_buf[idx + 0];
      gsum += rgb_buf[idx + 1];
      bsum += rgb_buf[idx + 2];
      ++count;
    }
  }
  if (count == 0) return CRGB::Black;
  return CRGB(rsum / count, gsum / count, bsum / count);
}

// ================================================================
//      TAREA DEDICADA AL NÚCLEO 0: CAPTURA Y DESCOMPRESIÓN
// ================================================================
void cameraTask(void *pvParameters) {
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("fail to get frame buffer");
      continue; // Intenta de nuevo
    }

    // Pedimos la "llave" (mutex) para acceder al buffer compartido
    if (xSemaphoreTake(bufferMutex, portMAX_DELAY) == pdTRUE) {
      
      // Descomprimimos el JPEG en nuestro búfer global
    bool conversion_ok = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, rgb_buf);
      if (!conversion_ok) {
        Serial.println("fail to convert JPEG to RGB888");
        return;
      }
      // Devolvemos la "llave" para que el otro núcleo pueda usar el buffer
      xSemaphoreGive(bufferMutex);
    }
    esp_camera_fb_return(fb);
  }
}
int findBlackBorder(bool fromTop) {
    // Rango de escaneo vertical: dentro del tv_min_y/tv_max_y, limitado por MAX_BAR_SCAN_HEIGHT_PX.
    // Esto asegura que solo busquemos barras negras cerca de los bordes reales del TV.
    int scan_y_start_actual = fromTop ? tv_min_y : tv_max_y;
    int scan_y_end_limit = fromTop ? min(tv_max_y, tv_min_y + MAX_BAR_SCAN_HEIGHT_PX) : max(tv_min_y, tv_max_y - MAX_BAR_SCAN_HEIGHT_PX);

    std::vector<long> luminosities_in_row;
    int black_pixel_rows = 0;

    if (fromTop) {
        for (int y = scan_y_start_actual; y <= scan_y_end_limit; y++) { // Bucle de Y va desde el borde hacia adentro
            luminosities_in_row.clear();
            
            // --- DIFERENCIA CLAVE 2: Mapeo dinámico del rango X para CADA fila Y ---
            // Calcular 't_y' para la interpolación vertical (0.0=top del TV, 1.0=bottom del TV)
            float t_y = (float)(y - tv_min_y) / (tv_max_y - tv_min_y);
            t_y = constrain(t_y, 0.0f, 1.0f); 

            // Obtener el punto izquierdo y derecho para la fila 'y' actual,
            // interpolando a lo largo de los bordes izquierdo y derecho del TV.
            Point p_left_current = getBezierPoint(tvCorners[0], tvMidPoints[3], tvCorners[3], t_y);
            Point p_right_current = getBezierPoint(tvCorners[1], tvMidPoints[1], tvCorners[2], t_y);

            int scan_x_min_for_row = round(p_left_current.x);
            int scan_x_max_for_row = round(p_right_current.x);

            // Clamping para asegurar que X esté dentro de los límites de la imagen
            scan_x_min_for_row = constrain(scan_x_min_for_row, 0, IMAGE_WIDTH - 1);
            scan_x_max_for_row = constrain(scan_x_max_for_row, 0, IMAGE_WIDTH - 1);

            for (int x = scan_x_min_for_row; x < scan_x_max_for_row; x += 4) { // Escanea el ancho adaptado
                int idx = (y * IMAGE_WIDTH + x) * 3;
                if (idx < 0 || idx + 2 >= IMAGE_WIDTH * IMAGE_HEIGHT * 3) continue; 
                luminosities_in_row.push_back((long)(rgb_buf[idx+2] * 0.2126 + rgb_buf[idx+1] * 0.7152 + rgb_buf[idx] * 0.0722));
            }

            if (luminosities_in_row.empty()) continue;
            std::nth_element(luminosities_in_row.begin(), luminosities_in_row.begin() + luminosities_in_row.size() / 2, luminosities_in_row.end());
            long median_brightness = luminosities_in_row[luminosities_in_row.size() / 2];

            // Serial.printf("DBG Top Y=%d, Median=%ld\n", y, median_brightness); // Debug median
            
            if (median_brightness > BLACK_BAR_MEDIAN_THRESHOLD_TOP) { // Umbral específico para la mediana
                return black_pixel_rows;
            }
            black_pixel_rows++;
        }
    } else { // fromBottom
        for (int y = scan_y_start_actual; y >= scan_y_end_limit; y--) { // Bucle de Y va desde el borde hacia adentro
            luminosities_in_row.clear();

            // --- DIFERENCIA CLAVE 2 (igual que arriba): Mapeo dinámico del rango X ---
            float t_y = (float)(y - tv_min_y) / (tv_max_y - tv_min_y);
            t_y = constrain(t_y, 0.0f, 1.0f);

            Point p_left_current = getBezierPoint(tvCorners[0], tvMidPoints[3], tvCorners[3], t_y);
            Point p_right_current = getBezierPoint(tvCorners[1], tvMidPoints[1], tvCorners[2], t_y);
            
            int scan_x_min_for_row = round(p_left_current.x);
            int scan_x_max_for_row = round(p_right_current.x);
            
            scan_x_min_for_row = constrain(scan_x_min_for_row, 0, IMAGE_WIDTH - 1);
            scan_x_max_for_row = constrain(scan_x_max_for_row, 0, IMAGE_WIDTH - 1);

            for (int x = scan_x_min_for_row; x < scan_x_max_for_row; x += 4) {
                int idx = (y * IMAGE_WIDTH + x) * 3;
                if (idx < 0 || idx + 2 >= IMAGE_WIDTH * IMAGE_HEIGHT * 3) continue;
                luminosities_in_row.push_back((long)(rgb_buf[idx+2] * 0.2126 + rgb_buf[idx+1] * 0.7152 + rgb_buf[idx] * 0.0722));
            }
            
            if (luminosities_in_row.empty()) continue;
            std::nth_element(luminosities_in_row.begin(), luminosities_in_row.begin() + luminosities_in_row.size() / 2, luminosities_in_row.end());
            long median_brightness = luminosities_in_row[luminosities_in_row.size() / 2];

            // Serial.printf("DBG Bottom Y=%d, Median=%ld\n", y, median_brightness); // Debug median

            if (median_brightness > BLACK_BAR_MEDIAN_THRESHOLD_BOTTOM) { // Umbral específico para la mediana
                return black_pixel_rows;
            }
            black_pixel_rows++;
        }
    }
    return black_pixel_rows; 
}

/** Actualiza las variables globales `detectedTopInset` y `detectedBottomInset`.
*/
void detectBlackBars() {
    // findBlackBorder(true) devuelve el número de píxeles negros desde ARRIBA.
    // findBlackBorder(false) devuelve el número de píxeles negros desde ABAJO.
    int pixels_top_inset = findBlackBorder(true);
    int pixels_bottom_inset = findBlackBorder(false); 

    float effective_tv_height_px = (float)(tv_max_y - tv_min_y + 1); // La altura real en píxeles que ocupa el TV
    float new_top_inset_norm = (effective_tv_height_px > 0) ? ((float)pixels_top_inset / effective_tv_height_px) : 0.0f;
    float new_bottom_inset_norm = (effective_tv_height_px > 0) ? ((float)pixels_bottom_inset / effective_tv_height_px) : 0.0f;



    // Suavizado para que los cambios de aspect ratio no sean instantáneos
    detectedTopInset = (new_top_inset_norm * BLACK_BAR_SMOOTHING_FACTOR) + (detectedTopInset * (1.0f - BLACK_BAR_SMOOTHING_FACTOR));
    detectedBottomInset = (new_bottom_inset_norm * BLACK_BAR_SMOOTHING_FACTOR) + (detectedBottomInset * (1.0f - BLACK_BAR_SMOOTHING_FACTOR));

    // AÑADIR ESTAS LÍNEAS PARA DEBUG
    Serial.printf("DEBUG Insets: Top=%.4f, Bottom=%.4f (Raw Pixels: T=%d, B=%d)\n", detectedTopInset, detectedBottomInset, pixels_top_inset, pixels_bottom_inset);
}

// ================================================================
//       FUNCIÓN DE ANÁLISIS (Tu código, ahora como una función)
// ================================================================

void analizarImagen() {
    // El pdMS_TO_TICKS(100) es un tiempo de espera.
    // Si el loop no puede obtener la "llave" en 100ms, se salta el fotograma en lugar de quedarse bloqueado para siempre.
    if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        
        // *** PASO 1: Detectar barras negras ANTES de muestrear los LEDs ***
        detectBlackBars(); // Llama a la función para actualizar detectedTopInset y detectedBottomInset
         // Calcular los límites en PÍXELES del área de contenido dinámico.
        // Se basan en el área calibrada del TV (tv_min_y a tv_max_y) más los insets detectados.
        int content_start_y_px = tv_min_y + round(detectedTopInset * (tv_max_y - tv_min_y + 1));
        int content_end_y_px = tv_max_y - round(detectedBottomInset * (tv_max_y - tv_min_y + 1));
        float content_height_px = (float)(content_end_y_px - content_start_y_px);

        // Asegurarse de que el content_height_px sea al menos 1 para evitar divisiones por cero.
        // Si content_height_px es muy pequeño o negativo, significa que las barras se superponen,
        // así que el contenido se colapsa en el centro del TV.
        if (content_height_px <= 0.0f) {
            content_height_px = 1.0f; // Fuerza una altura mínima para evitar NaN o divisiones por cero
            content_start_y_px = tv_min_y + (tv_max_y - tv_min_y) / 2; // Centra el muestreo
            content_end_y_px = content_start_y_px;
        }

        for (int i = 0; i < LED_COUNT; i++) {
            // 1. Obtener la coordenada original del LUT para este LED
            MapEntry original_lut_entry = lut[i];
            int final_x = original_lut_entry.x; // La X no se ajusta por barras negras

            // 1. Normalizar la Y del LUT *dentro del rango calibrado del TV* (tv_min_y a tv_max_y)
            float original_y_relative_to_tv = ((float)original_lut_entry.y - tv_min_y) / (tv_max_y - tv_min_y);
            original_y_relative_to_tv = constrain(original_y_relative_to_tv, 0.0f, 1.0f);
            
            // 2. Mapear esa Y normalizada al nuevo rango dinámico del contenido (content_start_y_px a content_end_y_px)
            int final_y = (int)(content_start_y_px + (original_y_relative_to_tv * content_height_px));
            
            // 3. Clamping final de seguridad para 'final_y'
            final_y = max(0, min(IMAGE_HEIGHT - 1, final_y));

            // 2. Tomar un promedio de un bloque de píxeles en la coordenada (X original, Y ajustada)
            CRGB new_color = sampleBlockAverage(final_x, final_y);

            // 3. Ajustar brillo basado en luminancia percibida (tu lógica existente)
            long luminancia = (new_color.r * 54 + new_color.g * 183 + new_color.b * 19) >> 8;

            float factor = constrain((luminancia - 5.0f) / (BLACK_THRESHOLD - 5.0f), 0.0f, 1.0f);
            new_color.r = (uint8_t)(new_color.r * factor);
            new_color.g = (uint8_t)(new_color.g * factor);
            new_color.b = (uint8_t)(new_color.b * factor);

            // ---- Forzar blanco puro si luminancia alta ----
            if (luminancia > 250) { new_color = CRGB::White; }

            // ---- Ajuste por zona para corregir amarillento ----
            new_color.g = min(255, (int)(new_color.g * 1.1f));
            new_color.b = min(255, (int)(new_color.b * 1.1f));
            
            // 4. Aplicar umbral de negro (DESCOMENTADO)
            if (new_color.r < BLACK_THRESHOLD && new_color.g < BLACK_THRESHOLD && new_color.b < BLACK_THRESHOLD) {
                new_color = CRGB::Black;
            }

            // 5. Aplicar suavizado y asignar al LED
            leds[i] = blend(leds[i], new_color, SMOOTHING_FACTOR);
        }
        xSemaphoreGive(bufferMutex);
    } else {
        Serial.println("Ambilight Task no pudo obtener el mutex.");
    }

    FastLED.show();
}
void setup() {

  //WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Desactiva el detector de caídas de voltaje

  Serial.begin(115200);
  Serial.println("Camera setup started...");

  // Initialize camera pins
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG; // Use JPEG format
  config.frame_size = FRAMESIZE_QQVGA; // Set frame size to QQVGA 160x120
  config.fb_location = CAMERA_FB_IN_PSRAM; // Use PSRAM for frame buffer
  config.jpeg_quality = 16; //
  config.fb_count = 2;

  // Initialize the camera
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    return;
  }

  Serial.println("Camera setup completed.");
 // ================================================================
  //         AQUÍ FIJAMOS LOS AJUSTES DE LA CÁMARA
  // ================================================================
  sensor_t * s = esp_camera_sensor_get();
  int r_gain = 1365;
  int g_gain = 975;
  int b_gain = 950;
  s->set_awb_gain(s, 1);         // 1 = enable AWB gain
  s->set_reg(s, 0x3406, 1, 1);
  s->set_whitebal(s, 1);          // 0 = disable Auto White Balance
  s->set_reg(s, 0x3400, 0xFFF, r_gain); // Registro para la ganancia Roja (R)
  s->set_reg(s, 0x3402, 0xFFF, g_gain); // Registro para la ganancia Verde (G)
  s->set_reg(s, 0x3404, 0xFFF, b_gain); // Registro para la ganancia Azul (B)
  s->set_quality(s, 14);

  //s->set_wb_mode(s, 4);           // 0-4 (4 = Incandescent)
  s->set_saturation(s, 4);
  s->set_contrast(s, -1);
  s->set_brightness(s, -1);        // 0 = default
  s->set_raw_gma(s, 1);           // 1 = enable GMA (o 0 para desactivar)
  s->set_vflip(s, 1);            // 0 = disable vertical flip
  s->set_dcw(s, 1);             // 1 = enable deinterlacing
  s->set_aec2(s, 1);
  s->set_exposure_ctrl(s, 0); // 0 = disable Auto Exposure Control
  s->set_ae_level(s, 0);
  s->set_aec_value(s, 884);      // 0-1200 (valor más alto = imagen más oscura)
  s->set_hmirror(s, 0); // 1 = enable horizontal mirroring

    // Reservar buffer RGB una sola vez
  rgb_buf = (uint8_t*) ps_malloc(IMAGE_WIDTH * IMAGE_HEIGHT * 3);
  if (!rgb_buf) {
    Serial.println("ERROR: No se puede reservar rgb_buf");
    while(1) delay(1000);
  }

  // Crear el Mutex ANTES de iniciar la tarea que lo usa
  bufferMutex = xSemaphoreCreateMutex();
  if (bufferMutex == NULL) {
    Serial.println("ERROR: No se pudo crear el Mutex");
  }

  // Iniciar la Tarea de la Cámara en el Núcleo 0
  xTaskCreatePinnedToCore(
      cameraTask,         // Función a ejecutar
      "Camera Task",      // Nombre de la tarea
      8192,               // Tamaño de la pila (stack)
      NULL,               // Parámetros de la tarea
      2,                  // Prioridad (más alta que el loop)
      &cameraTaskHandle,  // Handle de la tarea
      0                   // Pin al núcleo 0
  );

  Serial.println("Tarea de cámara iniciada en el Núcleo 0.");

   // Calcular el rango vertical de la TV en la imagen de la cámara
    tv_min_y = min((int)tvCorners[0].y, (int)tvCorners[1].y);
    tv_max_y = max((int)tvCorners[2].y, (int)tvCorners[3].y);

    // Asegurarse de que los límites estén dentro de la imagen
    tv_min_y = max(0, tv_min_y);
    tv_max_y = min(IMAGE_HEIGHT - 1, tv_max_y);

  // Inicializar FastLED
  FastLED.addLeds<LED_TYPE, LED_PIN, CRGB_ORDER>(leds, LED_COUNT);
  FastLED.setBrightness(BRIGHTNESS); // Set initial brightness of the LEDs
  FastLED.clear(); // Clear the LED strip
  FastLED.show(); // Update the LED strip 

  //runHomographyTest();

  //Calibracion de imagen
    generateLUT();

    // --- Conexión WiFi ---
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi Conectado");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());

  // Iniciar el servidor web
  startCameraServer();
  Serial.println("Servidor web iniciado.");

    // ================================================================
  //        LÓGICA OTA
  // ================================================================
  // Opcional: Dale un nombre de red a tu dispositivo
  ArduinoOTA.setHostname("ambilight-tv");

  // Opcional: Pon una contraseña para las actualizaciones
  // ArduinoOTA.setPassword("tu_contraseña_ota");

  // Configurar los eventos de la actualización para ver el progreso en el Monitor Serie
  ArduinoOTA.onStart([]() {
    ota_is_running = true;
    String type;
    if (ArduinoOTA.getCommand() == U_FLASH)
      type = "sketch";
    else // U_SPIFFS
      type = "filesystem";
    Serial.println("Start updating " + type);
  });
  ArduinoOTA.onEnd([]() {
    ota_is_running = false;
    Serial.println("\nEnd");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    ota_is_running = false;
    Serial.printf("Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR) Serial.println("End Failed");
  });

  ArduinoOTA.begin(); // Iniciar el servicio OTA
  Serial.println("Servicio OTA listo.");
}


void loop() {
  // Manejar las actualizaciones OTA
  ArduinoOTA.handle();
  // 1. Capturar una imagen y analizarla
    if (!ota_is_running) {
      vTaskResume(cameraTaskHandle);  // Asegúrate de que esté corriendo
    analizarImagen();
  } else {
    // Si hay una OTA, le damos un respiro al procesador
    vTaskSuspend(cameraTaskHandle);
    delay(10); 
  }
}

