/**
 * @file main.cpp
 * @brief Núcleo principal del sistema Ambilight con ESP32-S3 + OV5640.
 *
 * ARQUITECTURA DEL SISTEMA (dual-core FreeRTOS)
 * ================================================
 * Core 0 → cameraTask()  : captura frames JPEG de la cámara y los decodifica a RGB888
 * Core 1 → loop()         : analiza el buffer RGB, calcula colores y actualiza los LEDs
 *
 * La comunicación entre cores se hace a través de:
 *   - rgb_buf    : buffer compartido en PSRAM (memoria extra del ESP32-S3)
 *   - bufferMutex: semafóro mutex que garantiza acceso exclusivo al buffer
 *
 * FLUJO COMPLETO POR FRAME
 * ================================================
 * 1. cameraTask captura JPEG → decodifica a rgb_buf (Core 0)
 * 2. loop toma el mutex → lee rgb_buf → detecta barras negras
 * 3. Para cada LED consulta el LUT → muestrea un bloque de píxeles
 * 4. Aplica correcciones de color → blend suavizado → FastLED.show()
 *
 * PERSISTENCIA
 * ================================================
 * La calibración (8 puntos) se guarda en LittleFS como JSON.
 * Sobrevive reinicios. Se actualiza desde la UI web.
 */
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include <FastLED.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "camera_pins.h"
#include "img_converters.h"
#include "secrets.h"
#include "config.h"

#include <FS.h>
#include <LittleFS.h>
#include <algorithm>  // std::sort (para mediana en buffer estático)

// Prototipo de la función que está en app_httpd.cpp
void startCameraServer();

// === CONFIGURACIÓN DE CREDENCIALES ===
const char* ssid     = WIFI_SSID;
const char* password = WIFI_PASSWORD;

// ================================================================
//  PUNTOS DE CALIBRACIÓN DEL TV EN LA IMAGEN
//  Orden: [0]=top-left, [1]=top-right, [2]=bottom-right, [3]=bottom-left
// ================================================================

Point tvCorners[4] = {
  {9.0f,   45.0f},   // top-left
  {154.0f, 38.0f},   // top-right
  {110.0f, 63.0f},   // bottom-right
  {50.0f,  64.0f}    // bottom-left
};

Point tvMidPoints[4] = {
  {80.0f,  -30.0f},  // top-middle
  {138.0f,  53.0f},  // right-middle
  {80.0f,   63.0f},  // bottom-middle
  {20.0f,   55.0f}   // left-middle
};

// Rango vertical del TV en píxeles de la imagen (calculado desde los corners)
int tv_min_y = 0;
int tv_max_y = IMAGE_HEIGHT - 1;

// LUT: para cada LED guarda la coordenada (x,y) en la imagen donde muestrear
/**
 * @brief LUT (Look-Up Table) de muestreo.
 * Para cada LED guarda el punto (x,y) en la imagen de la cámara que debe leer.
 * Se calcula una sola vez con generateLUT() y se reutiliza cada frame.
 * Usar una LUT es mucho más eficiente que recalcular la posición Bezier en cada frame.
 */
struct MapEntry { uint16_t x; uint16_t y; };
MapEntry lut[LED_COUNT];

/**
 * @brief Buffer RGB en PSRAM.
 * Contiene el frame actual descomprimido: IMAGE_WIDTH * IMAGE_HEIGHT * 3 bytes.
 * Se asigna en PSRAM (ps_malloc) para no agotar la RAM interna del chip.
 * Se comparte entre los dos cores usando bufferMutex.
 */
static uint8_t* rgb_buf = nullptr;

/** Array de colores de los LEDs. FastLED lee este array en .show(). */
CRGB leds[LED_COUNT];

/**
 * @brief Insets normalizados de barras negras detectadas (0.0 a 1.0).
 * 0.0 = sin barra, 1.0 = barra ocupa todo el TV.
 * Se calculan por EMA (media móvil exponencial) para suavizar parpadeos.
 * Por ejemplo: topInset=0.10 significa que el 10% superior son barras negras.
 */
float detectedTopInset    = 0.0f;
float detectedBottomInset = 0.0f;

/**
 * @brief Handle de la tarea FreeRTOS de la cámara (Core 0).
 * Se usa para suspender/reanudar la captura durante OTA.
 */
TaskHandle_t     cameraTaskHandle = NULL;

/**
 * @brief Mutex que protege el acceso a rgb_buf.
 * El Core 0 escribe, el Core 1 lee. Sin mutex habría race conditions
 * (datos corruptos si ambos acceden al mismo tiempo).
 */
SemaphoreHandle_t bufferMutex     = NULL;

/**
 * @brief Flag de control OTA.
 * Cuando ArduinoOTA inicia una actualización suspende la tarea de cámara
 * para liberar recursos (RAM, CPU) al proceso de escritura en flash.
 */
bool ota_is_running = false;

/**
 * @brief Flag de stream MJPEG activo.
 * El servidor web setea este flag a true cuando hay un cliente viendo el stream.
 * El loop lo verifica y pausa el procesamiento Ambilight para evitar que
 * la cámara y el stream compitan por los mismos frame buffers.
 * 'volatile' garantiza que el compilador no optimice ni cachee esta lectura.
 */
volatile bool g_streaming = false;

/** @brief Timestamp del último print de debug de barras negras (throttling). */
unsigned long lastInsetDebugMs = 0;

// ================================================================
//  PERSISTENCIA LittleFS + JSON
// ================================================================
#define CALIBRATION_FILE "/calibration.json"

/**
 * @brief Guarda tvCorners y tvMidPoints en /calibration.json en LittleFS.
 */
void saveCalibrationToFS() {
  File f = LittleFS.open(CALIBRATION_FILE, "w");
  if (!f) {
    Serial.println("ERROR: No se pudo abrir calibration.json para escritura.");
    return;
  }
  // Formato JSON minimalista para evitar dependencias externas pesadas
  f.printf("{\"corners\":[[%.2f,%.2f],[%.2f,%.2f],[%.2f,%.2f],[%.2f,%.2f]],"
            "\"midpoints\":[[%.2f,%.2f],[%.2f,%.2f],[%.2f,%.2f],[%.2f,%.2f]]}",
    tvCorners[0].x, tvCorners[0].y,
    tvCorners[1].x, tvCorners[1].y,
    tvCorners[2].x, tvCorners[2].y,
    tvCorners[3].x, tvCorners[3].y,
    tvMidPoints[0].x, tvMidPoints[0].y,
    tvMidPoints[1].x, tvMidPoints[1].y,
    tvMidPoints[2].x, tvMidPoints[2].y,
    tvMidPoints[3].x, tvMidPoints[3].y
  );
  f.close();
  Serial.println("Calibración guardada en LittleFS.");
}

/**
 * @brief Carga tvCorners y tvMidPoints desde /calibration.json.
 *        Si el archivo no existe, mantiene los valores hardcodeados por defecto.
 */
void loadCalibrationFromFS() {
  if (!LittleFS.exists(CALIBRATION_FILE)) {
    Serial.println("calibration.json no encontrado, usando valores por defecto.");
    return;
  }
  File f = LittleFS.open(CALIBRATION_FILE, "r");
  if (!f) {
    Serial.println("ERROR: No se pudo abrir calibration.json para lectura.");
    return;
  }
  String json = f.readString();
  f.close();

  // Parseo manual con sscanf para evitar dependencias externas
  float cx0,cy0,cx1,cy1,cx2,cy2,cx3,cy3;
  float mx0,my0,mx1,my1,mx2,my2,mx3,my3;

  int parsed = sscanf(json.c_str(),
    "{\"corners\":[[%f,%f],[%f,%f],[%f,%f],[%f,%f]],"
    "\"midpoints\":[[%f,%f],[%f,%f],[%f,%f],[%f,%f]]}",
    &cx0,&cy0,&cx1,&cy1,&cx2,&cy2,&cx3,&cy3,
    &mx0,&my0,&mx1,&my1,&mx2,&my2,&mx3,&my3
  );

  if (parsed == 16) {
    tvCorners[0] = {cx0, cy0};  tvCorners[1] = {cx1, cy1};
    tvCorners[2] = {cx2, cy2};  tvCorners[3] = {cx3, cy3};
    tvMidPoints[0] = {mx0, my0}; tvMidPoints[1] = {mx1, my1};
    tvMidPoints[2] = {mx2, my2}; tvMidPoints[3] = {mx3, my3};
    Serial.println("Calibración cargada desde LittleFS.");
  } else {
    Serial.printf("WARN: parsing de calibration.json falló (%d/16 campos). Usando defaults.\n", parsed);
  }
}


// ================================================================
//  CURVAS BÉZIER Y GENERACIÓN DE LUT
// ================================================================

/**
 * @brief Calcula un punto en una curva Bézier cuadrática.
 * p0=inicio, p1=control, p2=fin, t=[0.0..1.0]
 */
Point getBezierPoint(Point p0, Point p1, Point p2, float t) {
  float u  = 1.0f - t;
  float x  = u*u*p0.x + 2*u*t*p1.x + t*t*p2.x;
  float y  = u*u*p0.y + 2*u*t*p1.y + t*t*p2.y;
  return {x, y};
}

/**
 * @brief Calcula la coordenada en la imagen para un LED y la guarda en el LUT.
 */
void calculateAndSetLutEntry(int led_index, Point pt) {
  int px = round(pt.x);
  int py = round(pt.y);
  lut[led_index].x = (uint16_t)max(0, min((int)IMAGE_WIDTH  - 1, px));
  lut[led_index].y = (uint16_t)max(0, min((int)IMAGE_HEIGHT - 1, py));
}

/**
 * @brief Recalcula los valores de tv_min_y / tv_max_y desde los corners actuales.
 */
void recalcTvBounds() {
  tv_min_y = max(0,             min((int)tvCorners[0].y, (int)tvCorners[1].y));
  tv_max_y = min(IMAGE_HEIGHT-1, max((int)tvCorners[2].y, (int)tvCorners[3].y));
}

/**
 * @brief Genera la LUT completa a partir de tvCorners y tvMidPoints.
 *        Orden: TOP (izq→der) → RIGHT (arr→abj) → BOTTOM (der→izq) → LEFT (abj→arr)
 */
void generateLUT() {
  Serial.println("Generando LUT...");
  int led_index = 0;

  // TOP (left → right)
  for (int i = 0; i < LED_COUNT_TOP; i++) {
    float u = (LED_COUNT_TOP == 1) ? 0.5f : (float)i / (LED_COUNT_TOP - 1);
    calculateAndSetLutEntry(led_index++, getBezierPoint(tvCorners[0], tvMidPoints[0], tvCorners[1], u));
  }
  // RIGHT (top → bottom)
  for (int i = 0; i < LED_COUNT_RIGHT; i++) {
    float v = (LED_COUNT_RIGHT == 1) ? 0.5f : (float)i / (LED_COUNT_RIGHT - 1);
    calculateAndSetLutEntry(led_index++, getBezierPoint(tvCorners[1], tvMidPoints[1], tvCorners[2], v));
  }
  // BOTTOM (right → left)
  for (int i = 0; i < LED_COUNT_BOTTOM; i++) {
    float u = 1.0f - ((LED_COUNT_BOTTOM == 1) ? 0.5f : (float)i / (LED_COUNT_BOTTOM - 1));
    calculateAndSetLutEntry(led_index++, getBezierPoint(tvCorners[3], tvMidPoints[2], tvCorners[2], u));
  }
  // LEFT (bottom → top)
  for (int i = 0; i < LED_COUNT_LEFT; i++) {
    float v = (LED_COUNT_LEFT == 1) ? 0.5f : (float)i / (LED_COUNT_LEFT - 1);
    calculateAndSetLutEntry(led_index++, getBezierPoint(tvCorners[3], tvMidPoints[3], tvCorners[0], v));
  }

  Serial.println("LUT generada correctamente.");
}

// ================================================================
//  MUESTREO POR BLOQUE DE PÍXELES
// ================================================================
CRGB sampleBlockAverage(int cx, int cy) {
  long rsum = 0, gsum = 0, bsum = 0;
  int  count = 0;
  for (int dy = -SAMPLE_RADIUS; dy <= SAMPLE_RADIUS; ++dy) {
    int y = cy + dy;
    if (y < 0 || y >= IMAGE_HEIGHT) continue;
    for (int dx = -SAMPLE_RADIUS; dx <= SAMPLE_RADIUS; ++dx) {
      int x = cx + dx;
      if (x < 0 || x >= IMAGE_WIDTH) continue;
      int idx = (y * IMAGE_WIDTH + x) * 3;
      rsum += rgb_buf[idx];
      gsum += rgb_buf[idx + 1];
      bsum += rgb_buf[idx + 2];
      ++count;
    }
  }
  if (count == 0) return CRGB::Black;
  return CRGB(rsum / count, gsum / count, bsum / count);
}


/**
 * @brief Tarea FreeRTOS asignada al Core 0: captura y descomprime frames.
 *
 * FreeRTOS es el sistema operativo de tiempo real del ESP32. Permite correr
 * tareas en paralelo en los dos núcleos del chip.
 *
 * Esta tarea corre en un bucle infinito en el Core 0 (separado del loop() principal):
 *   1. esp_camera_fb_get() bloquea hasta que haya un frame listo.
 *   2. fmt2rgb888() descomprime el JPEG a RGB888 en rgb_buf.
 *   3. Devuelve el frame buffer (fb_return) para que la cámara pueda reutilizarlo.
 *
 * @param pvParameters Arg estándar de FreeRTOS (no usado aquí).
 */
void cameraTask(void* pvParameters) {
  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("fail to get frame buffer");
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    if (xSemaphoreTake(bufferMutex, portMAX_DELAY) == pdTRUE) {
      if (!fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, rgb_buf)) {
        Serial.println("fail to convert JPEG to RGB888");
      }
      xSemaphoreGive(bufferMutex);
    }
    esp_camera_fb_return(fb);
  }
}


// ================================================================
//  DETECCIÓN DE BARRAS NEGRAS
// ================================================================

/**
 * @brief Escanea desde un borde del TV hacia adentro y cuenta filas negras.
 * @param fromTop  true = escanea desde arriba; false = desde abajo.
 * @return Número de filas de píxeles negros consecutivas desde el borde.
 *
 * Optimización: usa buffer estático en stack (sin heap alloc por frame).
 * El buffer tiene tamaño BLACK_BAR_LUM_BUF_SIZE = IMAGE_WIDTH / BLACK_BAR_SCAN_STEP.
 */
int findBlackBorder(bool fromTop) {
  const int threshold = fromTop ? BLACK_BAR_MEDIAN_THRESHOLD_TOP
                                : BLACK_BAR_MEDIAN_THRESHOLD_BOTTOM;
  const int y_start   = fromTop ? tv_min_y : tv_max_y;
  const int y_limit   = fromTop
      ? min(tv_max_y, tv_min_y + MAX_BAR_SCAN_HEIGHT_PX)
      : max(tv_min_y, tv_max_y - MAX_BAR_SCAN_HEIGHT_PX);
  const int y_step    = fromTop ? +1 : -1;

  long lum_buf[BLACK_BAR_LUM_BUF_SIZE];
  int  black_rows = 0;

  for (int y = y_start; fromTop ? (y <= y_limit) : (y >= y_limit); y += y_step) {
    // Calcular el rango X dinámico de la fila (adaptado a la geometría Bézier del TV)
    float t_y = (tv_max_y > tv_min_y)
        ? constrain((float)(y - tv_min_y) / (tv_max_y - tv_min_y), 0.0f, 1.0f)
        : 0.0f;

    Point p_left  = getBezierPoint(tvCorners[0], tvMidPoints[3], tvCorners[3], t_y);
    Point p_right = getBezierPoint(tvCorners[1], tvMidPoints[1], tvCorners[2], t_y);

    int x_min = constrain((int)round(p_left.x),  0, IMAGE_WIDTH - 1);
    int x_max = constrain((int)round(p_right.x), 0, IMAGE_WIDTH - 1);

    // Llenar buffer de luminancias con step
    int lum_count = 0;
    for (int x = x_min; x < x_max; x += BLACK_BAR_SCAN_STEP) {
      int idx = (y * IMAGE_WIDTH + x) * 3;
      if (idx < 0 || idx + 2 >= IMAGE_WIDTH * IMAGE_HEIGHT * 3) continue;
      // Usar el valor máximo de RGB en lugar de luminancia BT.709.
      // La luminancia penaliza mucho al rojo y al azul (ej. Rojo puro tiene luminancia baja y se detectaría como negro).
      long lum = (long)max(rgb_buf[idx], max(rgb_buf[idx+1], rgb_buf[idx+2]));
      
      if (lum_count < BLACK_BAR_LUM_BUF_SIZE)
        lum_buf[lum_count++] = lum;
    }

    if (lum_count == 0) continue;

    // Mediana sin allocación de heap: ordenar el buffer estático
    std::sort(lum_buf, lum_buf + lum_count);
    long median = lum_buf[lum_count / 2];

    if (median > threshold) return black_rows;  // fila con contenido → terminamos
    black_rows++;
  }
  return black_rows;
}

/**
 * @brief Actualiza detectedTopInset y detectedBottomInset con suavizado.
 */
void detectBlackBars() {
  int pixels_top    = findBlackBorder(true);
  int pixels_bottom = findBlackBorder(false);

  float height_px = (float)(tv_max_y - tv_min_y + 1);
  if (height_px <= 0.0f) height_px = 1.0f;

  float new_top    = (float)pixels_top    / height_px;
  float new_bottom = (float)pixels_bottom / height_px;

  // Límite de seguridad: nunca colapsar más del 35% por lado para evitar falsos positivos
  // que apaguen toda la tira de LEDs.
  if (new_top > 0.35f) new_top = 0.35f;
  if (new_bottom > 0.35f) new_bottom = 0.35f;

  detectedTopInset    = new_top    * BLACK_BAR_SMOOTHING_FACTOR + detectedTopInset    * (1.0f - BLACK_BAR_SMOOTHING_FACTOR);
  detectedBottomInset = new_bottom * BLACK_BAR_SMOOTHING_FACTOR + detectedBottomInset * (1.0f - BLACK_BAR_SMOOTHING_FACTOR);

  // Debug: solo imprimir cada 5 segundos para no saturar el Serial
  unsigned long now = millis();
  if (now - lastInsetDebugMs >= 5000) {
    Serial.printf("[BlackBar] Top=%.3f  Bottom=%.3f  (raw px: T=%d B=%d)\n",
                  detectedTopInset, detectedBottomInset, pixels_top, pixels_bottom);
    lastInsetDebugMs = now;
  }
}


// ================================================================
//  ANÁLISIS DE IMAGEN → LEDS
// ================================================================
/**
 * @brief Función central del Ambilight. Se ejecuta cada frame en el Core 1.
 *
 * Pasos:
 *   1. Tomar el mutex para leer rgb_buf de forma segura.
 *   2. Detectar barras negras con EMA.
 *   3. Para cada LED:
 *      a. Consultar la LUT para obtener el punto (x,y) calibrado.
 *      b. Remapear Y al área de contenido real (saltando barras).
 *      c. Promediar un bloque de píxeles alrededor del punto.
 *      d. Aplicar correcciones de color y umbral de negro.
 *      e. Hacer blend con el color anterior (suavizado temporal).
 *   4. Llamar FastLED.show() para transmitir los datos a los LEDs vía WS2812B.
 */
void analizarImagen() {
  if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
    return;  // skip frame si no hay datos disponibles
  }

  // ── 1. Detectar barras negras ──────────────────────────────────
  detectBlackBars();

  float tv_height_px = (float)(tv_max_y - tv_min_y + 1);

  // Límites en píxeles del área de contenido real (excluyendo barras)
  int content_y0 = tv_min_y + (int)round(detectedTopInset    * tv_height_px);
  int content_y1 = tv_max_y - (int)round(detectedBottomInset * tv_height_px);
  float content_h = (float)(content_y1 - content_y0);

  if (content_h <= 0.0f) {
    // Barras tan grandes que se superponen: centra el muestreo
    content_h  = 1.0f;
    content_y0 = tv_min_y + (tv_max_y - tv_min_y) / 2;
    content_y1 = content_y0;
  }

  // ── 2. Muestrear cada LED ──────────────────────────────────────
  for (int i = 0; i < LED_COUNT; i++) {
    MapEntry orig = lut[i];

    // X no cambia con las barras negras (son bandas horizontales)
    int final_x = orig.x;

    // Normalizar Y dentro del rango calibrado del TV [tv_min_y, tv_max_y]
    float y_norm = (tv_max_y > tv_min_y)
        ? constrain((float)(orig.y - tv_min_y) / (tv_max_y - tv_min_y), 0.0f, 1.0f)
        : 0.5f;

    // Remapear al rango de contenido dinámico (evita muestrear la barra negra)
    int final_y = constrain((int)(content_y0 + y_norm * content_h), 0, IMAGE_HEIGHT - 1);

    // Muestrear bloque de píxeles
    CRGB color = sampleBlockAverage(final_x, final_y);

    // ── 3. Post-proceso de color ───────────────────────────────────
    // Usar el canal más brillante para medir la "luz" real del píxel en lugar de BT.709 
    // (el BT.709 apagaba el color azul puro porque pesa 0.07)
    float max_color = (float)max(color.r, max(color.g, color.b));

    // Supresión de negro: fade suave hacia negro puro debajo del umbral
    float factor = constrain((max_color - 5.0f) / (BLACK_THRESHOLD - 5.0f), 0.0f, 1.0f);
    color.r = (uint8_t)(color.r * factor);
    color.g = (uint8_t)(color.g * factor);
    color.b = (uint8_t)(color.b * factor);

    // Forzar blanco puro en intensidades muy altas (opcional)
    if (max_color > 250.0f) { color = CRGB::White; }

    // Corrección de tinte (corrige el amarillento del sensor)
    color.g = (uint8_t)min(255, (int)(color.g * COLOR_CORRECTION_G));
    color.b = (uint8_t)min(255, (int)(color.b * COLOR_CORRECTION_B));

    // Umbral duro de negro
    if (color.r < BLACK_THRESHOLD && color.g < BLACK_THRESHOLD && color.b < BLACK_THRESHOLD) {
      color = CRGB::Black;
    }

    // Suavizado temporal entre frames
    leds[i] = blend(leds[i], color, SMOOTHING_FACTOR);
  }

  xSemaphoreGive(bufferMutex);
  FastLED.show();
}


// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  Serial.println("ESP32 Ambilight iniciando...");

  // ── LittleFS ──────────────────────────────────────────────────
  if (!LittleFS.begin(true)) {
    Serial.println("ERROR: LittleFS no pudo montarse.");
  } else {
    Serial.println("LittleFS montado.");
  }

  // ── Cámara ────────────────────────────────────────────────────
  camera_config_t config;
  config.ledc_channel  = LEDC_CHANNEL_0;
  config.ledc_timer    = LEDC_TIMER_0;
  config.pin_d0        = Y2_GPIO_NUM;
  config.pin_d1        = Y3_GPIO_NUM;
  config.pin_d2        = Y4_GPIO_NUM;
  config.pin_d3        = Y5_GPIO_NUM;
  config.pin_d4        = Y6_GPIO_NUM;
  config.pin_d5        = Y7_GPIO_NUM;
  config.pin_d6        = Y8_GPIO_NUM;
  config.pin_d7        = Y9_GPIO_NUM;
  config.pin_xclk      = XCLK_GPIO_NUM;
  config.pin_pclk      = PCLK_GPIO_NUM;
  config.pin_vsync     = VSYNC_GPIO_NUM;
  config.pin_href      = HREF_GPIO_NUM;
  config.pin_sccb_sda  = SIOD_GPIO_NUM;
  config.pin_sccb_scl  = SIOC_GPIO_NUM;
  config.pin_pwdn      = PWDN_GPIO_NUM;
  config.pin_reset     = RESET_GPIO_NUM;
  config.xclk_freq_hz  = 20000000;
  config.pixel_format  = PIXFORMAT_JPEG;
  config.frame_size    = FRAMESIZE_QQVGA;
  config.fb_location   = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality  = 16;
  config.fb_count      = 2;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return;
  }
  Serial.println("Cámara inicializada.");

  // Ajustes del sensor OV5640
  sensor_t* s = esp_camera_sensor_get();
  s->set_awb_gain(s, 1);
  s->set_reg(s, 0x3406, 1, 1);
  s->set_whitebal(s, 1);
  s->set_reg(s, 0x3400, 0xFFF, 1365);  // R gain
  s->set_reg(s, 0x3402, 0xFFF,  975);  // G gain
  s->set_reg(s, 0x3404, 0xFFF,  950);  // B gain
  s->set_quality(s, 14);
  s->set_saturation(s, 4);
  s->set_contrast(s, -1);
  s->set_brightness(s, -1);
  s->set_raw_gma(s, 1);
  s->set_vflip(s, 1);
  s->set_dcw(s, 1);
  s->set_aec2(s, 1);
  s->set_exposure_ctrl(s, 0);
  s->set_ae_level(s, 0);
  s->set_aec_value(s, 884);
  s->set_hmirror(s, 0);

  // ── Buffers ───────────────────────────────────────────────────
  rgb_buf = (uint8_t*)ps_malloc(IMAGE_WIDTH * IMAGE_HEIGHT * 3);
  if (!rgb_buf) {
    Serial.println("ERROR: No se puede reservar rgb_buf en PSRAM.");
    while (1) delay(1000);
  }

  bufferMutex = xSemaphoreCreateMutex();
  if (!bufferMutex) {
    Serial.println("ERROR: No se pudo crear el Mutex.");
    while (1) delay(1000);
  }

  // ── Tarea de cámara en Core 0 ──────────────────────────────────
  xTaskCreatePinnedToCore(cameraTask, "Camera Task", 8192, NULL, 2, &cameraTaskHandle, 0);
  Serial.println("Tarea de cámara iniciada en Core 0.");

  // ── Calibración ───────────────────────────────────────────────
  loadCalibrationFromFS();   // carga desde JSON (o usa defaults si no existe)
  recalcTvBounds();          // actualiza tv_min_y / tv_max_y
  generateLUT();             // construye el LUT con los puntos cargados

  // ── FastLED ───────────────────────────────────────────────────
  FastLED.addLeds<LED_TYPE, LED_PIN, CRGB_ORDER>(leds, LED_COUNT);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear();
  FastLED.show();

  // ── WiFi ──────────────────────────────────────────────────────
  WiFi.begin(ssid, password);
  Serial.print("Conectando WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.printf("\nWiFi conectado — IP: %s\n", WiFi.localIP().toString().c_str());

  // ── Servidor web ──────────────────────────────────────────────
  startCameraServer();
  Serial.println("Servidor web iniciado.");

  // ── OTA ───────────────────────────────────────────────────────
  ArduinoOTA.setHostname("ambilight-tv");
  ArduinoOTA.onStart([]() {
    ota_is_running = true;
    Serial.println("OTA: inicio de actualización.");
  });
  ArduinoOTA.onEnd([]() {
    ota_is_running = false;
    Serial.println("\nOTA: finalizado.");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("OTA: %u%%\r", progress / (total / 100));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    ota_is_running = false;
    Serial.printf("OTA Error[%u]\n", error);
  });
  ArduinoOTA.begin();
  Serial.println("OTA listo.");
}


// ================================================================
//  LOOP PRINCIPAL (Core 1)
// ================================================================
/**
 * @brief Loop de Arduino que corre en el Core 1.
 *
 * ArduinoOTA.handle() debe llamarse regularmente para recibir actualizaciones
 * de firmware por WiFi. Cuando hay un OTA en curso suspende la cámara para
 * evitar interferencias.
 *
 * Cuando el stream MJPEG está activo (g_streaming=true), saltamos analizarImagen()
 * porque la cámara está entregando sus frames al stream HTTP y no hay frames
 * disponibles para el Ambilight. Intentar leer en ese momento produciría frames
 * corruptos o bloqueos.
 */
void loop() {
  ArduinoOTA.handle();

  if (!ota_is_running && !g_streaming) {
    vTaskResume(cameraTaskHandle);
    analizarImagen();
  } else {
    // OTA o stream activo: liberar la cámara y esperar
    vTaskSuspend(cameraTaskHandle);
    delay(10);
  }
}
