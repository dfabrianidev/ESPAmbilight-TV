# Fase 2 — HTML embebido en el firmware (OTA-friendly)

## El problema
El `index.html` vive en LittleFS → solo actualizable por USB.
Para actualizarlo vía OTA necesita estar compilado dentro del `.bin`.

## La solución: extra_scripts en PlatformIO

PlatformIO permite correr scripts Python en el proceso de build.
En `platformio.ini` se agrega:

```ini
extra_scripts = pre:scripts/embed_html.py
```

## El script `scripts/embed_html.py`

```python
import gzip, os
Import("env")

def embed_html(source, target, env):
    html_path = "data/index.html"
    out_path  = "src/index_html_gz.h"

    with open(html_path, "rb") as f:
        raw = f.read()

    compressed = gzip.compress(raw, compresslevel=9)

    with open(out_path, "w") as f:
        f.write("#pragma once\n")
        f.write(f"// Auto-generado desde {html_path} — NO EDITAR\n")
        f.write(f"static const uint8_t index_html_gz[] = {{\n  ")
        f.write(", ".join(f"0x{b:02x}" for b in compressed))
        f.write(f"\n}};\n")
        f.write(f"static const size_t index_html_gz_len = {len(compressed)};\n")

env.AddPreAction("buildprog", embed_html)
```

## Cambio en app_httpd.cpp

Reemplazar el `index_handler`:
```cpp
#include "index_html_gz.h"  // auto-generado

static esp_err_t index_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    return httpd_resp_send(req, (const char*)index_html_gz, index_html_gz_len);
}
```

## Resultado
- Editar `data/index.html` → compilar → OTA → UI actualizada ✅
- Sin `uploadfs`, sin USB para UI ✅
- El HTML queda gzip dentro del `.bin` (igual que `camera_index.h` original)

## Tamaño aproximado
`index.html` actual ~27KB → gzip ~8KB → dentro del firmware de 1MB no es problema.
