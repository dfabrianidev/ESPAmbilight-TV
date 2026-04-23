"""
embed_html.py — PlatformIO extra_script (pre-build)

Este script corre automáticamente ANTES de compilar el firmware.
Lee data/index.html, lo comprime con gzip y genera src/index_html_gz.h,
que es un array de bytes C++ listo para ser incluido en el firmware.

Resultado: el HTML queda embebido en el .bin y se puede actualizar por OTA
sin necesidad de 'uploadfs' ni acceso físico al dispositivo.

¿Por qué gzip?
  El browser entiende gzip nativamente. El servidor envía los bytes
  comprimidos con el header 'Content-Encoding: gzip' y el browser los
  descomprime automáticamente. El archivo se reduce ~70% (27KB → ~8KB).

Nota sobre Import/env:
  Son variables especiales de SCons (el build system de PlatformIO).
  El linter de Python las marca como error porque no las conoce,
  pero en runtime PlatformIO las inyecta automáticamente. Es normal.
"""
import gzip
import os

# Importar el entorno de PlatformIO (variable inyectada por SCons en runtime)
Import("env")

# Rutas relativas a la raíz del proyecto
html_path = os.path.join(env.subst("$PROJECT_DIR"), "data", "index.html")
out_path  = os.path.join(env.subst("$PROJECT_DIR"), "src", "index_html_gz.h")

# Verificar que el HTML existe
if not os.path.exists(html_path):
    print(f"[embed_html] WARN: {html_path} no encontrado, saltando embed.")
else:
    # Leer el HTML
    with open(html_path, "rb") as f:
        raw = f.read()

    # Comprimir con gzip (nivel 9 = máxima compresión)
    compressed = gzip.compress(raw, compresslevel=9)

    raw_kb  = len(raw)  / 1024
    comp_kb = len(compressed) / 1024
    ratio   = (1 - len(compressed) / len(raw)) * 100
    print(f"[embed_html] {os.path.basename(html_path)}: {raw_kb:.1f}KB -> {comp_kb:.1f}KB gzip ({ratio:.0f}% reduccion)")

    # Generar el header C++
    with open(out_path, "w") as f:
        f.write("// AUTO-GENERADO por scripts/embed_html.py — NO EDITAR MANUALMENTE\n")
        f.write(f"// Fuente: data/index.html ({raw_kb:.1f}KB sin comprimir, {comp_kb:.1f}KB gzip)\n")
        f.write("#pragma once\n")
        f.write("#include <stdint.h>\n\n")
        f.write("// Array con el contenido del index.html comprimido en gzip\n")
        f.write("static const uint8_t index_html_gz[] = {\n  ")
        # Escribir los bytes en filas de 16 para que sea legible
        hex_bytes = [f"0x{b:02x}" for b in compressed]
        for i, h in enumerate(hex_bytes):
            f.write(h)
            if i < len(hex_bytes) - 1:
                f.write(", ")
                if (i + 1) % 16 == 0:
                    f.write("\n  ")
        f.write("\n};\n\n")
        f.write("// Tamaño del array en bytes\n")
        f.write(f"static const size_t index_html_gz_len = {len(compressed)};\n")

    print(f"[embed_html] Header generado: src/index_html_gz.h")
