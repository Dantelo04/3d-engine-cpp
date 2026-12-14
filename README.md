# Motor de Físicas 3D + Ray Tracing en tiempo real (C++)

Motor de físicas de cuerpos rígidos (esferas y cajas) con **ray tracing en tiempo real en la GPU**,
pensado para funcionar en una **GTX 1650** (o cualquier GPU con OpenGL 4.3).

![Capturas de las 4 escenas](docs/capturas.jpg)

## ▶ Cómo correrlo en Windows (lo fácil)

1. Descarga el proyecto: botón verde **Code → Download ZIP** en GitHub.
2. **Descomprímelo**: clic derecho sobre el ZIP → **Extraer todo...** → Extraer.
   ⚠ No lo abras directamente desde dentro del ZIP: Windows solo copia el `.bat` y faltarían los demás archivos.
3. Entra a la carpeta extraída y haz **doble clic en `EJECUTAR.bat`**.
4. Listo. La primera vez:
   - Si no tienes **CMake** o el **compilador de C++ de Microsoft**, el script los instala solo con `winget`
     (acepta el aviso de permisos de Windows). El compilador pesa ~3 GB y tarda 10–20 minutos **una única vez**.
   - Después compila el programa (1–2 minutos) y lo abre.
   - Las siguientes veces abre en segundos.

> **Alternativa sin compilar nada:** en GitHub ve a la pestaña **Actions → "Compilar para Windows"** →
> la ejecución más reciente → sección **Artifacts** → descarga **MotorFisicasRT-Windows**,
> descomprime y abre `MotorFisicasRT.exe`.

### Si algo falla
| Problema | Solución |
|---|---|
| "No se pudo crear una ventana con OpenGL 4.3" | Actualiza el driver NVIDIA (nvidia.com/drivers o GeForce Experience). |
| La consola dice `AVISO: no se esta usando la NVIDIA` (portátiles) | Panel de control de NVIDIA → Administrar configuración 3D → Configuración de programa → agrega `MotorFisicasRT.exe` → "Procesador NVIDIA de alto rendimiento". |
| Va lento | Pulsa `-` para bajar la resolución del ray tracing, o `G` para menos rebotes de luz. |
| No hay `winget` | Instala "Instalador de aplicaciones" (App Installer) desde Microsoft Store, o instala a mano [CMake](https://cmake.org/download/) y [Build Tools para Visual Studio 2022](https://visualstudio.microsoft.com/es/downloads/) con "Desarrollo para el escritorio con C++". |

## 🎮 Controles

| Tecla / botón | Acción |
|---|---|
| Mouse | Mirar alrededor |
| `W` `A` `S` `D` | Moverse · `E`/`Espacio` subir · `Q`/`Ctrl` bajar · `Shift` rápido |
| **Clic izquierdo** | Disparar una esfera/caja (o **lanzar** lo que tienes agarrado) |
| **Clic derecho (mantener)** | **Agarrar** el objeto bajo la mira; suéltalo para dejarlo caer |
| Rueda del mouse | Acercar / alejar el objeto agarrado |
| `B` | Alternar proyectil: esfera / caja |
| `1` `2` `3` `4` | Escenas: Torre y pirámide · Dominós · Lluvia de pelotas · Galería de materiales |
| `R` | Reiniciar escena |
| `P` | Pausar / reanudar la física |
| `+` / `-` | Calidad (resolución del ray tracing, 25%–100%) |
| `G` | Rebotes de luz (1–6) |
| `V` | V-Sync on/off |
| `F12` | Guardar captura (`.bmp`) |
| `Esc` | Liberar / capturar el mouse |
| `H` | Mostrar la ayuda en la consola |

**Truco:** deja la cámara quieta y la imagen se **refina sola** (antialiasing, sombras suaves, metal rugoso).
El título de la ventana muestra FPS, cuerpos activos y calidad.

## ⚙ ¿Cómo funciona?

### Ray tracing compatible con GTX 1650
La GTX 1650 **no tiene RT cores**, así que no dependemos de RTX/DXR. El ray tracing lo hace un
**compute shader de OpenGL 4.3** (`src/render/Shaders.h`): un hilo por píxel lanza un rayo, recorre una
**BVH** (árbol de cajas envolventes que se reconstruye cada frame en la CPU) y calcula:
- sombras del sol (rayos de sombra), suaves al refinar;
- reflejos (metal, con rugosidad) y barniz con efecto Fresnel en todos los objetos;
- vidrio con refracción (ley de Snell) y reflexión interna total;
- acumulación progresiva cuando nada se mueve; tonemapping ACES.

### Motor de físicas (`src/physics/`)
- **Cuerpos rígidos** con masa, tensor de inercia, cuaterniones para la orientación.
- **Colisiones**: broadphase *sweep-and-prune* + esfera-esfera, esfera-caja, **caja-caja con SAT de 15 ejes**
  y recorte de caras (varios puntos de contacto), y suelo.
- **Solver de impulsos secuenciales** (estilo Box2D/Bullet): fricción de Coulomb, rebote, corrección de
  penetración con relajación, **warm starting** con contactos persistentes, 4 sub-pasos a 60 Hz.
- **Sleeping**: los cuerpos quietos se duermen (cero temblor, menos CPU) y despiertan al ser golpeados.
- **Agarre con el mouse**: resorte críticamente amortiguado sobre el punto agarrado.

```
src/
  math/Math.h              vectores, cuaterniones, matrices
  physics/RigidBody.h      cuerpo rígido
  physics/Collision.*      detección de colisiones y raycast
  physics/World.*          simulación, solver, sleeping, agarre
  render/GL.*              cargador mínimo de OpenGL (sin dependencias)
  render/Bvh.*             BVH para el ray tracer
  render/Shaders.h         shaders GLSL (ray tracer + pantalla)
  render/Renderer.*        sube la escena a la GPU y dibuja
  app/Scenes.*             escenas de demo
  app/Camera.h             cámara
  main.cpp                 ventana, controles, bucle principal
tests/physics_selftest.cpp pruebas automáticas de la física
```

La única dependencia externa es **GLFW** (ventanas y teclado/mouse), que CMake descarga solo.

## Otras formas de compilar

**Windows manual** (con CMake y Visual Studio ya instalados):
```bat
cmake -S . -B build -A x64
cmake --build build --config Release
build\Release\MotorFisicasRT.exe
```

**Linux**:
```bash
sudo apt install build-essential cmake libglfw3-dev
./build.sh
```

**Pruebas de la física** (sin ventana): `build\Release\physics_selftest.exe` (Windows) o `./build/physics_selftest`.

**Opciones de línea de comandos**: `--scene 1..4`, `--width W --height H`, `--scale 0.5`
y `--screenshot archivo.bmp --frames N --accum M` (simula N frames, acumula M y guarda una captura).
