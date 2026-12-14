# Plan: motor de físicas 3D + ray tracing en tiempo real (GTX 1650)

## Decisiones (de la entrevista)
| Tema | Decisión |
|---|---|
| Sistema | Windows 10/11 (también compila en Linux) |
| Ray tracing | Tiempo real en GPU vía **compute shader OpenGL 4.3** |
| Físicas | Esferas y cajas rígidas, interacción con mouse, escenas de demo |
| Código | Demo jugable + motor separado en módulos legibles |

## ¿Por qué compute shader y no RTX?
La GTX 1650 (Turing TU117) **no tiene RT cores**. El ray tracing por hardware
(DXR / `VK_KHR_ray_tracing`) no está garantizado en esa tarjeta. Un compute shader
OpenGL 4.3 funciona en cualquier GPU de los últimos ~10 años, incluida la tuya.
Hacemos el ray tracing "a mano": intersección rayo-esfera / rayo-caja + una BVH.

## Arquitectura
```
src/
  math/Math.h            Vec3, Quat, Mat3 (sin dependencias)
  physics/
    RigidBody.h          cuerpo rígido: masa, inercia, velocidad, forma
    Collision.h/.cpp     detección: esfera-esfera, esfera-caja, caja-caja (SAT + clipping), vs suelo
    World.h/.cpp         broadphase, solver de impulsos secuenciales, warm starting, sleeping, raycast
  render/
    GL.h/.cpp            cargador mínimo de funciones OpenGL (sin dependencias)
    Shaders.h            shaders GLSL embebidos en el .exe
    Bvh.h/.cpp           BVH construida en CPU cada frame sobre los objetos
    Renderer.h/.cpp      sube escena (SSBO), lanza compute shader, dibuja a pantalla
  app/
    Camera.h             cámara libre (WASD + mouse)
    Scenes.h/.cpp        escenas de demo
  main.cpp               ventana, input, bucle principal
```
Única dependencia externa: **GLFW** (ventana/input), descargada automáticamente por CMake.

## Motor de físicas
- Paso fijo 1/60 s con 4 sub-pasos → estable aunque baje el FPS.
- Integración semi-implícita de Euler; orientación con cuaterniones; tensor de inercia en espacio mundo.
- Colisiones: broadphase AABB + narrowphase por par de formas. Caja-caja con SAT (15 ejes) y
  recorte de cara (Sutherland–Hodgman) para obtener varios puntos de contacto.
- Solver de impulsos secuenciales (estilo Box2D/Bullet): normal + fricción de Coulomb (2 tangentes),
  restitución, corrección Baumgarte, **warm starting** con contactos persistentes.
- Sleeping: los cuerpos quietos "duermen" (sin temblor, menos CPU) y despiertan al ser golpeados.
- Raycast para seleccionar/agarrar objetos con el mouse.

## Ray tracer (GPU)
- 1 hilo por píxel (grupos de 8×8), escribe en una textura `rgba32f`.
- Rayo primario → BVH → objeto más cercano; sombra del sol; reflejos (metal), vidrio (refracción + Fresnel).
- Suelo infinito con cuadrícula, cielo con gradiente y sol.
- **Refinado progresivo**: con la escena quieta se acumulan frames (antialiasing, sombras suaves, metal rugoso).
- Escala de resolución ajustable (+/-) para ir rápido en la GTX 1650.
- En portátiles: se fuerza la GPU NVIDIA (`NvOptimusEnablement`).

## Controles (previstos)
WASD mover · Mouse mirar · Clic izq. disparar esfera · Clic der. (mantener) agarrar/soltar ·
Clic izq. mientras agarras = lanzar · 1–4 escenas · R reiniciar · P pausa · B esfera/caja ·
+/- calidad · Esc liberar mouse

## Accesibilidad / instalación
1. `EJECUTAR.bat` (doble clic): detecta/instala CMake y Visual Studio Build Tools con `winget`,
   compila y abre el programa.
2. Alternativa sin compilar: GitHub Actions compila el `.exe` de Windows en cada push → descargar y abrir.

## Verificación
- Compilar en Linux (GCC) y correr headless con Mesa (llvmpipe, OpenGL 4.5) bajo Xvfb:
  valida que los shaders compilan, la física es estable y genera capturas de pantalla.
- Pruebas de la física sin ventana (`--selftest`): torre de cajas se mantiene en pie, nada atraviesa el suelo.
