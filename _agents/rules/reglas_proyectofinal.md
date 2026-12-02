---
description: Reglas y bootstrap obligatorio para PROYECTOFINAL (Robotica Movil - Kit A LaVIRIA)
globs: "**/*"
---
# Reglas Locales de PROYECTOFINAL (Robótica Móvil - UGTO)

## Directrices Obligatorias de Arranque y Trabajo

1. **Lectura Obligatoria al Iniciar Sesión**: Al abrir cualquier conversación nueva sobre `PROYECTOFINAL`, es **obligatorio** leer primero `PROYECTOFINAL/INDICE.md` y `PROYECTOFINAL/_agents/memoria_contexto.md` antes de proponer o ejecutar cambios.
2. **Fuente Única de Verdad de Hardware**: Antes de escribir, modificar o cargar firmware, o de revisar el cableado del robot, consultar `PROYECTOFINAL/docs/HARDWARE_Y_CONEXIONES.md`. No asumir pines ni polaridades sin contrastarlos con ese documento.
3. **Persistencia de Memoria**: Al concluir un hito técnico, prueba sobre el hardware o sesión extensa, ejecutar la skill local `PROYECTOFINAL/_agents/skills/guardar_memoria/SKILL.md` para actualizar `PROYECTOFINAL/_agents/memoria_contexto.md`.
4. **Portabilidad en Computadoras del Equipo**:
   - El puerto `COM5`, las rutas de usuario `ferch` y el entorno ya verificado documentados en este proyecto corresponden únicamente a la **computadora de Fernando (`ferch`)**.
   - Si esta carpeta se abre en la computadora de otro integrante del equipo, el agente debe seguir primero la subsección **7.1 Setup rápido para otras computadoras del equipo** en `docs/HARDWARE_Y_CONEXIONES.md` para verificar/instalar driver CH340, `arduino-cli`, core `arduino:avr`, `pyserial` y detectar el puerto serie real de esa máquina.
5. **Coherencia con Reglas Globales de la Materia** *(aplica cuando se trabaja dentro de la carpeta completa de la materia de Fernando)*: Respetar en todo momento `_agents/rules/reglas_materia.md`:
   - Nunca modificar la carpeta `Webots/` original de clase.
   - Aplicar la skill `humanizador` (`_agents/skills/humanizador/scripts/revisar_texto.py`) en reportes o redacciones personales de Fernando Tolentino.
   - En documentos LaTeX compilados con `pdflatex`, eliminar inmediatamente todos los archivos auxiliares/temporales (`.aux`, `.log`, `.out`, `.synctex.gz`, `.toc`, etc.).
6. **Integridad Técnica y Alcance**:
   - No inventar ni asumir medidas físicas no verificadas; mantenerlas etiquetadas como `[Pendiente medir físicamente]` hasta medirlas en el robot real.
   - No inventar requerimientos finales no confirmados con el profesor Dr. Juan Pablo I. Ramírez Paredes.
   - No eliminar ni renombrar las fotografías ni el esquemático originales de `PROYECTOFINAL/`.
