---
name: guardar_memoria
description: Skill para leer el contexto actual de PROYECTOFINAL y generar un resumen compacto en PROYECTOFINAL/_agents/memoria_contexto.md. Úsala proactivamente tras completar un hito o cuando la sesión haya sido larga, ahorrando tokens en chats futuros.
---

# Guardar Memoria (PROYECTOFINAL)

Extraer la memoria de la conversación actual sobre `PROYECTOFINAL` y guardarla como un resumen ultra-compacto en viñetas, imitando una arquitectura de "Memoria Híbrida" (similar a MemGPT/Letta).

## Proceso

### 1. Pre-check: Memoria previa

Antes de generar nada, verifica si ya existe el archivo `PROYECTOFINAL/_agents/memoria_contexto.md` (ruta relativa al workspace de Robótica Móvil, o `_agents/memoria_contexto.md` si el workspace activo es directamente `PROYECTOFINAL`).

- **Si existe**: léelo primero. Su sección `[Archival Memory]` es contexto acumulado de sesiones anteriores. No lo descartes — fusiónalo con los datos nuevos de esta conversación. Elimina duplicados y entradas obsoletas (cosas que ya se resolvieron o cambiaron).
- **Si no existe**: procede normalmente.

### 2. Análisis de contexto

Revisa toda la conversación actual, desde el primer mensaje hasta el último.

### 3. Generación del resumen

Crea el reporte usando **ÚNICAMENTE viñetas** (bullet points). El reporte debe seguir esta estructura exacta:

#### Encabezado obligatorio

```markdown
# Memoria de Contexto
- **Proyecto**: [nombre del proyecto]
- **Workspace**: [ruta de PROYECTOFINAL o workspace activo]
- **Guardado**: [fecha y hora en formato YYYY-MM-DD HH:MM]
```

#### Secciones de memoria

- **[Core Memory] (Memoria Base)**: (1-3 viñetas) Hechos clave sobre el usuario, reglas que haya pedido seguir, hardware fijo del robot Kit A y el objetivo general/estado de la tarea actual. Lo que NUNCA se debe olvidar.
- **[Conversational Memory] (Ventana Activa)**: (1-3 viñetas) Resumen exacto y directo de los últimos 3 a 5 mensajes o hitos recién ejecutados. ¿De qué estuvimos hablando recientemente?
- **[Pending Tasks] (Roadmap / Siguientes pasos)**: (1-5 viñetas) Tareas explícitas y exactas que quedaron pendientes para ser realizadas en la próxima sesión. Debe estar separado para que el próximo agente sepa exactamente por dónde empezar.
- **[Archival Memory] (Registro Histórico Comprimido)**: Archivos creados/modificados, pruebas USB/hardware ejecutadas, decisiones técnicas tomadas, herramientas configuradas. **REGLA DE COMPRESIÓN:** Si esta sección supera las 15-20 viñetas, debes agrupar y resumir obligatoriamente los eventos más antiguos o triviales en viñetas más generales para evitar el crecimiento infinito.

### 4. Reglas de exclusión

Para mantener el archivo compacto, **NO incluir**:

- Bloques de código completos (solo nombrar el archivo y qué se hizo)
- Conversaciones literales ni citas textuales
- Explicaciones largas ni justificaciones
- Pasos intermedios que no cambiaron el resultado final
- Información redundante que ya esté en otra sección

Solo datos accionables. Si una viñeta necesita más de 2 líneas, es demasiado larga.

### 5. Guardado

Guardar siempre en `_agents/memoria_contexto.md` (si el workspace abierto es directamente `PROYECTOFINAL/`) o en `PROYECTOFINAL/_agents/memoria_contexto.md` (si se abrió desde la carpeta padre de la materia), a menos que el usuario indique otra ruta.

### 6. Confirmación

Responder brevemente que la memoria fue guardada e indicar la ruta del archivo.
