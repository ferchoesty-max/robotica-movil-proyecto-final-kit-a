# Compras de Electrónicos — `PROYECTOFINAL` (Kit A LaVIRIA)

> **Motivo:** El sensor ultrasónico izquierdo (`HC-SR04 · 1`) quedó en cortocircuito directo contra `+5 V` (`Echo` estaba conectado en el pin `V13` del Sensor Shield v5.0 y `Trig` en `S12`), provocando sobrecalentamiento severo y lecturas continuas `999.00`. Debe reemplazarse por un módulo nuevo antes de reanudar las pruebas en piso.

---

## 1. Componente exacto a comprar

| Concepto | Especificación exacta |
| :--- | :--- |
| **Nombre genérico / modelo** | **Sensor ultrasónico `HC-SR04` de 5 V (4 pines)** |
| **Código exacto en Steren (México)** | **`ARD-350`** — *Sensor ultrasónico* (equivalente `HC-SR04`, 5 Vcc, 40 kHz, 15°, rango 1.7–400 cm, 45 × 27 × 19 mm) |
| **Nombre en otras tiendas** *(AG Electrónica, UNIT Electronics, Mercado Libre, Amazon, electrónica local)* | **`Sensor ultrasónico HC-SR04 5V (4 pines: VCC, Trig, Echo, GND)`** |
| **Cantidad recomendada** | **1 pieza** *(o 2 piezas si desean tener 1 de repuesto para la entrega/presentación)* |
| **Opcional preventivo** | **4 cables Dupont hembra-hembra** (~20 cm) por si el conector anterior quedó flojo o dañado por calor |

### Qué evitar al comprar
- **NO** comprar versiones de **3.3 V solamente** (ej. `HC-SR04P` si se alimenta distinto o módulos incompatibles; el Sensor Shield v5.0 entrega `5 V` en la fila `V`).
- **NO** comprar otros formatos físicos o protocolos distintos (como `US-100` en modo serial, `JSN-SR04T` a prueba de agua con sonda, ni sensores de 3 o 5 pines), porque el conector usa 4 hilos (`VCC, Trig, Echo, GND`) y debe embonar en el soporte negro impreso en 3D del Kit A.

---

## 2. Conexión segura obligatoria en el Sensor Shield v5.0 (al instalar el reemplazo)

Con el robot **totalmente apagado (`O`) y desconectado del USB**, verificar cada cable uno por uno antes de encender:

| Pin en el nuevo `HC-SR04` izquierdo | Pin correcto en Sensor Shield v5.0 | Nota crítica |
| :--- | :---: | :--- |
| **`GND`** | **`G12`** (fila `G`, col `12`) | Tierra común |
| **`VCC`** | **`V12`** (fila `V`, col `12`) | Alimentación `+5 V` |
| **`Trig`** | **`S13`** (fila `S`, col `13`) | Señal de disparo (`D13`) |
| **`Echo`** | **`S12`** (fila `S`, col `12`) | Señal de retorno (`D12`) — **NUNCA** conectar en fila `V` (`V13` es `+5 V` directo) |

> Dejar **`V13` y `G13` libres** (en la columna `13` solo va `S13`).
