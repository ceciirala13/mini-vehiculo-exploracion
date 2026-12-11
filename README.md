# mini-rover-lunar
Diseño prototipo de un mini rover lunar

## Vehículo

- **6 ruedas** en tres ejes. Delanteras y traseras: 60 mm. Centrales: 55 mm.
- **Dirección:** ruedas delanteras, con un servo en el centro del frente y una barra de dirección de tipo
  paralelogramo. Con la mecánica acoplada el servo solo llega a unos **20°**, así que el firmware completa el giro
  con un diferencial entre las ruedas traseras (asistencia de dirección).
- **Tracción:** dos motores DC de 12 V (reductora 1:45, encoder Hall de 11 PPR), uno por rueda trasera.
- **Ruedas centrales:** pasivas, con suspensión.

## Carpetas

| Carpeta | Contenido |
|---|---|
| `Hardware/` | PCBs en KiCad (placa de control y placa de potencia/drivers) y datasheets |
| `Mecanica/` | Plano del ensamble final y fotos de la prueba de dirección |
| `Software/Integrado Control WiFi/` | **Firmware actual** (una sola ESP32-S3: sensores, motores, cámara, Wi-Fi y GUI web). Ver su README |
| `Software/Integrado Control WiFi/docs/tareas_pendientes.ipynb` | Medidas que faltan, tareas pendientes y cálculos de la geometría de giro |
| `Software/Integrado *` (otros) | Versiones anteriores del firmware |
