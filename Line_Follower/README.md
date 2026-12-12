# Seguidor de línea — Keil MDK-ARM

Robot seguidor de línea autónomo con STM32L432KC. Firmware V7 basado en reglas digitales para tres sensores infrarrojos individuales TCRT5000 y dos motores DC tipo TT, controlados mediante un puente H TB6612FNG. La lógica se ejecuta en el STM32, sin necesidad de una computadora durante el recorrido.

## Entorno y dependencias

- Windows, Keil MDK-ARM (µVision 5), compilador ARM Compiler 6 (ARMCLANG 6.24, versión de referencia utilizada; verificar en el proyecto definitivo).
- STM32CubeMX y paquete STM32CubeL4 usados para generar la configuración HAL.
- Device Family Pack para STM32L4 (STM32L4xx_DFP) y CMSIS según las dependencias del proyecto .uvprojx. Instalar mediante Pack Installer los paquetes requeridos por el proyecto.
- Programador ST-LINK integrado de la Nucleo y cable USB de datos.

Para reproducibilidad, consultar Help > About µVision, la selección de compilador en Options for Target y Pack Installer. Anotar las versiones exactas si difieren de las indicadas; la versión de CubeMX y de los paquetes no ha sido verificada en el proyecto local.

## Archivos del proyecto

Abrir el archivo `.uvprojx` dentro de `MDK-ARM/` (o en la carpeta en que se encuentre). Conservar `Core/Src/`, `Core/Inc/`, `Drivers/`, archivos de arranque, configuración del enlazador y `.ioc`. Si los archivos de código están en `Src/` e `Inc/`, respetar esa estructura.

En `main.c` verificar:

```c
#define MODO_BANCO 0
#define MONITOR_UART 0
```

Esta variante utiliza el depurador Watch para diagnóstico, sin monitor UART.

## Compilación

1. Abrir µVision y seleccionar Project > Open Project; elegir el `.uvprojx`.
2. Seleccionar el target del STM32L432KC. En Project > Options for Target comprobar dispositivo, compilador y ST-LINK como depurador (pestaña Debug).
3. Si faltan paquetes, instalarlos con Pack Installer. Mantener las rutas de inclusión y archivos HAL/CMSIS del proyecto generado.
4. Verificar que `tim.c` contiene `MX_TIM6_Init()` y `htim6`. En `stm32l4xx_it.c` debe existir una sola definición de `TIM6_DAC_IRQHandler()` que llama a `HAL_TIM_IRQHandler(&htim6)`. El callback `HAL_TIM_PeriodElapsedCallback()` está en `main.c`.
5. Pulsar **F7** (Build Target) o Project > Build Target. Revisar Build Output; continuar únicamente si no hay errores de compilación/enlace.

No regenerar CubeMX sin copia de seguridad del código final. Conservar la generación de archivos `.c/.h` separados por periférico y el manejador de TIM6.

## Programación de la placa

1. Apagar el interruptor general, desconectar la alimentación externa y mantener los motores desenergizados. Conectar la Nucleo al USB del computador.
2. Comprobar ST-LINK en Options for Target > Debug y la configuración de programación en Utilities/Flash Download; utilizar el algoritmo Flash correspondiente al STM32L432KC.
3. Pulsar **F8** (Flash > Download). Confirmar programación/verificación correctas en la salida del entorno.
4. Si es necesario, iniciar el firmware mediante reset de la placa o ejecutar Run desde la sesión de depuración. El reset no sustituye al pulsador de inicio.
5. Para pruebas en banco, abrir Debug > Start/Stop Debug Session (Ctrl+F5) y View > Watch Windows > Watch 1; añadir `patron`, `modo_calibracion`, `estado_prueba`, `pwm_izq`, `pwm_der`, `eventos_tim6`, `atrasos_control`, `boton_estable`, `recuperando`, `tiempo_perdida_ms` y `motivo_parada`. Ejecutar el programa. Usar actualización periódica del Watch cuando esté disponible. No detener el procesador en breakpoints con motores alimentados.

Valores esperados: `eventos_tim6` aumenta aproximadamente 100/s, `atrasos_control = 0`, `patron = 2` corresponde a 010, `estado_prueba = 2` corresponde a seguimiento. `motivo_parada = 7` indica inicio sin 010; `motivo_parada = 1` indica pérdida continua agotada.

## Hardware y configuración del firmware

| Elemento | Configuración |
| --- | --- |
| Placa | NUCLEO-L432KC / STM32L432KC |
| Reloj SYSCLK, HCLK, PCLK1 y PCLK2 | 80 MHz |
| Sensores | 3 TCRT5000 individuales; DO para control, AO para diagnóstico |
| PWM motor derecho (canal A) | TIM1_CH1, PA8 (D9) |
| PWM motor izquierdo (canal B) | TIM1_CH2, PA9 (D1) |
| TIM1 | PSC = 7, ARR = 999, PWM = 10 kHz |
| TIM6 | PSC = 7999, ARR = 99, período = 10 ms (100 Hz) |
| Pulsador | PA7 (A6), entrada pull-up, activo en bajo |
| LED de recuperación | PB3 (LD3/D13) |
| PWM base / mínimo / máximo | 28 % / 25 % / 60 % |
| Corrección suave | 9 puntos porcentuales |
| Recuperación | 35 % en rueda exterior, 0 % en interior; alternancia cada 1200 ms |
| Antirrebote / espera inicial / pérdida máxima | 30 ms / 2000 ms / 5000 ms |

La ISR de TIM6 registra eventos y atrasos. El bucle principal lee sensores, procesa el pulsador, decide el estado y actualiza los motores. La polaridad normalizada es 1 = negro y 0 = blanco. El inicio exige el patrón 010 al finalizar la espera inicial.

## Conexiones relevantes

| Señal | GPIO | Pin Nucleo |
| --- | --- | --- |
| Sensor izquierdo DO / AO | PA4 / PA0 | A3 / A0 |
| Sensor central DO / AO | PA5 / PA1 | A4 / A1 |
| Sensor derecho DO / AO | PA6 / PA3 | A5 / A2 |
| PWMA (motor derecho) | PA8 | D9 |
| PWMB (motor izquierdo) | PA9 | D1 |
| AIN1 / AIN2 | PA12 / PA11 | D2 / D10 |
| BIN1 / BIN2 | PB0 / PB1 | D3 / D6 |
| STBY | PB4 | D12 |
| Pulsador de inicio | PA7 | A6 |
| LED integrado | PB3 | D13 |

## Prueba autónoma

1. Apagar la alimentación y desconectar el USB antes de conectar la batería. Mantener las ruedas levantadas para la primera prueba.
2. Conectar la batería 2S al VIN y GND de la Nucleo mediante el interruptor general, según el montaje final. Verificar que VIN se mantiene dentro del intervalo admitido por el manual UM1956 (7–12 V). No conectar simultáneamente una fuente externa de 5 V al pin 5V. Mantener masa común y VCC lógico del puente a 3.3 V. La alimentación VM debe ser compatible con los motores de 6 V y su corriente de arranque; verificar el valor real y consultar el esquema eléctrico del montaje.
3. Encender el interruptor general: motores detenidos. Colocar el sensor central sobre negro y los laterales sobre blanco.
4. Presionar y soltar A6. Esperar 2 s: ambos motores reciben una orden de avance del 28 % cuando el patrón es 010.
5. Retirar la línea de los tres sensores: LED LD3 encendido y búsqueda activa. Recuperar la línea antes de 5 s: LED apagado y seguimiento reanudado.
6. Repetir la pérdida durante 5 s continuos: motores deshabilitados y LED apagado. Al devolver la línea, no debe reanudarse hasta una nueva pulsación.
7. Realizar una vuelta sin USB y sin intervención, con la batería fijada al chasis. Registrar tiempo, incidencias y resultado real. Apagar el interruptor general al finalizar.

## Fuentes y reproducibilidad

- STMicroelectronics: STM32CubeMX, biblioteca STM32CubeL4 HAL/CMSIS y manual de la Nucleo-32 UM1956.
- Toshiba: ficha técnica del TB6612FNG.
- Documentación técnica de los sensores TCRT5000 y de los módulos utilizados.
- Asistencia de ChatGPT para elaboración y revisión de firmware, depuración y documentación. Las adaptaciones corresponden a la asignación real de pines, polaridad, parámetros y pruebas del robot.

Conservar el archivo .ioc, el proyecto completo, las dependencias o sus versiones y el registro de pruebas junto con este README. Este archivo describe el procedimiento; no sustituye el esquema eléctrico ni el informe.
