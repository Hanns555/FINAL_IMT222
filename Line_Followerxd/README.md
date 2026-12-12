# Seguidor de línea — PlatformIO

Robot seguidor de línea autónomo con STM32L432KC. Firmware V7 basado en reglas digitales para tres sensores infrarrojos individuales TCRT5000 y dos motores DC tipo TT, controlados mediante un puente H TB6612FNG. La lógica se ejecuta en el STM32, sin necesidad de una computadora durante el recorrido.

## Entorno y dependencias

- Windows, Visual Studio Code con la extensión PlatformIO IDE (PlatformIO Core).
- Plataforma `ststm32`, placa `nucleo_l432kc`, framework `stm32cube`.
- Toolchain ARM GCC, STM32CubeL4 HAL/CMSIS y herramientas ST-LINK gestionadas por PlatformIO.
- ST-LINK integrado, cable USB de datos y controlador USB correspondiente.

PlatformIO instala las dependencias declaradas al compilar por primera vez (requiere acceso a Internet si no están instaladas). Las versiones exactas de VS Code, PlatformIO Core y paquetes instalados no se han verificado en la computadora del grupo. Para registrarlas, ejecutar en la terminal del proyecto:

```sh
pio --version
pio pkg list -e nucleo_l432kc
```

Conservar la salida junto con el proyecto y las versiones reales para facilitar una reproducción posterior.

## Estructura del proyecto

```text
Line_Followerxd/
  platformio.ini
  src/
    main.c
    adc.c
    gpio.c
    tim.c
    stm32l4xx_it.c
    stm32l4xx_hal_msp.c
  include/
    main.h
    adc.h
    gpio.h
    tim.h
    stm32l4xx_it.h
    stm32l4xx_hal_conf.h
```

Conservar el `.ioc` de CubeMX junto al proyecto, aunque no se utiliza directamente durante la compilación de PlatformIO. PlatformIO aporta startup, sistema y biblioteca HAL; no copiar versiones duplicadas de Keil si provocan conflictos. Si existen otros archivos propios necesarios, conservarlos.

## Configuración de PlatformIO

Archivo `platformio.ini` utilizado como referencia del proyecto:

```ini
[env:nucleo_l432kc]
platform = ststm32
board = nucleo_l432kc
framework = stm32cube
upload_protocol = stlink
debug_tool = stlink
build_type = debug
monitor_speed = 115200
monitor_echo = yes
monitor_filters = time
board_build.stm32cube.custom_config_header = yes
```

En `src/main.c` verificar:

```c
#define MODO_BANCO 0
#define MONITOR_UART 1
```

En `include/stm32l4xx_hal_conf.h` verificar que `HAL_UART_MODULE_ENABLED` está habilitado (sin comentar), además de los módulos HAL necesarios para ADC, GPIO, TIM, RCC, PWR y CORTEX. USART2 se inicializa en `main.c`, con PA2 como TX y PA15 como RX. No necesita `usart.c` adicional. Con `MODO_BANCO = 0` la UART solo transmite diagnóstico; el arranque se realiza mediante el pulsador.

## Compilación y programación

1. Abrir VS Code, seleccionar File > Open Folder y abrir `Line_Followerxd` (la carpeta que contiene `platformio.ini`).
2. Abrir PlatformIO > Open Project Terminal. Limpiar y compilar:

```sh
pio run -t clean
pio run
```

3. Verificar que aparece `SUCCESS`. Antes de programar, apagar el interruptor general, desconectar alimentación externa y mantener los motores desenergizados. Conectar la Nucleo exclusivamente por USB.
4. Cargar el firmware:

```sh
pio run -t upload
```

5. Confirmar `SUCCESS`. Abrir el monitor serial:

```sh
pio device monitor
```

Si hay varios puertos, identificar el COM virtual ST-LINK con `pio device list` y especificarlo con `pio device monitor -p COMx` (reemplazar COMx por el real). Cerrar el monitor con Ctrl+C antes de desconectar.

## Diagnóstico serial

Comunicación USART2: 115200 baudios, 8 bits, sin paridad, un bit de parada. Envío nominal de datos cada 50 ms. Ejemplo ilustrativo de seguimiento:

```text
PAT:010 PWM_L:28 PWM_R:28 MODO:2 EST:2 FIN:0 EVT:1000 OV:0 LED:0 BTN:1
```

| Campo | Significado |
| --- | --- |
| PAT | Patrón izquierdo-central-derecho |
| PWM_L / PWM_R | Órdenes PWM en porcentaje, no RPM medidas |
| EST | 0 detenido, 1 espera, 2 seguimiento, 3 recuperación, 4 ambiguo |
| FIN | 0 sin fallo, 1 pérdida agotada, 7 inicio sin 010 |
| EVT / OV | Eventos TIM6 y atrasos detectados |
| LED / BTN | LED de recuperación (1 activo); pulsador (0 presionado, 1 liberado) |
| LOST | Tiempo de pérdida de línea en ms |

En seguimiento normal, `EVT` debe aumentar unas 100 unidades/s y `OV` permanecer en cero. Si no aparece texto, verificar `MONITOR_UART`, puerto COM y baudrate. Si falla la compilación por `HAL_UART_Init` o `UART_ADVFEATURE_NO_INIT`, revisar la habilitación de HAL UART y el encabezado personalizado. Si no arranca con `FIN:7`, comprobar el patrón 010 y la conexión DO central a PA5.

La versión de presentación debe conservar `MODO_BANCO = 0`. La opción `MODO_BANCO = 1` habilita comandos UART para ajustes y pruebas de banco; no es necesaria para el recorrido autónomo.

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
