/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    : main.c
  * @brief   : Seguidor de linea - Seguimiento PID digital - TIM6 generado por CubeMX, A6, LED LD3
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// 0: presentacion autonoma, solo pulsador inicia motores.
// 1: banco de pruebas USB, permite comandos seriales V4.
#define MODO_BANCO 0
#define MONITOR_UART 1  // 0: Keil sin UART; 1: PlatformIO con USART2
#define ANTIRREBOTE_MS 30U
#define ESPERA_INICIAL_MS 2000U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// ==================================================
// VARIABLES DE LOS MOTORES
// ==================================================

volatile float ordenA = 0.0f; // PWM firmado en porcentaje, canal derecho
volatile float ordenB = 0.0f; // PWM firmado en porcentaje, canal izquierdo

static int8_t sentidoA = 0;
static int8_t sentidoB = 0;

// 1: calibracion de sensores, motores deshabilitados
// 0: detenido (modo manual deshabilitado en esta prueba)
// 2: seguimiento digital (inicio desde Watch o USART2)
volatile uint8_t modo_calibracion = 1;

// ==================================================
// SENSORES DIGITALES
// ==================================================

// Lecturas electricas reales
volatile uint8_t raw_izq = 0;
volatile uint8_t raw_cen = 0;
volatile uint8_t raw_der = 0;

// Lecturas normalizadas: 1 negro, 0 blanco
volatile uint8_t izq = 0;
volatile uint8_t cen = 0;
volatile uint8_t der = 0;

// Polaridad digital comprobada de cada sensor
volatile uint8_t negro_izq = 1;
volatile uint8_t negro_cen = 1;
volatile uint8_t negro_der = 1;

// Combinacion de los tres sensores: 0 a 7
volatile uint8_t patron = 0;

// ==================================================
// SENSORES ANALOGICOS
// ==================================================

volatile uint16_t adc_izq = 0;
volatile uint16_t adc_cen = 0;
volatile uint16_t adc_der = 0;

// Voltajes aproximados de los sensores
volatile float volt_izq = 0.0f;
volatile float volt_cen = 0.0f;
volatile float volt_der = 0.0f;

// ==================================================
// VARIABLES DE DIAGNOSTICO
// ==================================================

volatile uint8_t adc_error = 0;
volatile uint32_t adc_codigo_error = 0;
volatile uint32_t muestras = 0;

// ==================================================
// CALIBRACION ANALOGICA (ROBOT MONTADO)
// ==================================================
volatile uint16_t blanco_izq = 400, negro_adc_izq = 2230;
volatile uint16_t blanco_cen = 202, negro_adc_cen = 2776;
volatile uint16_t blanco_der = 231, negro_adc_der = 2780;
volatile float norm_izq = 0.0f, norm_cen = 0.0f, norm_der = 0.0f;
volatile float suma_sensores = 0.0f;
volatile float error_posicion = 0.0f;
volatile float umbral_linea = 0.15f;
volatile uint8_t linea_perdida = 0, error_valido = 0;
volatile uint8_t calibracion_error = 0;

// ==================================================
// SEGUIMIENTO DIGITAL: PWM en puntos porcentuales
// ==================================================
volatile float pwm_base_izq = 28.0f, pwm_base_der = 28.0f;
// Ajustes aplicados solo en 010. Los valores se expresan en puntos porcentuales.
volatile float pwm_extra_recta = 4.0f;
// Positivo: reduce PWM izquierdo y aumenta PWM derecho.
volatile float trim_recta = 0.0f;
volatile float pwm_maximo = 60.0f;
volatile float pwm_izq = 0.0f, pwm_der = 0.0f;
// Ajustar a -1 si la orden positiva no mueve esa rueda hacia adelante.
// Cambiar solo con el robot detenido y modo_calibracion = 1.
volatile int8_t adelante_A = -1, adelante_B = -1;
// Parametros de ensayo (modificar con el robot detenido).
volatile uint32_t duracion_prueba_ms = 0U; // Recorrido continuo
volatile uint32_t limite_perdida_ms = 5000U; // Parar tras 5 s continuos en 000
// PID de linea. Error digital: -2 izquierda, 0 centro, +2 derecha.
volatile float pid_kp = 9.0f;
volatile float pid_ki = 0.0f;
volatile float pid_kd = 0.015f;
volatile float error_linea_pid = 0.0f, correccion_pid = 0.0f;
static float integral_pwm = 0.0f, derivada_filtrada = 0.0f, error_anterior_pid = 0.0f;
static uint8_t pid_activo = 0U;
static uint32_t ultimo_pid_ms = 0U;
volatile float pwm_busqueda = 35.0f;
volatile float diferencia_busqueda = 35.0f;
volatile float pwm_minimo = 25.0f;
volatile uint8_t canales_invertidos = 1; // Confirmado: B=izq, A=der
static uint8_t intercambio_activo = 0;
// 0: detenido, 1: espera, 2: seguimiento, 3: recuperacion, 4: ambiguo, 5: prueba rueda.
volatile uint8_t estado_prueba = 0;
// 0: sin fallo, 1: perdida agotada, 2: paro manual por UART, 4: parametro invalido,
// 5: modo invalido, 6: tiempo total cumplido, 7: inicio sin 010, 8: error UART.
volatile uint8_t motivo_parada = 0;
volatile uint32_t tiempo_prueba_ms = 0, tiempo_perdida_ms = 0;
volatile uint8_t recuperando = 0; // LED LD3, PB3
volatile int8_t ultimo_lado = 0; // -1 izquierda, +1 derecha, 0 desconocido
static uint8_t modo_anterior = 1, marcha_iniciada = 0;
static uint32_t inicio_espera = 0, inicio_marcha = 0, inicio_perdida = 0;
// TIM6: contador de eventos y deteccion de plazos incumplidos.
volatile uint32_t eventos_tim6 = 0;
volatile uint32_t atrasos_control = 0;
volatile uint8_t control_pendiente = 0;
volatile uint8_t control_ocupado = 0;
// Se exige una liberacion estable antes de aceptar el primer flanco.
static uint8_t boton_raw = 0, boton_estable = 0;
static uint32_t boton_cambio_ms = 0;
static uint32_t duracion_activa = 0U, perdida_activa = 5000U;
static int8_t signo_A = -1, signo_B = -1;

// USART2: puerto COM virtual ST-LINK, 115200 8N1.
// Buffer de transmision no bloqueante, atendido desde el bucle principal.
#if MONITOR_UART
static UART_HandleTypeDef huart2_monitor;
static uint32_t ultimo_envio = 0;
static char mensaje[320];
static uint16_t tx_longitud = 0, tx_indice = 0;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// PA7 (A6) y PB3 (LD3) configurados por MX_GPIO_Init().
// TIM6: PSC=7999, ARR=99, APB1=80 MHz, NVIC prioridad 2.
// MX_TIM6_Init() y HAL_TIM_Base_MspInit() se generan desde CubeMX.
static void iniciar_TIM6(void)
{
    __HAL_TIM_SET_COUNTER(&htim6, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    HAL_NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
        Error_Handler();
}

// stm32l4xx_it.c contiene TIM6_DAC_IRQHandler(), que llama a
// HAL_TIM_IRQHandler(&htim6). HAL invoca este callback en cada periodo.
// Solo registra eventos y atrasos; el control se realiza en main.
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        eventos_tim6++;
        if (control_pendiente || control_ocupado) atrasos_control++;
        control_pendiente = 1U;
    }
}

static uint8_t tomar_evento_control(void)
{
    // Seccion critica corta: no perder un evento entre lectura y borrado.
    uint32_t mascara = __get_PRIMASK();
    __disable_irq();
    uint8_t pendiente = control_pendiente;
    if (pendiente)
    {
        control_pendiente = 0U;
        control_ocupado = 1U;
    }
    __set_PRIMASK(mascara);
    return pendiente;
}

static void leer_pulsador(uint32_t ahora)
{
    uint8_t raw = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7) == GPIO_PIN_SET);
    if (raw != boton_raw)
    {
        boton_raw = raw;
        boton_cambio_ms = ahora;
    }
    if (raw != boton_estable &&
        (uint32_t)(ahora - boton_cambio_ms) >= ANTIRREBOTE_MS)
    {
        boton_estable = raw;
        if (raw == 0U && modo_calibracion == 1U)
            modo_calibracion = 2U;
    }
}


// ==================================================
// CONTROL DE MOTORES
// ==================================================

static float validar_pwm(float v, int8_t previo)
{
    if (!(v >= -100.0f && v <= 100.0f))
        return 0;

    if ((previo > 0 && v < 0) ||
        (previo < 0 && v > 0))
        return 0;

    return v;
}

static void motor(float v,
                  uint32_t canal,
                  GPIO_TypeDef *puerto,
                  uint16_t in1,
                  uint16_t in2)
{
    if (v == 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, canal, 0);

        HAL_GPIO_WritePin(puerto,
                          in1 | in2,
                          GPIO_PIN_SET);
        return;
    }

    HAL_GPIO_WritePin(puerto, in1,
        v > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(puerto, in2,
        v < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);

    const float magnitud = v > 0.0f ? v : -v;
    const uint32_t cuentas_periodo = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
    // Redondear al escribir el CCR, no antes en el comando porcentual.
    const uint32_t compare = (uint32_t)(magnitud * (float)cuentas_periodo / 100.0f + 0.5f);
    __HAL_TIM_SET_COMPARE(&htim1, canal, compare);
}

static void aplicar(void)
{
    const float a = ordenA;
    const float b = ordenB;

    const float va = validar_pwm(a, sentidoA);
    const float vb = validar_pwm(b, sentidoB);

    if (a != va)
        ordenA = 0;

    if (b != vb)
        ordenB = 0;

    if (!va && !vb)
    {
        HAL_GPIO_WritePin(GPIOB,
                          GPIO_PIN_4,
                          GPIO_PIN_RESET);
    }

    motor(va,
          TIM_CHANNEL_1,
          GPIOA,
          GPIO_PIN_12,
          GPIO_PIN_11);

    motor(vb,
          TIM_CHANNEL_2,
          GPIOB,
          GPIO_PIN_0,
          GPIO_PIN_1);

    if (va || vb)
    {
        HAL_GPIO_WritePin(GPIOB,
                          GPIO_PIN_4,
                          GPIO_PIN_SET);
    }

    sentidoA = (va > 0) - (va < 0);
    sentidoB = (vb > 0) - (vb < 0);
}

// ==================================================
// DESHABILITAR MOTORES
// ==================================================

static void reiniciar_pid(void)
{
    pid_activo = 0U;
    integral_pwm = derivada_filtrada = error_anterior_pid = 0.0f;
    error_linea_pid = correccion_pid = 0.0f;
}

static void detener_motores(void)
{
    reiniciar_pid();
    // STBY en nivel bajo
    HAL_GPIO_WritePin(GPIOB,
                      GPIO_PIN_4,
                      GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1,
                          TIM_CHANNEL_1, 0);

    __HAL_TIM_SET_COMPARE(&htim1,
                          TIM_CHANNEL_2, 0);

    ordenA = 0;
    ordenB = 0;

    sentidoA = 0;
    sentidoB = 0;
}

// ==================================================
// LECTURA DIGITAL DE LOS TCRT5000
// ==================================================

static void leer_digitales(void)
{
    // A3 = PA4: sensor izquierdo
    raw_izq = HAL_GPIO_ReadPin(GPIOA,
                               GPIO_PIN_4);

    // A4 = PA5: sensor central
    raw_cen = HAL_GPIO_ReadPin(GPIOA,
                               GPIO_PIN_5);

    // A5 = PA6: sensor derecho
    raw_der = HAL_GPIO_ReadPin(GPIOA,
                               GPIO_PIN_6);

    // Normalizacion: negro = 1, blanco = 0
    izq = (raw_izq == negro_izq);
    cen = (raw_cen == negro_cen);
    der = (raw_der == negro_der);

    // Construccion del patron binario
    patron = (izq << 2) |
             (cen << 1) |
              der;
}

// ==================================================
// LECTURA ANALOGICA DE LOS TCRT5000
// ==================================================

static void leer_analogicos(void)
{
    uint16_t datos[3];
    uint8_t i;

    adc_error = 0;
    adc_codigo_error = 0;

    // Iniciar secuencia de tres conversiones
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
        adc_error = 1;
        adc_codigo_error = HAL_ADC_GetError(&hadc1);

        HAL_ADC_Stop(&hadc1);
        return;
    }

    // Leer Rank 1, Rank 2 y Rank 3
    for (i = 0; i < 3; i++)
    {
        if (HAL_ADC_PollForConversion(&hadc1, 2)
            != HAL_OK)
        {
            adc_error = 2;
            adc_codigo_error =
                HAL_ADC_GetError(&hadc1);

            HAL_ADC_Stop(&hadc1);
            return;
        }

        datos[i] = (uint16_t)
                    HAL_ADC_GetValue(&hadc1);
    }

    // Finalizar las conversiones
    if (HAL_ADC_Stop(&hadc1) != HAL_OK)
    {
        adc_error = 3;
        adc_codigo_error =
            HAL_ADC_GetError(&hadc1);

        return;
    }

    // Rank 1: Channel 5, PA0, A0
    adc_izq = datos[0];

    // Rank 2: Channel 6, PA1, A1
    adc_cen = datos[1];

    // Rank 3: Channel 8, PA3, A2
    adc_der = datos[2];

    // Conversion aproximada a voltios
    // Suponiendo VREF = 3.3 V

    volt_izq = adc_izq * 3.3f / 4095.0f;
    volt_cen = adc_cen * 3.3f / 4095.0f;
    volt_der = adc_der * 3.3f / 4095.0f;

    muestras++;
}

// ==================================================
// LECTURA COMPLETA DE SENSORES
// ==================================================

static float limitar(float valor, float minimo, float maximo)
{
    if (valor < minimo) return minimo;
    if (valor > maximo) return maximo;
    return valor;
}

static float normalizar_adc(uint16_t adc, uint16_t blanco, uint16_t negro)
{
    // En estos tres sensores se verifico que negro > blanco.
    if (blanco > 4095U || negro > 4095U || negro <= blanco)
    {
        calibracion_error = 1;
        return 0.0f;
    }
    return limitar(((float)adc - (float)blanco) /
                   ((float)negro - (float)blanco), 0.0f, 1.0f);
}

static void calcular_error(void)
{
    error_valido = 0;
    calibracion_error = 0;
    linea_perdida = 0;

    if (adc_error != 0)
        return;

    norm_izq = normalizar_adc(adc_izq, blanco_izq, negro_adc_izq);
    norm_cen = normalizar_adc(adc_cen, blanco_cen, negro_adc_cen);
    norm_der = normalizar_adc(adc_der, blanco_der, negro_adc_der);
    suma_sensores = norm_izq + norm_cen + norm_der;

    if (calibracion_error || !(umbral_linea > 0.0f && umbral_linea <= 1.0f))
    {
        calibracion_error = 1;
        return;
    }

    // La perdida digital (000) tiene prioridad, incluso si AO detecta algo.
    if (patron == 0 || suma_sensores < umbral_linea)
    {
        linea_perdida = 1;
        return;
    }

    // Primera prueba en recta: no interpretar 101 y 111 como centrado.
    if (patron == 5 || patron == 7)
        return;

    error_posicion = (norm_der - norm_izq) / suma_sensores;
    error_valido = 1;
}

static void parar_prueba(uint8_t causa)
{
    detener_motores();
    pwm_izq = pwm_der = 0.0f;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
    motivo_parada = causa;
    estado_prueba = 0;
    recuperando = 0;
    marcha_iniciada = 0;
    modo_calibracion = 1;
    modo_anterior = 1;
}

static void ordenar_avance(float i, float d, float maximo)
{
    pwm_izq = limitar(i, 0.0f, maximo);
    pwm_der = limitar(d, 0.0f, maximo);
    // Signos corresponden a los canales fisicos A y B.
    float a = intercambio_activo ? pwm_der : pwm_izq;
    float b = intercambio_activo ? pwm_izq : pwm_der;
    ordenA = a * signo_A;
    ordenB = b * signo_B;
    aplicar();
}

static void avanzar_suave(float i, float d, float maximo)
{
    ordenar_avance(limitar(i, pwm_minimo, maximo),
                   limitar(d, pwm_minimo, maximo), maximo);
}

static void avanzar_pid(float e, float base_i, float base_d, float maximo, uint32_t ahora)
{
    const float dt = 0.010f; // Periodo nominal de TIM6, en segundos.
    const float limite_u = 22.0f; // Puntos porcentuales de PWM.
    if (!pid_activo || (uint32_t)(ahora - ultimo_pid_ms) > 30U)
    {
        reiniciar_pid();
        error_anterior_pid = e; // Sin pico D al entrar o retomar la linea.
        pid_activo = 1U;
    }
    ultimo_pid_ms = ahora;

    const float de = (e - error_anterior_pid) / dt;
    derivada_filtrada = 0.80f * derivada_filtrada + 0.20f * de;
    const float pd = pid_kp * e + pid_kd * derivada_filtrada;

    if (pid_ki == 0.0f) integral_pwm = 0.0f;
    const float candidato = limitar(integral_pwm + pid_ki * e * dt, -4.0f, 4.0f);
    const float u_candidato = pd + candidato;
    // Impedir que la integral crezca cuando empuja mas hacia un limite.
    const uint8_t satura_derecha = u_candidato > limite_u ||
                                  base_i + u_candidato > maximo ||
                                  base_d - u_candidato < pwm_minimo;
    const uint8_t satura_izquierda = u_candidato < -limite_u ||
                                    base_i + u_candidato < pwm_minimo ||
                                    base_d - u_candidato > maximo;
    if (!((e > 0.0f && satura_derecha) || (e < 0.0f && satura_izquierda)))
        integral_pwm = candidato;

    error_anterior_pid = e;
    error_linea_pid = e;
    correccion_pid = limitar(pd + integral_pwm, -limite_u, limite_u);
    avanzar_suave(base_i + correccion_pid, base_d - correccion_pid, maximo);
}

static void control_digital(uint32_t ahora)
{
    float bi = pwm_base_izq, bd = pwm_base_der;
    float maximo = pwm_maximo, b = pwm_busqueda;
    if (!(maximo >= 1.0f && maximo <= 60.0f &&
          bi >= 1.0f && bi <= maximo && bd >= 1.0f && bd <= maximo &&
          pid_kp >= 0.0f && pid_kp <= 12.0f &&
          pid_ki >= 0.0f && pid_ki <= 8.0f &&
          pid_kd >= 0.0f && pid_kd <= 0.2f &&
          b >= 1.0f && b <= maximo &&
          pwm_minimo >= 1.0f && pwm_minimo <= bi && pwm_minimo <= bd &&
          pwm_minimo <= b && diferencia_busqueda >= 1.0f &&
          diferencia_busqueda <= b) ||
        (signo_A != -1 && signo_A != 1) || (signo_B != -1 && signo_B != 1) ||
        perdida_activa == 0U || perdida_activa > 5000U)
    {
        parar_prueba(4); return;
    }

    if (!marcha_iniciada)
    {
        // Espera obligatoria sin bloquear el control.
        if ((uint32_t)(ahora - inicio_espera) < ESPERA_INICIAL_MS)
        {
            detener_motores();
            pwm_izq = pwm_der = 0.0f;
            estado_prueba = 1U;
            return;
        }
        // Comenzar el ensayo sobre la linea centrada, por seguridad.
        if (patron != 2U) { parar_prueba(7); return; }
        marcha_iniciada = 1;
        inicio_marcha = ahora;
    }
    tiempo_prueba_ms = (uint32_t)(ahora - inicio_marcha);
    if (duracion_activa != 0U && tiempo_prueba_ms >= duracion_activa)
    {
        parar_prueba(6); return;
    }

    if (patron == 0U)
    {
        reiniciar_pid();
        if (!recuperando) { inicio_perdida = ahora; recuperando = 1; }
        tiempo_perdida_ms = (uint32_t)(ahora - inicio_perdida);
        if (tiempo_perdida_ms >= perdida_activa) { parar_prueba(1); return; }
        estado_prueba = 3;
        // Buscar inmediatamente hacia el ultimo lado detectado.
        // Mantener el lado durante 1200 ms antes de alternar.
        // En recuperacion no aplicar el PWM minimo de avance normal:
        // B=35 y b=35 -> rueda interior a cero, exterior a 35%.
        int8_t lado = ultimo_lado < 0 ? -1 : 1;
        if ((tiempo_perdida_ms / 1200U) & 1U) lado = -lado;
        float interior = b - diferencia_busqueda;
        if (lado < 0) ordenar_avance(interior, b, maximo);
        else ordenar_avance(b, interior, maximo);
        return;
    }
    recuperando = 0;
    tiempo_perdida_ms = 0;
    estado_prueba = 2;
    static const int8_t error_por_patron[8] = {0, 2, 0, 1, -2, 0, -1, 0};
    if (patron == 5U || patron == 7U)
    {
        reiniciar_pid();
        if (patron == 5U)
        {
            estado_prueba = 4;
            ordenar_avance(0.0f, 0.0f, maximo);
        }
        else avanzar_suave(bi * 0.65f, bd * 0.65f, maximo);
        return;
    }
    if (patron >= 8U) { parar_prueba(4); return; }

    const float e = error_por_patron[patron];
    if (e != 0.0f) ultimo_lado = e > 0.0f ? 1 : -1;
    if (patron == 2U)
    {
        const float extra = limitar(pwm_extra_recta, 0.0f, 8.0f);
        const float trim = limitar(trim_recta, -3.0f, 3.0f);
        bi += extra - trim;
        bd += extra + trim;
    }
    avanzar_pid(e, bi, bd, maximo, ahora);
}

static void actualizar_control(uint32_t ahora)
{
    uint8_t modo = modo_calibracion;
    if (modo != modo_anterior)
    {
        detener_motores();
        pwm_izq = pwm_der = 0.0f;
        modo_anterior = modo;
        if (modo == 2U || modo == 3U || modo == 4U)
        {
            motivo_parada = 0;
            inicio_espera = ahora;
            marcha_iniciada = recuperando = 0;
            tiempo_prueba_ms = tiempo_perdida_ms = 0;
            ultimo_lado = 0;
            intercambio_activo = canales_invertidos != 0U;
            signo_A = adelante_A;
            signo_B = adelante_B;
            duracion_activa = duracion_prueba_ms;
            perdida_activa = limite_perdida_ms;
        }
    }
    if (modo == 0U || modo == 1U)
    {
        detener_motores();
        pwm_izq = pwm_der = 0.0f;
        marcha_iniciada = recuperando = 0;
        estado_prueba = 0;
    }
    else if (modo == 2U) control_digital(ahora);
    else if (modo == 3U || modo == 4U)
    {
        // Prueba individual de una rueda, un segundo, sin depender de sensores.
        if ((signo_A != 1 && signo_A != -1) || (signo_B != 1 && signo_B != -1))
        { parar_prueba(4); return; }
        tiempo_prueba_ms = ahora - inicio_espera;
        if (tiempo_prueba_ms >= 1000U) { parar_prueba(6); return; }
        estado_prueba = 5;
        ordenar_avance(modo == 3U ? 35.0f : 0.0f,
                       modo == 4U ? 35.0f : 0.0f, 35.0f);
    }
    else parar_prueba(5);
}

// ==================================================
// USART2 - MONITOR SERIAL PLATFORMIO
// ==================================================
#if MONITOR_UART
static void iniciar_USART2(void)
{
    GPIO_InitTypeDef gpio = {0};

    // USART2 toma PCLK1. No modificar los relojes de ADC ni TIM1.
    __HAL_RCC_USART2_CONFIG(RCC_USART2CLKSOURCE_PCLK1);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    // STM32L432KC: PA2 TX = AF7; PA15 RX = AF3.
    // PA3 se conserva como entrada ADC del sensor derecho.
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = GPIO_PIN_2;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_15;
    gpio.Pull = GPIO_PULLUP;
    gpio.Alternate = GPIO_AF3_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    huart2_monitor.Instance = USART2;
    huart2_monitor.Init.BaudRate = 115200;
    huart2_monitor.Init.WordLength = UART_WORDLENGTH_8B;
    huart2_monitor.Init.StopBits = UART_STOPBITS_1;
    huart2_monitor.Init.Parity = UART_PARITY_NONE;
#if MODO_BANCO
    huart2_monitor.Init.Mode = UART_MODE_TX_RX;
#else
    huart2_monitor.Init.Mode = UART_MODE_TX;
#endif
    huart2_monitor.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2_monitor.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2_monitor.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2_monitor.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart2_monitor) != HAL_OK)
        Error_Handler();
}

#if MODO_BANCO
static void comando_serial(uint8_t c)
{
    switch (c)
    {
        case '0': parar_prueba(2); break;
        case '1': if (modo_calibracion == 1U) modo_calibracion = 2U; break;
        // Solo una rueda, con el robot levantado. Mayusculas.
        case 'L': if (modo_calibracion == 1U) modo_calibracion = 3U; break;
        case 'R': if (modo_calibracion == 1U) modo_calibracion = 4U; break;
        case 'x': if (modo_calibracion == 1U) canales_invertidos ^= 1U; break;
        case 't':
            if (modo_calibracion == 1U)
            {
                duracion_prueba_ms = 0U;
                limite_perdida_ms = 5000U;
            }
            break;
        // Ajustes pequenos y limitados, incluso durante seguimiento.
        case '+':
            pwm_base_izq = limitar(pwm_base_izq+1, pwm_minimo, 45);
            pwm_base_der = limitar(pwm_base_der+1, pwm_minimo, 45); break;
        case '-':
            pwm_base_izq = limitar(pwm_base_izq-1, pwm_minimo, 45);
            pwm_base_der = limitar(pwm_base_der-1, pwm_minimo, 45); break;
        case 'q': pwm_base_izq = limitar(pwm_base_izq+1, pwm_minimo, 45); break;
        case 'a': pwm_base_izq = limitar(pwm_base_izq-1, pwm_minimo, 45); break;
        case 'w': pwm_base_der = limitar(pwm_base_der+1, pwm_minimo, 45); break;
        case 's': pwm_base_der = limitar(pwm_base_der-1, pwm_minimo, 45); break;
        case 'e': pid_kp = limitar(pid_kp+1.0f, 0.0f, 12.0f); break;
        case 'd': pid_kp = limitar(pid_kp-1.0f, 0.0f, 12.0f); break;
        case 'r': diferencia_busqueda = limitar(diferencia_busqueda+1, 1, pwm_busqueda); break;
        case 'f': diferencia_busqueda = limitar(diferencia_busqueda-1, 1, pwm_busqueda); break;
        default: break; // CR/LF y caracteres no reconocidos.
    }
}

#endif

static void monitor_serial(void)
{
#if MODO_BANCO
    uint32_t flags = USART2->ISR;
    if (flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE))
    {
        if (flags & USART_ISR_RXNE) (void)USART2->RDR;
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF |
                      USART_ICR_NCF | USART_ICR_PECF;
        if (modo_calibracion != 1U) parar_prueba(8);
    }
    else if (flags & USART_ISR_RXNE)
        comando_serial((uint8_t)USART2->RDR);
#endif

    uint32_t ahora = HAL_GetTick();
    if ((uint32_t)(ahora - ultimo_envio) >= 50U &&
        tx_indice >= tx_longitud)
    {
        ultimo_envio = ahora;
        // Mostrar PWM logico izquierdo/derecho, no RPM medidas.
        // E1000 es el error analogico multiplicado por 1000; EV indica validez.
        int n = snprintf(mensaje, sizeof(mensaje),
            "T:%lu PAT:%u%u%u PWM_L:%d PWM_R:%d "
            "MODO:%u EST:%u FIN:%u RUN:%lu LOST:%lu "
            "ADC:%u,%u,%u E1000:%d EV:%u "
            "BASE:%d,%d C:%d B:%d SW:%u SIDE:%d MAXT:%lu MAXLOST:%lu EVT:%lu OV:%lu LED:%u BTN:%u ELINE:%d U10:%d\r\n",
            (unsigned long)ahora,
            (unsigned int)izq, (unsigned int)cen, (unsigned int)der,
            (int)(pwm_izq + 0.5f),
            (int)(pwm_der + 0.5f),
            (unsigned int)modo_calibracion,
            (unsigned int)estado_prueba,
            (unsigned int)motivo_parada,
            (unsigned long)tiempo_prueba_ms,
            (unsigned long)tiempo_perdida_ms,
            (unsigned int)adc_izq, (unsigned int)adc_cen,
            (unsigned int)adc_der,
            error_valido ? (int)(error_posicion * 1000.0f) : 0,
            (unsigned int)error_valido,
            (int)pwm_base_izq, (int)pwm_base_der,
            (int)pid_kp, (int)diferencia_busqueda,
            (unsigned int)canales_invertidos, (int)ultimo_lado,
            (unsigned long)duracion_prueba_ms,
            (unsigned long)limite_perdida_ms,
            (unsigned long)eventos_tim6,
            (unsigned long)atrasos_control,
            (unsigned int)(estado_prueba == 3U),
            (unsigned int)boton_estable,
            (int)error_linea_pid, (int)(10.0f * correccion_pid));
        tx_indice = 0;
        tx_longitud = (n > 0 && n < (int)sizeof(mensaje)) ? (uint16_t)n : 0U;
    }

    // Enviar solo cuando el hardware puede recibir otro byte.
    if (tx_indice < tx_longitud && (USART2->ISR & USART_ISR_TXE))
        USART2->TDR = (uint8_t)mensaje[tx_indice++];
}

#endif // MONITOR_UART

/* USER CODE END 0 */

// ==================================================
// PROGRAMA PRINCIPAL
// ==================================================

int main(void)
{
    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_ADC1_Init();
    MX_TIM6_Init();

    /* USER CODE BEGIN 2 */

    // Mantener los motores deshabilitados
    detener_motores();

    // Calibracion interna del ADC
    if (HAL_ADCEx_Calibration_Start(
            &hadc1, ADC_SINGLE_ENDED) != HAL_OK)
    {
        adc_error = 4;
        adc_codigo_error =
            HAL_ADC_GetError(&hadc1);

        Error_Handler();
    }

    // Iniciar los PWM
    if (HAL_TIM_PWM_Start(&htim1,
                          TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim1,
                          TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }

    detener_motores();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
#if MONITOR_UART
    iniciar_USART2();
#endif
    iniciar_TIM6();

    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */

    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */

        // Paro manual prioritario. Los sensores analogicos son diagnostico.
        if (modo_calibracion == 0U || modo_calibracion == 1U) detener_motores();
        // TIM6 marca cada evento; SysTick solo mide tiempos transcurridos.
        if (tomar_evento_control())
        {
            uint32_t ahora = HAL_GetTick();
            leer_digitales();
            leer_pulsador(ahora);
            actualizar_control(ahora);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3,
                estado_prueba == 3U ? GPIO_PIN_SET : GPIO_PIN_RESET);
            leer_analogicos();
            calcular_error();
            control_ocupado = 0U;
        }
        #if MONITOR_UART
        monitor_serial();
        #endif
    }

    /* USER CODE END 3 */
}

// ==================================================
// CONFIGURACION DEL RELOJ
// ==================================================

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    if (HAL_PWREx_ControlVoltageScaling(
            PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_MSI;

    RCC_OscInitStruct.MSIState = RCC_MSI_ON;

    RCC_OscInitStruct.MSICalibrationValue = 0;

    RCC_OscInitStruct.MSIClockRange =
        RCC_MSIRANGE_6;

    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;

    RCC_OscInitStruct.PLL.PLLSource =
        RCC_PLLSOURCE_MSI;

    RCC_OscInitStruct.PLL.PLLM = 1;
    RCC_OscInitStruct.PLL.PLLN = 40;

    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct)
        != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource =
        RCC_SYSCLKSOURCE_PLLCLK;

    RCC_ClkInitStruct.AHBCLKDivider =
        RCC_SYSCLK_DIV1;

    RCC_ClkInitStruct.APB1CLKDivider =
        RCC_HCLK_DIV1;

    RCC_ClkInitStruct.APB2CLKDivider =
        RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

// ==================================================
// MANEJO DE ERRORES
// ==================================================

void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */

    // Deshabilitar el puente H si GPIOB ya tiene reloj
    if (__HAL_RCC_GPIOB_IS_CLK_ENABLED())
    {
        HAL_GPIO_WritePin(GPIOB,
                          GPIO_PIN_4 | GPIO_PIN_3,
                          GPIO_PIN_RESET);
    }

    __disable_irq();

    while (1)
    {
    }

    /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */

    /* USER CODE END 6 */
}

#endif /* USE_FULL_ASSERT */
