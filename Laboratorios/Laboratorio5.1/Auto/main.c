
/* 
 *	 Reparto de timers (sin conflictos):
 *   Timer0 : CTC, tick de 1 ms (tambien base de 4 us para medir el eco).
 *   Timer1 : Fast PWM modo 14, 50 Hz, servo SG90 de la pinza en OC1A (PB1).
 *   Timer2 : Fast PWM, ~976 Hz, ENA en OC2A (PB3) y ENB en OC2B (PD3).
 *
 * Pines:
 *   L298N : IN1=PB0(D8)  IN2=PB2(D10)  IN3=PB4(D12)  IN4=PB5(D13)
 *           ENA=PB3(D11) ENB=PD3(D3)
 *   Servo : PB1 (D9)          HC-05 : PD0 (RX), PD1 (TX)
 *   HC-SR04: TRIG=PD4(D4)  ECHO=PD2(D2 / INT0)
 *   Bateria: PC0 (A0 / ADC0) mediante divisor resistivo
 *
 * Protocolo  :[CMD][DATO][CHK];   (CHK = CMD ^ DATO)
 *   App -> robot:
 *     'M' + 'F'/'B'/'L'/'R'/'S' : avanzar / retroceder / izquierda / derecha / parar
 *     'V' + 0..255              : velocidad base PWM
 *     'G' + 'O'/'C'             : pinza abrir / cerrar
 *     'O' + '1'/'0'             : proteccion anti-obstaculo activada / desactivada
 *     'E' + cualquiera          : parada de emergencia
 *     'R' + cualquiera          : rearme (sale de ESTADO_SEGURO)
 *     'T' + cualquiera          : pide telemetria (tambien sirve de keepalive)
 *   Robot -> app:
 *     'D' + cm      : distancia del ultrasonido (255 = sin eco / fuera de rango)
 *     'B' + 0..255  : bateria (ADC >> 2, filtrada)
 *     'S' + 'W'/'O'/'E' : estado (Espera BT / Operativo / Seguro-Emergencia)
 *     'A' + '1'/'0' : obstaculo frontal detectado / despejado
 *     'E' + 'E'/'W'/'T' : causa de ESTADO_SEGURO (Emergencia / Watchdog / Timeout BT)*/

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>   /* SOLO _delay_us(12) para el pulso TRIG; nunca _delay_ms */
#include <stdint.h>

/* ============================================================================
 * 1. CONSTANTES CALIBRABLES
 * ============================================================================ */

/* --- Tracción (L298N) --- */
#define VELOCIDAD_INICIAL        200U   /* PWM base al encender (0..255) */
#define TRIM_IZQ                 0      /* Compensacion motor izquierdo (-255..+255) */
#define TRIM_DER                 0      /* Compensacion motor derecho: ajustar para marcha recta en rampa */

/* --- Pinza (servo SG90) --- */
#define SERVO_PULSO_MIN_US       500U   /* Pulso para 0 grados   */
#define SERVO_PULSO_MAX_US       2400U  /* Pulso para 180 grados */
#define SERVO_ANGULO_ABIERTO     180U   /* Hacia afuera (sentido opuesto a 45; ajustar entre 150 y 180) */
#define SERVO_ANGULO_CERRADO     130U   /* Posicion cerrada (donde antes quedaba el abierto) */
#define SERVO_ANGULO_RECOGIDO    130U   /* Inicia cerrado al encender (cabe en 17x23 cm) */

/* --- Seguridad --- */
#define TIMEOUT_BT_MS            800U   /* Sin tramas validas en movimiento -> ESTADO_SEGURO */
#define OBSTACULO_MM             5U     /* Umbral de frenado frontal: 5 mm (ver nota en evaluar_obstaculo) */
#define OBSTACULO_LIBERA_MM      15U    /* Histeresis: se libera al superar este valor */

/* --- Periodos de las tareas (ms, base Timer0) --- */
#define PERIODO_ULTRASONIDO_MS   100U
#define PERIODO_ADC_MS           200U
#define PERIODO_TELEMETRIA_MS    500U
#define ECO_TIMEOUT_MS           35U    /* Si no hay eco en 35 ms se descarta la medicion */

/* --- UART HC-05 --- */
#define BAUD_RATE                9600UL
#define UBRR_VAL                 ((F_CPU / (16UL * BAUD_RATE)) - 1UL)   /* 103 */
#define RX_BUF_SIZE              64U    /* Potencia de 2 */
#define TX_BUF_SIZE              64U    /* Potencia de 2 */
#define RX_MASK                  (RX_BUF_SIZE - 1U)
#define TX_MASK                  (TX_BUF_SIZE - 1U)
#define TRAMA_START              ':'
#define TRAMA_STOP               ';'

/* --- Pines --- */
#define PIN_IN1                  PB0
#define PIN_IN2                  PB2
#define PIN_IN3                  PB4
#define PIN_IN4                  PB5
#define PIN_ENA                  PB3    /* OC2A */
#define PIN_ENB                  PD3    /* OC2B */
#define PIN_SERVO                PB1    /* OC1A */
#define PIN_TRIG                 PD4
#define PIN_ECHO                 PD2    /* INT0 */

#define MASK_IN1                 (1U << PIN_IN1)
#define MASK_IN2                 (1U << PIN_IN2)
#define MASK_IN3                 (1U << PIN_IN3)
#define MASK_IN4                 (1U << PIN_IN4)
#define MASK_DIR_MOTORES         (MASK_IN1 | MASK_IN2 | MASK_IN3 | MASK_IN4)

/* ============================================================================
 * 2. TIPOS (FSM por tabla, movimientos, despacho de comandos)
 * ============================================================================ */

typedef enum {
    ESTADO_ESPERA_BT = 0,
    ESTADO_OPERATIVO = 1,
    ESTADO_SEGURO    = 2
} EstadoSistema_t;

typedef enum {
    EVENTO_NINGUNO = 0,
    EVENTO_PRIMERA_TRAMA,
    EVENTO_EMERGENCIA,
    EVENTO_TIMEOUT_BT,
    EVENTO_REARME
} EventoFSM_t;

typedef void (*AccionEstado_t)(void);

typedef struct {
    EstadoSistema_t estado_origen;
    EventoFSM_t     evento;
    EstadoSistema_t estado_destino;
    AccionEstado_t  accion_entrada;
} TransicionFSM_t;

typedef enum {
    MOV_DETENIDO = 0,
    MOV_AVANZAR,
    MOV_RETROCEDER,
    MOV_GIRO_IZQ,
    MOV_GIRO_DER
} Movimiento_t;

typedef struct {
    uint8_t      caracter;
    Movimiento_t movimiento;
} MapaMovimiento_t;

typedef void (*ManejadorCmd_t)(uint8_t dato);

typedef struct {
    uint8_t        cmd;
    ManejadorCmd_t manejador;
} EntradaComando_t;

/* Estados de la medicion de eco del HC-SR04 */
#define ECO_REPOSO      0U
#define ECO_ESPERANDO   1U   /* TRIG enviado, falta flanco de subida */
#define ECO_MIDIENDO    2U   /* Flanco de subida visto, falta el de bajada */
#define ECO_LISTO       3U   /* Medicion completa */

/* Causas de ESTADO_SEGURO */
#define CAUSA_EMERGENCIA 'E'
#define CAUSA_WATCHDOG   'W'
#define CAUSA_TIMEOUT_BT 'T'

/* ============================================================================
 * 3. VARIABLES GLOBALES
 * ============================================================================ */

/* Base de tiempo */
static volatile uint32_t sys_ms          = 0;
static volatile uint8_t  ticks_pendientes = 0;

/* UART */
static volatile uint8_t uart_rx_buf[RX_BUF_SIZE];
static volatile uint8_t uart_rx_head = 0;
static volatile uint8_t uart_rx_tail = 0;
static volatile uint8_t uart_tx_buf[TX_BUF_SIZE];
static volatile uint8_t uart_tx_head = 0;
static volatile uint8_t uart_tx_tail = 0;

/* FSM y seguridad */
static EstadoSistema_t estado_actual       = ESTADO_ESPERA_BT;
static uint8_t         solicitud_emergencia = 0;
static uint8_t         solicitud_rearme     = 0;
static uint8_t         evento_primera_trama = 0;
static uint16_t        tiempo_sin_bt_ms     = 0;
static uint8_t         causa_seguro         = CAUSA_EMERGENCIA;

/* Tracción y pinza */
static Movimiento_t mov_actual      = MOV_DETENIDO;
static uint8_t      velocidad_base  = (uint8_t)VELOCIDAD_INICIAL;

/* Ultrasonido */
static volatile uint8_t  eco_estado    = ECO_REPOSO;
static volatile uint32_t eco_t_inicio  = 0;   /* En unidades de 4 us */
static volatile uint32_t eco_t_fin     = 0;
static uint8_t           eco_timeout_ms = 0;
static uint16_t          distancia_mm   = 2550;
static uint8_t           distancia_cm   = 255;
static uint8_t           eco_valido     = 0;
static uint8_t           proteccion_activa = 1;
static uint8_t           obstaculo_activo  = 0;

/* Batería */
static volatile uint16_t adc_crudo      = 0;
static volatile uint8_t  flag_adc_listo = 0;
static uint16_t          bateria_filtrada = 0;
static uint8_t           bateria_inicializada = 0;

/* Acumuladores del planificador */
static uint16_t acum_adc_ms        = 0;
static uint16_t acum_ultrasonido_ms = 0;
static uint16_t acum_telemetria_ms  = 0;

/* ============================================================================
 * 4. ARRANQUE SEGURO Y WATCHDOG
 * ============================================================================ */

/*
 * Se ejecuta en .init3, antes de que avr-libc inicialice .bss: por eso la copia
 * de MCUSR vive en .noinit. Tras un reset por WDT, el WDT sigue activo con ~16 ms;
 * hay que apagarlo de inmediato para no entrar en un bucle de reinicios.
 */
static uint8_t mcusr_mirror __attribute__((section(".noinit")));
void get_mcusr(void) __attribute__((naked, used, section(".init3")));
void get_mcusr(void)
{
    mcusr_mirror = MCUSR;
    MCUSR = 0;
    wdt_disable();
}

/* WDT en modo Reset a 2.0 s (secuencia temporizada WDCE/WDE) */
static void wdt_config_reset_2s(void)
{
    uint8_t sreg = SREG;
    cli();
    wdt_reset();
    WDTCSR = (1 << WDCE) | (1 << WDE);
    WDTCSR = (1 << WDE) | (1 << WDP2) | (1 << WDP1) | (1 << WDP0);
    SREG = sreg;
}

/* ============================================================================
 * 5. TIMER0 - TICK DE 1 ms Y BASE DE 4 us
 * ============================================================================ */

static void config_timer0_1ms(void)
{
    TCCR0A = (1 << WGM01);                /* CTC */
    TCCR0B = (1 << CS01) | (1 << CS00);   /* Prescaler 64 -> 4 us por cuenta */
    OCR0A  = 249;                         /* 250 cuentas = 1.000 ms */
    TIMSK0 = (1 << OCIE0A);
}

ISR(TIMER0_COMPA_vect)
{
    sys_ms++;
    if (ticks_pendientes < 255U) {
        ticks_pendientes++;
    }
}

/*
 * Tiempo en unidades de 4 us (ms*250 + TCNT0). Solo para usar dentro de una ISR
 * (con interrupciones deshabilitadas). Si el desborde de Timer0 esta pendiente
 * (OCF0A=1) y TCNT0 ya reinicio, sys_ms todavia no se incremento: se compensa
 * para evitar saltos falsos de 1 ms (~17 cm).
 */
static inline uint32_t ticks_4us_desde_isr(void)
{
    uint32_t ms = sys_ms;
    uint8_t  t  = TCNT0;
    if ((TIFR0 & (1 << OCF0A)) && (t < 125U)) {
        ms++;
    }
    return (ms * 250UL) + t;
}

/* ============================================================================
 * 6. UART BLUETOOTH NO BLOQUEANTE
 * ============================================================================ */

static void uart_init(void)
{
    UBRR0H = (uint8_t)(UBRR_VAL >> 8);
    UBRR0L = (uint8_t)(UBRR_VAL & 0xFFU);
    UCSR0A = 0x00;
    UCSR0B = (1 << RXCIE0) | (1 << RXEN0) | (1 << TXEN0);   /* UDRIE0 se activa al transmitir */
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);                  /* 8N1 */
}

ISR(USART_RX_vect)
{
    uint8_t dato = UDR0;
    uint8_t sig  = (uint8_t)((uart_rx_head + 1U) & RX_MASK);
    if (sig != uart_rx_tail) {          /* Si esta lleno, se descarta el byte */
        uart_rx_buf[uart_rx_head] = dato;
        uart_rx_head = sig;
    }
}

ISR(USART_UDRE_vect)
{
    if (uart_tx_head != uart_tx_tail) {
        UDR0 = uart_tx_buf[uart_tx_tail];
        uart_tx_tail = (uint8_t)((uart_tx_tail + 1U) & TX_MASK);
    } else {
        UCSR0B &= ~(1 << UDRIE0);       /* Buffer vacio: apagar la interrupcion */
    }
}

/* Encola una trama completa; si no hay lugar para los 5 bytes se descarta entera */
static void uart_enviar_trama(uint8_t cmd, uint8_t dato)
{
    uint8_t libres = (uint8_t)((uart_tx_tail - uart_tx_head - 1U) & TX_MASK);
    uint8_t trama[5];
    uint8_t i;

    if (libres < 5U) {
        return;
    }
    trama[0] = (uint8_t)TRAMA_START;
    trama[1] = cmd;
    trama[2] = dato;
    trama[3] = (uint8_t)(cmd ^ dato);
    trama[4] = (uint8_t)TRAMA_STOP;

    for (i = 0; i < 5U; i++) {
        uart_tx_buf[uart_tx_head] = trama[i];
        uart_tx_head = (uint8_t)((uart_tx_head + 1U) & TX_MASK);
    }
    UCSR0B |= (1 << UDRIE0);
}

/* ============================================================================
 * 7. TRACCION (L298N + TIMER2)
 * ============================================================================ */

static void config_timer2_pwm(void)
{
    TCCR2A = (1 << WGM21) | (1 << WGM20);   /* Fast PWM; canales desconectados hasta usarlos */
    TCCR2B = (1 << CS22);                   /* Prescaler 64 -> 16 MHz/64/256 = 976.56 Hz */
    OCR2A  = 0;
    OCR2B  = 0;
}

/* Satura velocidad + trim al rango 0..255 */
static uint8_t velocidad_con_trim(uint8_t base, int16_t trim)
{
    int16_t v = (int16_t)base + trim;
    if (v < 0)   { v = 0; }
    if (v > 255) { v = 255; }
    return (uint8_t)v;
}

/* Con velocidad 0 se desconecta el PWM y se fuerza el pin en bajo (OCR=0 deja un pico) */
static void pwm_motor_izq(uint8_t v)
{
    if (v == 0U) {
        TCCR2A &= ~(1 << COM2A1);
        PORTB  &= ~(1 << PIN_ENA);
        OCR2A = 0;
    } else {
        OCR2A = v;
        TCCR2A |= (1 << COM2A1);
    }
}

static void pwm_motor_der(uint8_t v)
{
    if (v == 0U) {
        TCCR2A &= ~(1 << COM2B1);
        PORTD  &= ~(1 << PIN_ENB);
        OCR2B = 0;
    } else {
        OCR2B = v;
        TCCR2A |= (1 << COM2B1);
    }
}

/* Mascaras de direccion indexadas por Movimiento_t (sin switch-case) */
static const uint8_t tabla_direccion[5] = {
	0x00,                       /* MOV_DETENIDO  */
	MASK_IN1 | MASK_IN3,        /* MOV_AVANZAR   : ambos adelante */
	MASK_IN2 | MASK_IN4,        /* MOV_RETROCEDER: ambos atras */
	MASK_IN1 | MASK_IN4,        /* MOV_GIRO_IZQ  : giro a la izquierda */
	MASK_IN2 | MASK_IN3         /* MOV_GIRO_DER  : giro a la derecha */
};
static void aplicar_traccion(void)
{
    uint8_t izq = 0;
    uint8_t der = 0;

    PORTB = (uint8_t)((PORTB & ~MASK_DIR_MOTORES) | tabla_direccion[mov_actual]);

    if (mov_actual != MOV_DETENIDO) {
        izq = velocidad_con_trim(velocidad_base, TRIM_IZQ);
        der = velocidad_con_trim(velocidad_base, TRIM_DER);
    }
    pwm_motor_izq(izq);
    pwm_motor_der(der);
}

static void detener_traccion(void)
{
    mov_actual = MOV_DETENIDO;
    aplicar_traccion();
}

/* ============================================================================
 * 8. PINZA (SERVO SG90 CON TIMER1 EN FAST PWM, 50 Hz)
 * ============================================================================ */

static void servo_set_angulo(uint8_t angulo)
{
    uint32_t min_ticks = (uint32_t)SERVO_PULSO_MIN_US * 2UL;   /* 0.5 us por cuenta */
    uint32_t max_ticks = (uint32_t)SERVO_PULSO_MAX_US * 2UL;

    if (angulo > 180U) {
        angulo = 180U;
    }
    OCR1A = (uint16_t)(min_ticks + (((uint32_t)angulo * (max_ticks - min_ticks)) / 180UL));
}

static void config_timer1_servo(void)
{
    ICR1 = 39999;                                  /* 20 ms con prescaler 8 */
    servo_set_angulo((uint8_t)SERVO_ANGULO_RECOGIDO);
    TCCR1A = (1 << COM1A1) | (1 << WGM11);         /* No inversor en OC1A, modo 14 */
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);   /* Prescaler 8 */
}

/* ============================================================================
 * 9. ULTRASONIDO HC-SR04 (INT0 + TIMER0, SIN BUCLES DE ESPERA)
 * ============================================================================ */

ISR(INT0_vect)
{
    if (PIND & (1 << PIN_ECHO)) {                       /* Flanco de subida */
        if (eco_estado == ECO_ESPERANDO) {
            eco_t_inicio = ticks_4us_desde_isr();
            eco_estado   = ECO_MIDIENDO;
        }
    } else if (eco_estado == ECO_MIDIENDO) {            /* Flanco de bajada */
        eco_t_fin  = ticks_4us_desde_isr();
        eco_estado = ECO_LISTO;
        EIMSK &= ~(1 << INT0);
    }
}

static void ultrasonico_cancelar(void)
{
    EIMSK &= ~(1 << INT0);
    eco_estado = ECO_REPOSO;
}

/* Dispara una medicion: arma INT0 por cambio logico y emite el pulso TRIG de 12 us */
static void ultrasonico_disparar(void)
{
    eco_timeout_ms = 0;
    eco_estado     = ECO_ESPERANDO;

    EICRA = (uint8_t)((EICRA & ~((1 << ISC01) | (1 << ISC00))) | (1 << ISC00));
    EIFR  = (1 << INTF0);
    EIMSK |= (1 << INT0);

    PORTD |= (1 << PIN_TRIG);
    _delay_us(12);                  /* Unico retardo del programa: 12 us exigidos por el sensor */
    PORTD &= ~(1 << PIN_TRIG);
}

/*
 * Proteccion anti-obstaculo con histeresis. Umbral configurable en OBSTACULO_MM.
 * NOTA: el HC-SR04 no mide de forma fiable por debajo de ~20 mm (zona ciega); con
 * un umbral de 5 mm la lectura en ese rango puede ser erronea o no devolver eco.
 */
static void evaluar_obstaculo(void)
{
    if (!proteccion_activa) {
        return;
    }

    if ((!obstaculo_activo) && eco_valido && (distancia_mm <= OBSTACULO_MM)) {
        obstaculo_activo = 1;
        if (mov_actual == MOV_AVANZAR) {
            detener_traccion();
        }
        uart_enviar_trama('A', '1');
    } else if (obstaculo_activo && ((!eco_valido) || (distancia_mm >= OBSTACULO_LIBERA_MM))) {
        obstaculo_activo = 0;
        uart_enviar_trama('A', '0');
    }
}

/* Se llama cada 1 ms desde la tarea operativa */
static void ultrasonico_tick(void)
{
    if (eco_estado == ECO_REPOSO) {
        return;
    }

    if (eco_estado == ECO_LISTO) {
        uint32_t delta = eco_t_fin - eco_t_inicio;      /* Unidades de 4 us */
        uint32_t mm    = (delta * 20UL) / 29UL;         /* us*0.1715 = delta*4*0.1715 */
        uint32_t cm;

        if (mm > 4000UL) {
            mm = 4000UL;
        }
        cm = mm / 10UL;
        distancia_mm = (uint16_t)mm;
        distancia_cm = (cm > 255UL) ? 255U : (uint8_t)cm;
        eco_valido   = 1;
        eco_estado   = ECO_REPOSO;
        evaluar_obstaculo();
        return;
    }

    eco_timeout_ms++;
    if (eco_timeout_ms >= ECO_TIMEOUT_MS) {             /* Sin eco: se aborta sin bloquear */
        ultrasonico_cancelar();
        distancia_mm = 2550;
        distancia_cm = 255;
        eco_valido   = 0;
        evaluar_obstaculo();
    }
}

/* ============================================================================
 * 10. BATERIA (ADC0 POR INTERRUPCION)
 * ============================================================================ */

static void config_adc(void)
{
    ADMUX  = (1 << REFS0);                                  /* AVcc, canal ADC0 */
    ADCSRA = (1 << ADEN) | (1 << ADIE) |
             (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);    /* 125 kHz */
    DIDR0  = (1 << ADC0D);
}

ISR(ADC_vect)
{
    adc_crudo      = ADC;
    flag_adc_listo = 1;
}

/* Copia atomica del dato y filtro exponencial (3/4 viejo + 1/4 nuevo) */
static void procesar_adc(void)
{
    uint16_t crudo;

    if (!flag_adc_listo) {
        return;
    }
    cli();
    crudo = adc_crudo;
    flag_adc_listo = 0;
    sei();

    if (!bateria_inicializada) {
        bateria_filtrada     = crudo;
        bateria_inicializada = 1;
    } else {
        bateria_filtrada = (uint16_t)(((uint32_t)bateria_filtrada * 3UL + crudo) / 4UL);
    }
}

/* ============================================================================
 * 11. TELEMETRIA
 * ============================================================================ */

static const uint8_t codigo_estado[3] = { 'W', 'O', 'E' };   /* Indexado por EstadoSistema_t */

static void telemetria_distancia_bateria(void)
{
    uart_enviar_trama('D', distancia_cm);
    uart_enviar_trama('B', (uint8_t)(bateria_filtrada >> 2));
}

static void telemetria_completa(void)
{
    telemetria_distancia_bateria();
    uart_enviar_trama('S', codigo_estado[estado_actual]);
}

/* ============================================================================
 * 12. MAQUINA DE ESTADOS FINITOS (TABLA DE TRANSICIONES, SIN SWITCH-CASE)
 * ============================================================================ */

static void accion_entrar_espera(void)
{
    ultrasonico_cancelar();
    detener_traccion();
    uart_enviar_trama('S', 'W');
}

static void accion_entrar_operativo(void)
{
    detener_traccion();
    tiempo_sin_bt_ms     = 0;
    acum_ultrasonido_ms  = 0;
    acum_telemetria_ms   = 0;
    uart_enviar_trama('S', 'O');
}

/* Apaga motores y PWM; la pinza (OCR1A) se mantiene en su ultima posicion */
static void accion_entrar_seguro(void)
{
    ultrasonico_cancelar();
    detener_traccion();
    uart_enviar_trama('S', 'E');
    uart_enviar_trama('E', causa_seguro);
}

static const TransicionFSM_t tabla_transiciones[] = {
    { ESTADO_ESPERA_BT, EVENTO_PRIMERA_TRAMA, ESTADO_OPERATIVO, accion_entrar_operativo },
    { ESTADO_ESPERA_BT, EVENTO_EMERGENCIA,    ESTADO_SEGURO,    accion_entrar_seguro    },
    { ESTADO_OPERATIVO, EVENTO_EMERGENCIA,    ESTADO_SEGURO,    accion_entrar_seguro    },
    { ESTADO_OPERATIVO, EVENTO_TIMEOUT_BT,    ESTADO_SEGURO,    accion_entrar_seguro    },
    { ESTADO_SEGURO,    EVENTO_REARME,        ESTADO_OPERATIVO, accion_entrar_operativo }
};

#define NUM_TRANSICIONES (sizeof(tabla_transiciones) / sizeof(tabla_transiciones[0]))

static void fsm_procesar_evento(EventoFSM_t evento)
{
    uint8_t i;

    if (evento == EVENTO_NINGUNO) {
        return;
    }
    for (i = 0; i < NUM_TRANSICIONES; i++) {
        if ((tabla_transiciones[i].estado_origen == estado_actual) &&
            (tabla_transiciones[i].evento == evento)) {
            estado_actual = tabla_transiciones[i].estado_destino;
            if (tabla_transiciones[i].accion_entrada != 0) {
                tabla_transiciones[i].accion_entrada();
            }
            return;
        }
    }
}

/* Convierte banderas y condiciones en un unico evento, por prioridad */
static EventoFSM_t fsm_obtener_evento(void)
{
    if (solicitud_emergencia) {
        solicitud_emergencia = 0;
        causa_seguro = CAUSA_EMERGENCIA;
        return EVENTO_EMERGENCIA;
    }
    if (solicitud_rearme) {
        solicitud_rearme = 0;
        return EVENTO_REARME;
    }
    if (evento_primera_trama) {
        evento_primera_trama = 0;
        if (estado_actual == ESTADO_ESPERA_BT) {
            return EVENTO_PRIMERA_TRAMA;
        }
    }
    /* Failsafe: se esta moviendo y se perdio el enlace Bluetooth */
    if ((estado_actual == ESTADO_OPERATIVO) && (mov_actual != MOV_DETENIDO) &&
        (tiempo_sin_bt_ms >= TIMEOUT_BT_MS)) {
        causa_seguro = CAUSA_TIMEOUT_BT;
        return EVENTO_TIMEOUT_BT;
    }
    return EVENTO_NINGUNO;
}

static void fsm_step(void)
{
    fsm_procesar_evento(fsm_obtener_evento());
}

/* ============================================================================
 * 13. COMANDOS BLUETOOTH (DESPACHO POR TABLA)
 * ============================================================================ */

static const MapaMovimiento_t tabla_movimientos[] = {
    { 'F', MOV_AVANZAR    },
    { 'B', MOV_RETROCEDER },
    { 'L', MOV_GIRO_IZQ   },
    { 'R', MOV_GIRO_DER   },
    { 'S', MOV_DETENIDO   }
};

#define NUM_MOVIMIENTOS (sizeof(tabla_movimientos) / sizeof(tabla_movimientos[0]))

static void cmd_movimiento(uint8_t dato)
{
    uint8_t i;

    if (estado_actual != ESTADO_OPERATIVO) {
        return;
    }
    for (i = 0; i < NUM_MOVIMIENTOS; i++) {
        if (tabla_movimientos[i].caracter == dato) {
            if ((tabla_movimientos[i].movimiento == MOV_AVANZAR) &&
                proteccion_activa && obstaculo_activo) {
                detener_traccion();                 /* Avance bloqueado por obstaculo */
                uart_enviar_trama('A', '1');
            } else {
                mov_actual = tabla_movimientos[i].movimiento;
                aplicar_traccion();
            }
            return;
        }
    }
}

static void cmd_velocidad(uint8_t dato)
{
    velocidad_base = dato;
    if (mov_actual != MOV_DETENIDO) {
        aplicar_traccion();
    }
}

/* La pinza solo tiene dos posiciones: abierta y cerrada */
static void cmd_garra(uint8_t dato)
{
    if (estado_actual != ESTADO_OPERATIVO) {
        return;
    }
    if (dato == (uint8_t)'O') {
        servo_set_angulo((uint8_t)SERVO_ANGULO_ABIERTO);
    } else if (dato == (uint8_t)'C') {
        servo_set_angulo((uint8_t)SERVO_ANGULO_CERRADO);
    }
}

static void cmd_obstaculo(uint8_t dato)
{
    if (dato == (uint8_t)'1') {
        proteccion_activa = 1;
    } else if (dato == (uint8_t)'0') {
        proteccion_activa = 0;
        if (obstaculo_activo) {
            obstaculo_activo = 0;
            uart_enviar_trama('A', '0');
        }
    }
}

static void cmd_emergencia(uint8_t dato)
{
    (void)dato;
    solicitud_emergencia = 1;
}

static void cmd_rearme(uint8_t dato)
{
    (void)dato;
    if (estado_actual == ESTADO_SEGURO) {
        solicitud_rearme = 1;
    }
}

static void cmd_telemetria(uint8_t dato)
{
    (void)dato;
    telemetria_completa();
}

static const EntradaComando_t tabla_comandos[] = {
    { 'M', cmd_movimiento     },
    { 'V', cmd_velocidad      },
    { 'G', cmd_garra          },
    { 'O', cmd_obstaculo      },
    { 'E', cmd_emergencia     },
    { 'R', cmd_rearme         },
    { 'T', cmd_telemetria     }
};

#define NUM_COMANDOS (sizeof(tabla_comandos) / sizeof(tabla_comandos[0]))

static void trama_valida(uint8_t cmd, uint8_t dato)
{
    uint8_t i;

    tiempo_sin_bt_ms = 0;               /* Cualquier trama valida es un keepalive */
    if (cmd != (uint8_t)'E') {
        evento_primera_trama = 1;
    }
    fsm_step();                         /* Si era la primera trama, pasa a OPERATIVO antes de ejecutarla */

    for (i = 0; i < NUM_COMANDOS; i++) {
        if (tabla_comandos[i].cmd == cmd) {
            tabla_comandos[i].manejador(dato);
            break;
        }
    }
    fsm_step();
}

/* Extrae tramas del buffer circular. Ante error avanza 1 byte para resincronizar */
static void uart_procesar_tramas(void)
{
    while (uart_rx_tail != uart_rx_head) {
        uint8_t disponibles;
        uint8_t cmd, dato, chk, stop;

        if (uart_rx_buf[uart_rx_tail] != (uint8_t)TRAMA_START) {
            uart_rx_tail = (uint8_t)((uart_rx_tail + 1U) & RX_MASK);
            continue;
        }
        disponibles = (uint8_t)((uart_rx_head - uart_rx_tail) & RX_MASK);
        if (disponibles < 5U) {
            break;                      /* Esperar a que llegue la trama completa */
        }
        cmd  = uart_rx_buf[(uart_rx_tail + 1U) & RX_MASK];
        dato = uart_rx_buf[(uart_rx_tail + 2U) & RX_MASK];
        chk  = uart_rx_buf[(uart_rx_tail + 3U) & RX_MASK];
        stop = uart_rx_buf[(uart_rx_tail + 4U) & RX_MASK];

        if ((stop == (uint8_t)TRAMA_STOP) && (chk == (uint8_t)(cmd ^ dato))) {
            uart_rx_tail = (uint8_t)((uart_rx_tail + 5U) & RX_MASK);
            trama_valida(cmd, dato);
        } else {
            uart_rx_tail = (uint8_t)((uart_rx_tail + 1U) & RX_MASK);
        }
    }
}

/* ============================================================================
 * 14. TAREAS POR ESTADO (DESPACHADAS POR TABLA DE PUNTEROS)
 * ============================================================================ */

static void tarea_espera_bt(void)
{
    /* Motores detenidos y pinza recogida: no hay tareas periodicas */
}

static void tarea_operativa(void)
{
    acum_ultrasonido_ms++;
    if (acum_ultrasonido_ms >= PERIODO_ULTRASONIDO_MS) {
        acum_ultrasonido_ms = 0;
        if (eco_estado == ECO_REPOSO) {
            ultrasonico_disparar();
        }
    }
    ultrasonico_tick();

    acum_telemetria_ms++;
    if (acum_telemetria_ms >= PERIODO_TELEMETRIA_MS) {
        acum_telemetria_ms = 0;
        telemetria_distancia_bateria();
    }
}

static void tarea_segura(void)
{
    /* Motores apagados; solo se atienden 'T' (telemetria) y 'R' (rearme) */
}

static const AccionEstado_t tareas_por_estado[3] = {
    tarea_espera_bt,    /* ESTADO_ESPERA_BT */
    tarea_operativa,    /* ESTADO_OPERATIVO */
    tarea_segura        /* ESTADO_SEGURO    */
};

/* ============================================================================
 * 15. INICIALIZACION DE HARDWARE
 * ============================================================================ */

static void config_gpio(void)
{
    /* Salidas: IN1..IN4, servo (OC1A), ENA (OC2A) */
    DDRB  |= (uint8_t)(MASK_DIR_MOTORES | (1 << PIN_SERVO) | (1 << PIN_ENA));
    PORTB &= (uint8_t)~(MASK_DIR_MOTORES | (1 << PIN_ENA));

    /* Salidas: ENB (OC2B) y TRIG. Entrada: ECHO (INT0) */
    DDRD  |= (1 << PIN_ENB) | (1 << PIN_TRIG);
    DDRD  &= ~(1 << PIN_ECHO);
    PORTD &= (uint8_t)~((1 << PIN_ENB) | (1 << PIN_TRIG) | (1 << PIN_ECHO));
}

/* ============================================================================
 * 16. PROGRAMA PRINCIPAL
 * ============================================================================ */

int main(void)
{
    config_gpio();                      /* Motores apagados antes de habilitar PWM */
    config_timer0_1ms();
    config_timer1_servo();
    config_timer2_pwm();
    config_adc();
    uart_init();

    PRR |= (1 << PRSPI) | (1 << PRTWI); /* SPI e I2C no se usan */

    if (mcusr_mirror & (1 << WDRF)) {   /* Reinicio por Watchdog: arrancar en modo seguro */
        causa_seguro  = CAUSA_WATCHDOG;
        estado_actual = ESTADO_SEGURO;
        accion_entrar_seguro();
    } else {
        estado_actual = ESTADO_ESPERA_BT;
        accion_entrar_espera();
    }

    wdt_config_reset_2s();
    sei();

    while (1) {
        wdt_reset();                    /* Unico punto donde se alimenta el Watchdog */

        uart_procesar_tramas();
        procesar_adc();
        fsm_step();

        if (ticks_pendientes != 0U) {
            cli();
            ticks_pendientes--;
            sei();

            if (tiempo_sin_bt_ms < 0xFFFFU) {
                tiempo_sin_bt_ms++;
            }

            acum_adc_ms++;
            if (acum_adc_ms >= PERIODO_ADC_MS) {
                acum_adc_ms = 0;
                if (!(ADCSRA & (1 << ADSC))) {
                    ADCSRA |= (1 << ADSC);
                }
            }

            tareas_por_estado[estado_actual]();
            fsm_step();
        }
    }

    return 0;
}
